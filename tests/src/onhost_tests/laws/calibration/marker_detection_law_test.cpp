#include "../dynamic_calibration/rig.hpp"
#include "dictionaries.hpp"
// clang-format off
#include <DynamicCalibration.hpp>
// clang-format on

namespace {
constexpr int GRAY = 190;

cv::Mat arucoMarker(const std::string& rows, int cell) {
    const int n = static_cast<int>(rows.find(' '));
    cv::Mat marker(n + 4, n + 4, CV_8U, cv::Scalar(255));
    marker(cv::Rect(1, 1, n + 2, n + 2)) = 0;
    for(int y = 0; y < n; ++y)
        for(int x = 0; x < n; ++x)
            if(rows.at(static_cast<size_t>(y) * static_cast<size_t>(n + 1) + static_cast<size_t>(x)) == '1') marker.at<uint8_t>(2 + y, 2 + x) = 255;
    cv::resize(marker, marker, {}, cell, cell, cv::INTER_NEAREST);
    return marker;
}
cv::Mat luxonisMarker(int id, double radius) {
    const auto tile = dcl::drawLuxonisMarker(id, radius);
    cv::Mat marker(static_cast<int>(tile.height), static_cast<int>(tile.width), CV_8U);
    std::copy(tile.data.begin(), tile.data.end(), marker.data);
    return marker;
}
}  // namespace

TEST_CASE("DynamicCalibration sees the last marker of each dictionary and each Luxonis marker, but no small marker and none of the other type") {
    Rand r(1);
    const Rig rig(r, false);
    const auto images = rig.images();
    Driver d(images, rig.calibration(), rig.calibration());
    const auto coverage = [&](const dai::WorldConstraints& c, const cv::Mat& marker) {
        auto marked = std::make_shared<dai::MessageGroup>();
        for(const auto& [name, message] : images->group) {
            const auto frame = std::make_shared<dai::ImgFrame>(*std::static_pointer_cast<dai::ImgFrame>(message));
            cv::Mat image(H, W, CV_8U, cv::Scalar(GRAY));
            const int x = r.integer(5, 100), y = r.integer(5, 60);
            marker.copyTo(image(cv::Rect({x, y}, marker.size())));
            frame->setCvFrame(image, dai::ImgFrame::Type::GRAY8);
            marked->add(name, frame);
        }
        d.images = marked;
        d.node->setWorldConstraints(c);
        const auto all = d.step(Control::loadImage()).coverages;
        REQUIRE((all.size() == 1 && all[0]->markers));
        return nlohmann::json(*all[0]).get<dai::CoverageData>().markers.value();
    };
    const std::vector<Socket> both = {Socket::CAM_B, Socket::CAM_C};
    for(const auto& dictionary : DICTIONARIES) {
        CAPTURE(dai::toString(dictionary.value));
        dai::WorldConstraints c;
        c.arucoDictionary = dictionary.value;
        const int id = dictionary.markers - 1;
        c.markerSizes = {{id, 0.1f}, {0, 0.1f}};
        const auto seen = coverage(c, arucoMarker(dictionary.lastMarker, r.integer(5, 10)));
        CHECK(seen.seenBy == std::map<int32_t, std::vector<Socket>>{{id, both}});
        CHECK((seen.missingMarkers == std::vector<int32_t>{0} && seen.markersAcquired == 0.5f && !seen.accepted && seen.tooSmallPx.empty()));
    }
    for(int id = 0; id <= dai::kLuxonisMarkerIdMax; ++id) {
        CAPTURE(id);
        dai::WorldConstraints c;
        c.markerType = dai::MarkerType::LUXONIS;
        c.markerSizes = {{id, 0.1f}};
        const auto seen = coverage(c, luxonisMarker(id, r.real(15, 40)));
        CHECK(seen.seenBy == std::map<int32_t, std::vector<Socket>>{{id, both}});
        CHECK((seen.missingMarkers.empty() && seen.markersAcquired == 1 && seen.accepted));
        const auto unseen = coverage(c, luxonisMarker(id, 10));
        CHECK((unseen.seenBy.empty() && unseen.markersAcquired == 0 && !unseen.accepted));
        c.markerType = dai::MarkerType::ARUCO;
        CHECK(coverage(c, luxonisMarker(id, 30)).seenBy.empty());
    }
}

TEST_CASE("the measured distances and the size of Luxonis markers decide if a calibration is accepted") {
    Rand r(21);
    Rig rig(r, false);
    std::array<cv::Vec3d, 2> centers;
    constexpr double RADIUS = 25;
    for(const int id : {0, 1}) {
        const auto marker = luxonisMarker(id, RADIUS);
        const double depth = rig.planes[1].first;
        auto [texture, mask] = rig.planes[1].second;
        const cv::Rect place({id == 0 ? 130 : 260, 90}, marker.size());
        rig.planes[2].second[1](place + cv::Size(60, 40) - cv::Point(30, 20)) = 0;
        marker.copyTo(texture(place)), mask(place) = 255;
        centers[static_cast<size_t>(id)] =
            cv::Vec3d((place.x + (marker.cols - 1) / 2. - TW / 2.) / F, (place.y + (marker.rows - 1) / 2. - TH / 2.) / F, 1) * depth;
    }
    const auto truth = rig.calibration();
    const double distance = cv::norm(centers[0] - centers[1]), toCamera = cv::norm(centers[0] - cv::Vec3d(0.03, 0, 0)),
                 size = 2 * RADIUS * rig.planes[1].first / F;
    Driver d(rig.images(), truth, knocked(r, rig));
    for(const auto& factors : std::vector<std::array<double, 3>>{{1.1, 1, 1}, {1.3, 1, 1}, {1, 1.3, 1}, {1, 1, 0.9}, {1, 1, 1.3}}) {
        CAPTURE(factors);
        dai::WorldConstraints c;
        c.markerType = dai::MarkerType::LUXONIS;
        c.markerDistances = {{0, 1, static_cast<float>(factors[0] * distance)}};
        c.socketDistances = {{0, Socket::CAM_A, static_cast<float>(factors[1] * toCamera)}};
        c.markerSizes = {{1, static_cast<float>(factors[2] * size)}};
        d.node->setWorldConstraints(c);
        d.step(Control::resetData());
        d.step(Control::loadImage());
        const auto result = d.step(Control::calibrate(true)).results.at(0);
        CAPTURE(result->info);
        const bool fits = std::all_of(factors.begin(), factors.end(), [](double f) { return std::abs(f - 1) < 0.15; });
        CHECK(result->calibrationData.has_value() == fits);
        if(!fits) CHECK_THAT(result->info, Catch::Matchers::StartsWith("World constraints could not be validated: the "));
    }
}
