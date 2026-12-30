#include <cstring>
#include <filesystem>

#include "refinement.hpp"
#include "utility/DistortionRefinementUtils.hpp"
using Socket = dai::CameraBoardSocket;
const auto B = Socket::CAM_B, C = Socket::CAM_C;

// The nodes show the same rule with 8 bit images only. This one has the full precision
TEST_CASE("a refined pixel is H K (u + d(u)) for each image H of the camera, where d is the sum over all control points") {
    Rand r(1);
    int outside = 0;
    double largestMove = 0;
    const auto apply = [](const cv::Matx33d& m, cv::Point2d p) {
        const auto v = m * cv::Vec3d(p.x, p.y, 1);
        return cv::Point2d(v[0] / v[2], v[1] / v[2]);
    };
    for(int trial = 0; trial < 300; ++trial) {
        CAPTURE(trial);
        const auto c = randomRefinement(r, trial % 50 ? 12 : 128);
        const auto dyadic = [&](double limit, double unit) { return std::round(r.real(-limit, limit) / unit) * unit; };  // H * K has no rounding in float32
        const auto whole = [&](int lo, int hi) { return static_cast<double>(r.integer(lo, hi)); };
        // Braces keep the order of the random numbers on each compiler, parentheses do not
        const cv::Matx33d k{whole(400, 900), 0, whole(300, 700), 0, whole(400, 900), whole(200, 500), 0, 0, 1};
        const double flipX = r.integer(0, 1) ? -1 : 1, flipY = r.integer(0, 1) ? -1 : 1, unit = 1. / 64, perspective = 1. / 4096;
        const cv::Matx33d h{flipX * (1 + dyadic(0.5, unit)),
                            dyadic(0.25, unit),
                            whole(-300, 300),
                            dyadic(0.25, unit),
                            flipY * (1 + dyadic(0.5, unit)),
                            whole(-300, 300),
                            dyadic(perspective, perspective / 8),
                            dyadic(perspective, perspective / 8),
                            1};
        const auto hk = h * k;
        Mat3 image{};
        for(int i = 0; i < 9; ++i) image[i / 3][i % 3] = static_cast<float>(hk.val[i]);
        auto source = c;
        const dai::utility::DistortionRefinementEvaluator evaluator(source, image);
        source.coefficients.assign(source.coefficients.size(), std::nan(""));  // The evaluator has its own copy
        CHECK_THROWS_AS(dai::utility::DistortionRefinementEvaluator(c, Mat3{}), std::invalid_argument);
        const auto& b = c.gridBounds;
        std::vector<cv::Point2d> rays = {{b[0], b[1]}, {b[2], b[3]}, {b[0], b[3]}, {b[2], b[1]}};  // The corners of the grid
        for(int i = 0; i < 6; ++i) rays.push_back(cv::Point2d{r.real(-1, 1), r.real(-1, 1)});
        for(int i = 0; i < 3; ++i)  // Knots
            rays.push_back(cv::Point2d{b[0] + r.integer(0, c.nx - 3) * (b[2] - b[0]) / (c.nx - 3), b[1] + r.integer(0, c.ny - 3) * (b[3] - b[1]) / (c.ny - 3)});
        for(const auto& u : rays) {
            outside += u.x < b[0] || u.x > b[2] || u.y < b[1] || u.y > b[3];
            const auto pixel = apply(hk, u), expected = apply(hk, refine(c, u));
            const auto refined = evaluator.refine({pixel.x, pixel.y});
            // About 100 roundings of 1e-16 of up to 2000 px, times the condition of H K (below 1e4): 2e-7 px
            CHECK(cv::norm(cv::Point2d(refined[0], refined[1]) - expected) < 1e-6);
            largestMove = std::max(largestMove, cv::norm(expected - pixel));
        }
    }
    CHECK(outside > 100);
    CHECK(largestMove > 20);
}

TEST_CASE("a calibration refuses each invalid refinement and accepts the nearest valid one") {
    using Change = std::function<void(dai::DistortionRefinement&)>;
    const double inf = INFINITY, nan = std::nan("");
    const auto resized = [](int nx, int ny) -> Change {
        return [=](auto& c) { c.nx = nx, c.ny = ny, c.coefficients.assign(2 * static_cast<size_t>(nx) * ny, 0.01); };
    };
    const auto bound = [](size_t i, double v) -> Change { return [=](auto& c) { c.gridBounds[i] = v; }; };
    const std::vector<Change> valid = {resized(4, 5),
                                       resized(128, 4),
                                       resized(4, 128),
                                       bound(0, std::nextafter(0.5, 0)),
                                       bound(1, std::nextafter(0.4, 0)),
                                       bound(2, 1e308),
                                       bound(3, 1e308),
                                       [](auto& c) { c.coefficients.back() = 1e308; }};
    const std::vector<Change> invalid = {resized(3, 5),
                                         resized(5, 3),
                                         resized(129, 4),
                                         resized(4, 129),
                                         resized(0, 0),
                                         bound(0, 0.5),
                                         bound(0, 0.6),
                                         bound(1, 0.4),
                                         bound(0, nan),
                                         bound(1, -inf),
                                         bound(2, inf),
                                         bound(3, nan),
                                         [](auto& c) { c.gridBounds = {-1e308, -1, 1e308, 1}; },  // The span is not finite
                                         [](auto& c) { c.gridBounds = {-1, -1e308, 1, 1e308}; },
                                         [](auto& c) { c.coefficients.pop_back(); },
                                         [](auto& c) { c.coefficients.push_back(0); },
                                         [=](auto& c) { c.coefficients.back() = nan; },
                                         [=](auto& c) { c.coefficients.front() = -inf; }};
    Rand r(2);
    for(size_t i = 0; i < valid.size() + invalid.size(); ++i) {
        CAPTURE(i);
        const bool good = i < valid.size();
        auto c = randomRefinement(r);
        c.gridBounds = {-0.5, -0.4, 0.5, 0.4};
        dai::CalibrationHandler h;
        h.setDistortionRefinement(B, c);
        const nlohmann::json before = c;
        (good ? valid[i] : invalid[i - valid.size()])(c);
        dai::EepromData e;
        e.distortionRefinements[B] = c;
        if(good) {
            CHECK_NOTHROW(h.setDistortionRefinement(B, c));
            CHECK_NOTHROW(dai::CalibrationHandler(e, true));
            CHECK_NOTHROW(dai::CalibrationHandler::fromJson(e, true));
        } else {
            CHECK_THROWS_AS(h.setDistortionRefinement(B, c), std::invalid_argument);
            CHECK(nlohmann::json(*h.getDistortionRefinement(B)) == before);
            CHECK_THROWS_WITH(dai::CalibrationHandler(e, true), Catch::Matchers::ContainsSubstring("CAM_B"));
            CHECK_THROWS_WITH(dai::CalibrationHandler::fromJson(e, true), Catch::Matchers::ContainsSubstring("CAM_B"));
        }
    }
}

TEST_CASE("a refinement lives exactly as long as the OpenCV model of its camera") {
    Rand r(3);
    for(const size_t stored : {0, 4, 5, 8, 14}) {
        dai::EepromData e;
        std::vector<float> d(14);
        for(size_t i = 0; i < stored; ++i) d[i] = static_cast<float>(r.real(-1, 1));
        const std::vector<float> withoutZeros(d.begin(), d.begin() + static_cast<long>(stored));
        for(const auto s : {B, C}) {
            auto& camera = e.cameraData[s];
            camera.intrinsicMatrix = {{800, 1, 640}, {0, 805, 400}, {0, 0, 1}};
            camera.width = 1280, camera.height = 800, camera.distortionCoeff = withoutZeros;
            e.distortionRefinements[s] = randomRefinement(r);
        }
        const auto check = [&](bool same, const std::function<void(dai::CalibrationHandler&)>& set) {
            dai::CalibrationHandler h(e);
            set(h);
            CHECK(h.getDistortionRefinement(B).has_value() == same);
            CHECK(h.getDistortionRefinement(C).has_value());
        };
        const auto k = e.cameraData[B].intrinsicMatrix;
        for(const bool change : {false, true}) {
            CAPTURE(stored, change);
            const auto step = [&](float v) { return change ? std::nextafter(v, 1e9f) : v; };
            for(const auto& [row, col] : std::vector<std::pair<size_t, size_t>>{{0, 0}, {0, 1}, {0, 2}, {1, 1}, {1, 2}}) {
                CAPTURE(row, col);
                auto m = k;
                m[row][col] = step(m[row][col]);
                check(!change, [&](auto& h) { h.setCameraIntrinsics(B, m, 1280, 800); });
            }
            check(!change, [&](auto& h) { h.setCameraIntrinsics(B, k, 1280 + change, 800); });
            check(!change, [&](auto& h) { h.setCameraIntrinsics(B, k, 1280, 800 + change); });
            for(size_t i = 0; i < 14; ++i) {
                CAPTURE(i);
                auto x = d;
                x[i] = step(x[i]);
                check(!change, [&](auto& h) { h.setDistortionCoefficients(B, x); });
            }
            check(!change, [&](auto& h) { h.setCameraType(B, change ? dai::CameraModel::Fisheye : dai::CameraModel::Perspective); });
        }
        check(true, [&](auto& h) { h.setDistortionCoefficients(B, withoutZeros); });
        check(true, [&](auto& h) {  // Not a part of the OpenCV model
            h.setFov(B, 70);
            h.setLensPosition(B, 3);
            h.setCameraExtrinsics(B, C, {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {1, 2, 3});
        });
        check(false, [&](auto& h) { h.clearDistortionRefinement(B); });
    }
}

TEST_CASE("each calibration format returns each refinement bit for bit and changes nothing else") {
    Rand r(4);
    const auto file = std::filesystem::temp_directory_path() / ("refinement_law_" + std::to_string(std::random_device{}()) + ".json");
    for(int trial = 0; trial < 5; ++trial) {
        dai::CalibrationHandler plain;
        plain.setDistortionCoefficients(B, {0.1f, -0.2f});
        auto h = plain;
        std::map<Socket, dai::DistortionRefinement> expected;
        for(const auto s : {B, C, Socket::CAM_A}) {
            if(!expected.empty() && r.integer(0, 1)) continue;
            auto c = randomRefinement(r);
            c.coefficients[0] = -0.0, c.coefficients[1] = std::numeric_limits<double>::denorm_min(), c.coefficients[2] = 1e308;
            h.setDistortionRefinement(s, expected[s] = c);
        }
        h.eepromToJsonFile(file);
        dai::CalibrationHandler binary;
        REQUIRE(dai::utility::deserialize(dai::utility::serialize(h), binary));
        for(auto copy : {binary, dai::CalibrationHandler::fromJson(nlohmann::json::parse(h.eepromToJson().dump())), dai::CalibrationHandler(file)}) {
            for(const auto s : {Socket::CAM_A, B, C, Socket::CAM_D}) {
                const auto c = copy.getDistortionRefinement(s);
                REQUIRE(c.has_value() == (expected.count(s) == 1));
                if(!c) continue;
                const auto& x = expected[s];
                CHECK((c->nx == x.nx && c->ny == x.ny && c->gridBounds == x.gridBounds));
                REQUIRE(c->coefficients.size() == x.coefficients.size());
                CHECK(std::memcmp(c->coefficients.data(), x.coefficients.data(), sizeof(double) * x.coefficients.size()) == 0);  // -0.0 == 0.0
                copy.clearDistortionRefinement(s);
            }
            CHECK(copy.eepromToJson() == plain.eepromToJson());
        }
    }
    std::filesystem::remove(file);
}

namespace {
struct Stereo : dai::node::StereoDepth {  // Pipeline::create() refuses a device node when the pipeline has no device
    Stereo() : StereoDepth(std::make_unique<dai::StereoDepthProperties>()) {}
};
}  // namespace
TEST_CASE("a pipeline refuses to start exactly when a refinement is invalid or a node cannot apply it") {
    Rand r(5);
    const bool enabled = GENERATE(true, false);
    const int calibration = GENERATE(0, 1, 2);  // Without a refinement, with a valid one, with an invalid one of CAM_C
    const std::string conflict = GENERATE("", "custom mesh", "homography rectification");
    CAPTURE(enabled, calibration, conflict);
    dai::EepromData e;
    if(calibration) e.distortionRefinements = {{B, randomRefinement(r)}, {C, randomRefinement(r)}};
    if(calibration == 2) e.distortionRefinements[C].coefficients.pop_back();
    dai::Pipeline p(false);
    p.setCalibrationData(dai::CalibrationHandler(e));
    p.enableDistortionRefinement(enabled);
    p.create<dai::node::Rectification>()->setRunOnHost(true);
    const auto stereo = std::make_shared<Stereo>();
    p.add(stereo);
    if(conflict == "custom mesh") stereo->properties.mesh.meshSize = 16;
    stereo->enableDistortionCorrection(conflict != "homography rectification");
    std::string message;
    try {
        p.start();
    } catch(const std::exception& ex) {
        message = ex.what();
    }
    using Catch::Matchers::ContainsSubstring;
    if(enabled && calibration == 2)
        CHECK_THAT(message, ContainsSubstring("CAM_C"));
    else if(enabled && calibration == 1 && !conflict.empty())
        CHECK_THAT(message, ContainsSubstring("Distortion refinement is enabled") && ContainsSubstring(conflict));
    else
        CHECK_THAT(message, !ContainsSubstring("efinement"));  // There is no device for the StereoDepth
}
