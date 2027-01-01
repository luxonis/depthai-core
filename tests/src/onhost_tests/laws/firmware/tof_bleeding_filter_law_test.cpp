#include <map>

#include "../../../helpers/law_test.hpp"
#include "pipeline/node/ToF/BleedingFilter.hpp"

using dai::gate::BleedingFilter;
using Parameters = BleedingFilter::Parameters;

namespace {

const int brightEnough = Parameters{}.sourceAmplitude, protectedFrom = Parameters{}.protectAmplitude;

struct Scene {
    cv::Mat depth, amplitude;
};

cv::Mat filtered(BleedingFilter& filter, const Scene& scene, int depthPadding = 0, int amplitudePadding = 0) {
    cv::Mat depth, amplitude;
    cv::copyMakeBorder(scene.depth, depth, 0, 0, 0, depthPadding, cv::BORDER_CONSTANT, 1234);
    cv::copyMakeBorder(scene.amplitude, amplitude, 0, 0, 0, amplitudePadding, cv::BORDER_CONSTANT, 255);
    filter.filterDepth(depth.ptr<uint16_t>(), amplitude.data, scene.depth.cols, scene.depth.rows, depth.cols, amplitude.cols);
    cv::Mat inner = depth.colRange(0, scene.depth.cols), result = inner.clone();
    inner.setTo(1234);
    REQUIRE(cv::countNonZero(depth != 1234) == 0);
    return result;
}

cv::Mat filtered(const Scene& scene, const Parameters& parameters = {}) {
    BleedingFilter filter(parameters);
    return filtered(filter, scene);
}

bool same(const cv::Mat& a, const cv::Mat& b) {
    return maxAbs(a, b) == 0;
}

int removed(const cv::Mat& before, const cv::Mat& after) {
    return cv::countNonZero(before) - cv::countNonZero(after);
}

Scene randomScene(Rand& r, int width, int height, int source, int brightness = 255) {
    Scene scene{cv::Mat(height, width, CV_16UC1), cv::Mat(height, width, CV_8UC1)};
    for(int i = 0; i < width * height; ++i) {
        const int kind = r.integer(0, 9);
        const int around = source + 100 * r.integer(-8, 5), far = r.integer(9998, 10002);
        scene.depth.at<uint16_t>(i / width, i % width) = static_cast<uint16_t>(kind == 0 ? 0 : kind == 1 ? far : std::max(1, around));
        scene.amplitude.at<uint8_t>(i / width, i % width) = static_cast<uint8_t>(kind == 2 ? r.integer(120, brightEnough - 1) : r.integer(0, 127));
    }
    const int x = r.integer(0, width / 2), y = r.integer(0, height / 2);
    const cv::Rect object(x, y, width / 2, height / 2);
    scene.depth(object).setTo(source);
    scene.amplitude(object).setTo(brightness);
    return scene;
}

Scene flatScene(int source, int dim, cv::Size size = {40, 30}) {
    Scene scene{cv::Mat(size, CV_16UC1, cv::Scalar(source)), cv::Mat(size, CV_8UC1, cv::Scalar(dim))};
    scene.amplitude.colRange(0, size.width / 4).setTo(255);
    return scene;
}

}  // namespace

TEST_CASE("Only dim points that are open to the border of the picture are set to 0, the dimmest first") {
    Rand r(seeds(40));
    Parameters parameters;
    parameters.protectAmplitude = r.integer(40, 200);
    const int width = r.integer(12, 50), height = r.integer(12, 40);
    const auto scene = randomScene(r, width, height, r.integer(1000, 9000));
    const auto after = filtered(scene, parameters);
    cv::Mat open, labels;
    cv::copyMakeBorder(scene.amplitude < parameters.protectAmplitude, open, 1, 1, 1, 1, cv::BORDER_CONSTANT, 255);
    cv::connectedComponents(open, labels, 4);
    std::map<int, int> brightestRemoved, dimmestKept;
    for(int i = 0; i < width * height; ++i) {
        const int before = scene.depth.at<uint16_t>(i / width, i % width), now = after.at<uint16_t>(i / width, i % width);
        const int amplitude = scene.amplitude.at<uint8_t>(i / width, i % width);
        const bool mayChange =
            before < 10000 && amplitude < parameters.protectAmplitude && labels.at<int>(i / width + 1, i % width + 1) == labels.at<int>(0, 0);
        REQUIRE((now == before || (now == 0 && mayChange)));
        if(mayChange && before > 0 && now == 0) brightestRemoved[before] = std::max(brightestRemoved[before], amplitude);
        if(mayChange && now > 0) dimmestKept[before] = std::min(dimmestKept.emplace(before, 255).first->second, amplitude);
    }
    for(const auto& [depth, amplitude] : brightestRemoved) {
        CAPTURE(depth);
        CHECK((dimmestKept.count(depth) == 0 || amplitude < dimmestKept[depth]));
    }
    CHECK(removed(scene.depth, after) > 0);
}

TEST_CASE("Without a bright point that has a depth nothing changes") {
    const auto seed = seeds(9);
    Rand r(seed);
    const std::array<int, 3> distances{r.integer(1, 800), r.integer(800, 9000), 9999};
    const int distance = distances[seed % 3], dim = r.integer(1, 60);
    auto scene = flatScene(distance, dim);
    REQUIRE(removed(scene.depth, filtered(scene)) == 30 * 30);
    auto source = scene.depth.colRange(0, 10);
    for(const int noDepth : {0, 10000, 65535}) {
        source.setTo(noDepth);
        CHECK(same(filtered(scene), scene.depth));
    }
    source.setTo(distance);
    scene.amplitude.colRange(10, 40).setTo(1);
    scene.amplitude.colRange(0, 10).setTo(brightEnough - 1);
    CHECK(same(filtered(scene), scene.depth));
    scene.amplitude.colRange(0, 10).setTo(brightEnough);
    CHECK(removed(scene.depth, filtered(scene)) == 30 * 30);
}

TEST_CASE("Points are removed from the near width in front of the bright object to the offset behind it") {
    Rand r(seeds(30));
    Parameters parameters;
    parameters.nearWidthMm = r.integer(400, 2500);
    parameters.offsetMm = r.integer(400, 2500);
    parameters.transitionMm = r.integer(1, 50);
    const int source = r.integer(3500, 6500), away = r.integer(1500, 3000);
    const int other = r.integer(0, 1) ? source + away : source - away;
    auto scene = flatScene(source, 1, {200, 60});
    scene.depth(cv::Rect(0, 0, 50, 20)).setTo(other);
    for(int x = 50; x < 200; ++x) scene.depth.col(x).setTo((x - 50) * 66 + 1);
    scene.amplitude.colRange(50, 200).setTo(r.integer(1, 60));
    const auto after = filtered(scene, parameters);
    const double margin = 4 * parameters.transitionMm + 26;
    int inside = 0, outside = 0;
    for(int x = 50; x < 200; ++x) {
        const double distance = scene.depth.at<uint16_t>(0, x) - source;
        const double front = distance + parameters.nearWidthMm, behind = parameters.offsetMm - distance;
        const int kept = cv::countNonZero(after.col(x));
        if(std::min(front, behind) > margin) {
            ++inside;
            REQUIRE(kept == 0);
        } else if(std::min(front, behind) < -margin) {
            ++outside;
            REQUIRE(kept == 60);
        }
    }
    CHECK(inside > 5);
    CHECK(outside > 5);
}

TEST_CASE("The result does not depend on the direction or the scale of the picture, on padding or on the pictures before") {
    Rand r(seeds(20));
    const int width = r.integer(12, 40), height = r.integer(12, 40), source = r.integer(1000, 9000);
    const auto scene = randomScene(r, width, height, source, r.integer(188, 192));
    BleedingFilter filter({});
    const auto expected = filtered(filter, scene);
    REQUIRE(removed(scene.depth, expected) > 0);
    const auto turned = [](const Scene& s, const auto& turn) {
        Scene out;
        turn(s.depth, out.depth);
        turn(s.amplitude, out.amplitude);
        return out;
    };
    for(int form = 0; form < 5; ++form) {
        const auto turn = [&](const cv::Mat& in, cv::Mat& out) {
            if(form < 3) cv::flip(in, out, form - 1);
            if(form == 3) cv::transpose(in, out);
            if(form == 4) cv::resize(in, out, {}, 2, 2, cv::INTER_NEAREST);
        };
        CAPTURE(form);
        cv::Mat expectedTurned;
        turn(expected, expectedTurned);
        CHECK(same(filtered(filter, turned(scene, turn)), expectedTurned));
    }
    const int depthPadding = r.integer(1, 100), amplitudePadding = r.integer(1, 100);
    CHECK(same(filtered(filter, scene, depthPadding), expected));
    CHECK(same(filtered(filter, scene, 0, amplitudePadding), expected));
    CHECK(same(filtered(filter, scene, depthPadding, amplitudePadding), expected));
    CHECK(same(filtered(filter, {expected, scene.amplitude}), expected));
}

TEST_CASE("A stronger setting or a brighter object removes at least the same points") {
    Rand r(seeds(20));
    const int source = r.integer(1500, 8500);
    auto scene = randomScene(r, 60, 50, source);
    const cv::Rect object{20, 10, r.integer(15, 30), r.integer(15, 30)};
    scene.amplitude.setTo(brightEnough - 1, scene.amplitude >= brightEnough);
    scene.depth(object).setTo(source);
    cv::Mat zone = scene.amplitude(object), before = scene.depth;
    zone.setTo(255);
    int more = 0;
    const auto removesAtLeastTheSame = [&](double strength) {
        Parameters parameters;
        parameters.lambdaA = strength;
        const auto after = filtered(scene, parameters);
        CHECK(cv::countNonZero((before == 0) & (after != 0)) == 0);
        more += removed(before, after) > 0;
        before = after;
    };
    removesAtLeastTheSame(0);
    CHECK(same(before, scene.depth));
    for(const double strength : {5, 20, 40, 60, 104, 200}) removesAtLeastTheSame(strength);
    CHECK(more > 3);
    more = 0;
    before = scene.depth;
    zone.setTo(brightEnough - 1);
    for(int i = 0; i < object.area(); ++i) {
        zone.at<uint8_t>(i / object.width, i % object.width) = 220;
        if(i % 5 == 0) removesAtLeastTheSame(104);
    }
    CHECK(more > 2);
}

TEST_CASE("Points inside a closed bright contour stay, also when the contour is diagonal, and a gap opens it") {
    Rand r(seeds(12));
    const int radius = r.integer(3, 10), cx = r.integer(radius, 39 - radius), cy = r.integer(radius, 29 - radius), dim = r.integer(1, 60);
    auto scene = flatScene(3000, dim, {80, 30});
    scene.amplitude.colRange(40, 80).setTo(255);
    scene.amplitude.colRange(0, 40).setTo(dim);
    cv::Mat inside(scene.depth.size(), CV_8UC1, cv::Scalar(0));
    for(int y = 0; y < 30; ++y) {
        for(int x = 0; x < 40; ++x) {
            const int distance = std::abs(x - cx) + std::abs(y - cy);
            if(distance == radius) scene.amplitude.at<uint8_t>(y, x) = static_cast<uint8_t>(protectedFrom);
            if(distance < radius) inside.at<uint8_t>(y, x) = 255;
        }
    }
    const auto stays = [&] { return cv::countNonZero(filtered(scene).setTo(0, ~inside)); };
    auto closed = filtered(scene);
    CHECK(stays() == cv::countNonZero(inside));
    CHECK(cv::countNonZero(closed.setTo(0, inside | (scene.amplitude >= protectedFrom))) == 0);
    scene.amplitude.at<uint8_t>(cy, cx + radius) = static_cast<uint8_t>(protectedFrom - 1);
    CHECK(stays() == 0);
}

TEST_CASE("A picture of one row or one column is filtered") {
    const int length = GENERATE(2, 3, 17, 400);
    const bool row = GENERATE(true, false);
    auto scene = flatScene(4000, 30, row ? cv::Size(length, 1) : cv::Size(1, length));
    scene.amplitude.setTo(30);
    (row ? scene.amplitude.colRange(0, 1 + length / 8) : scene.amplitude.rowRange(0, 1 + length / 8)).setTo(255);
    CHECK(cv::countNonZero(filtered(scene)) == 1 + length / 8);
}
