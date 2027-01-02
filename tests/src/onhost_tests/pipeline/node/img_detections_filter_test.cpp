#include <algorithm>
#include <limits>
#include <numeric>
#include <optional>
#include <type_traits>

#include "depthai/beta/datatype/ImgDetectionsFilterConfig.hpp"
#include "depthai/beta/node/ImgDetectionsFilter.hpp"
#include "depthai/utility/CompilerWarnings.hpp"
#include "img_detections_filter_test_cases.hpp"
#include "pipeline/utilities/ImgDetectionsFilter/ImgDetectionsFilterImpl.hpp"

using namespace filtertest;

DEPTHAI_BEGIN_SUPPRESS_DEPRECATION_WARNING
static_assert(std::is_same_v<dai::beta::node::ImgDetectionsFilter, dai::node::ImgDetectionsFilter>);
static_assert(std::is_same_v<dai::beta::ImgDetectionsFilterConfig, dai::ImgDetectionsFilterConfig>);
static_assert(std::is_same_v<dai::beta::ImgDetectionsFilterProperties, dai::ImgDetectionsFilterProperties>);
DEPTHAI_END_SUPPRESS_DEPRECATION_WARNING

namespace {
std::shared_ptr<dai::ImgDetections> checkRound(const FilterSettings& settings,
                                               const std::vector<std::shared_ptr<dai::ImgDetections>>& inputs,
                                               const std::vector<ExpectedDetection>& expected,
                                               float tolerance = 1e-4f,
                                               float angleTolerance = 1e-4f) {
    std::vector<std::string> keys;
    for(std::size_t i = 0; i < inputs.size(); ++i) keys.push_back(std::string(1, static_cast<char>('a' + i)));
    FilterHarness h(settings, keys);
    h.pipeline.start();
    for(std::size_t i = 0; i < inputs.size(); ++i) h.send(inputs[i], keys[i]);
    auto output = h.receive();
    REQUIRE(inputs.front()->getTransformation().has_value());
    requireOutput(*output, settings.reference.value_or(*inputs.front()->getTransformation()), expected, tolerance, angleTolerance);
    return output;
}

void checkReferenceRound(FilterHarness& h, bool croppedOutput, bool masked = false) {
    const auto t = transformation(8, 4);
    const std::vector<ExpectedDetection> data = {{6, 2, 2, 2, .9f}, {1, 2, 2, 2, .8f}, {4, 2, 2, 2, .7f}};
    auto input = message(t, data);
    if(masked) input->setSegmentationMask(maskBytes(". . . . . . . .\n1 1 . 2 2 0 0 .\n1 1 . 2 2 0 0 .\n. . . . . . . ."), 8, 4);
    h.send(input);
    auto output = h.receive();
    requireOutput(*output,
                  croppedOutput ? cropped(t, 4, 0, 4, 4) : t,
                  croppedOutput ? std::vector<ExpectedDetection>{{2, 2, 2, 2, .9f}, {0, 2, 2, 2, .7f}} : data,
                  .01f,
                  .01f);
    if(masked) {
        if(croppedOutput)
            requireMask(*output, 4, 4, ". . . .\n1 0 0 .\n1 0 0 .\n. . . .");
        else
            requireMask(*output, 8, 4, ". . . . . . . .\n1 1 . 2 2 0 0 .\n1 1 . 2 2 0 0 .\n. . . . . . . .");
    }
}
}  // namespace

TEST_CASE("ImgDetectionsFilter G-6: dropped rounds consume every key", "[ImgDetectionsFilter][RF-10]") {
    FilterHarness h({}, {"a", "b"}, false, true);
    h.pipeline.start();
    h.send(message(transformation(), {{100, 100, 64, 64, .9f, 11}}), "a");
    h.send(message(transformation(), {{300, 100, 64, 64, .9f, 21}}), "b");
    h.requireNoOutput();
    h.reference(transformation());
    h.send(message(transformation(), {{100, 300, 64, 64, .9f, 12}}), "a");
    h.send(message(transformation(), {{300, 300, 64, 64, .9f, 22}}), "b");
    requireOutput(*h.receive(), transformation(), {{100, 300, 64, 64, .9f, 12}, {300, 300, 64, 64, .9f, 22}});
}

TEST_CASE("ImgDetectionsFilter O-4: strict IoU threshold", "[ImgDetectionsFilter][OV-1]") {
    FilterSettings s;
    s.reference = transformation();
    ExpectedDetection a{200, 200, 100, 100, .9f}, b{200, 200, 100, 50, .8f};
    bool both = true;
    SECTION("above IoU") {
        s.iou = .6f;
    }
    SECTION("below IoU") {
        s.iou = .4f;
        both = false;
    }
    SECTION("exactly equal IoU") {
        s.reference = transformation(8, 4);
        s.iou = .5f;
        a = {2, 2, 4, 4, .9f};
        b = {2, 2, 4, 2, .8f};
    }
    checkRound(s, {message(*s.reference, {a}), message(*s.reference, {b})}, both ? std::vector<ExpectedDetection>{a, b} : std::vector<ExpectedDetection>{a});
}

TEST_CASE("ImgDetectionsFilter O-10: a duplicate cannot join a second group", "[ImgDetectionsFilter][OV-4]") {
    FilterSettings s;
    s.reference = transformation();
    const ExpectedDetection a1{200, 200, 100, 100, .9f}, a2{280, 200, 100, 100, .7f}, b{240, 200, 100, 100, .8f};
    checkRound(s, {message(transformation(), {a1, a2}), message(transformation(), {b})}, {a1, a2});
}

TEST_CASE("ImgDetectionsFilter N-1: within-input overlap modes, ordering, and masks", "[ImgDetectionsFilter][NMS]") {
    runSharedCase("N-1");
}

TEST_CASE("ImgDetectionsFilter N-3: within-input NMS uses strict rotated IoU in pixels", "[ImgDetectionsFilter][NMS]") {
    FilterSettings s;
    s.suppressWithinInputs = true;
    const auto t = transformation(512, 256);
    const ExpectedDetection a{256, 128, 200, 20, .5f, 0, 30}, b{256, 128, 200, 20, .75f, 0, -30}, c{256, 128, 200, 20, .875f, 0, 30};
    SECTION("rotated boxes with overlapping outer rectangles remain distinct") {
        checkRound(s, {message(t, {a, b, c})}, {b, c});
    }
    SECTION("IoU equal to the threshold does not suppress") {
        s.iou = GENERATE(.4f, .5f, 1.5f);
        const std::vector<ExpectedDetection> data = {{128, 128, 100, 100, .75f}, {128, 128, 100, 50, .5f}};
        checkRound(s, {message(t, data)}, *s.iou < .5f ? std::vector<ExpectedDetection>{data[0]} : data);
    }
}

TEST_CASE("ImgDetectionsFilter M-3: maskless inputs never paint boxes", "[ImgDetectionsFilter][MK-2][MK-3][MK-10][MK-14][MK-15]") {
    FilterSettings s;
    s.reference = transformation(8, 4);
    ExpectedDetection a{2, 2, 4, 4, .9f}, b{6, 2, 4, 4, .6f, 1};
    std::vector<ExpectedDetection> expected{a, b};
    std::string inputRow = ". . . . 0 0 0 0", outputRow = ". . . . 1 1 1 1";
    SECTION("M-3a: different labels") {}
    SECTION("M-3b: NMS drops duplicate mask") {
        a.x = b.x = 4;
        b.label = 0;
        expected = {a};
        inputRow = ". . 0 0 0 0 . .";
        outputRow = ". . . . . . . .";
    }
    SECTION("M-3b: average inherits duplicate mask") {
        s.mode = Mode::AVERAGE;
        a.x = b.x = 4;
        b.label = 0;
        expected = {a};
        inputRow = outputRow = ". . 0 0 0 0 . .";
    }
    auto inB = message(*s.reference, {b});
    inB->setSegmentationMask(maskBytes(inputRow + "\n" + inputRow + "\n" + inputRow + "\n" + inputRow), 8, 4);
    const auto out =
        checkRound(s, {message(*s.reference, {a}), inB}, expected, s.mode == Mode::AVERAGE ? 1e-3f : 1e-4f, s.mode == Mode::AVERAGE ? 1e-3f : 1e-4f);
    requireMask(*out, 8, 4, outputRow + "\n" + outputRow + "\n" + outputRow + "\n" + outputRow);
}

TEST_CASE("ImgDetectionsFilter reuses mask geometry with current pixel owners", "[ImgDetectionsFilter][MK-12][RT-4]") {
    const auto t = transformation(4, 2);
    dai::ImgDetectionsFilterConfig config;
    config.overlapMode = Mode::OFF;
    std::vector<dai::impl::MaskRemapCache> cache;
    auto a = message(t, {{2, 1, 4, 2, .5f}, {2, 1, 4, 2, .9f, 1}}), b = message(t, {{2, 1, 4, 2, .75f, 2}});
    a->setSegmentationMask({0, 1}, 2, 1);
    b->setSegmentationMask({0}, 1, 1);
    requireMask(*dai::impl::filterDetectionRound({a, b}, config, t, {}, &cache), 4, 2, "2 2 1 1\n2 2 1 1");
    const auto* mapA = cache[0].sourceIndices.data();
    const auto* mapB = cache[1].sourceIndices.data();

    a = message(t, {{2, 1, 4, 2, .95f}, {2, 1, 4, 2, .4f, 1}});
    b = message(t, {{2, 1, 4, 2, .8f, 2}});
    a->setSegmentationMask({1, 0}, 2, 1);
    b->setSegmentationMask({0}, 1, 1);
    requireMask(*dai::impl::filterDetectionRound({a, b}, config, t, {}, &cache), 4, 2, "2 2 0 0\n2 2 0 0");
    for(auto& d : a->detections) d.confidence = .8f;
    requireMask(*dai::impl::filterDetectionRound({a, b}, config, t, {}, &cache), 4, 2, "1 1 0 0\n1 1 0 0");
    config.sortByConfidence = true;
    a->detections[0].confidence = .5f;
    a->detections[1].confidence = .9f;
    requireMask(*dai::impl::filterDetectionRound({a, b}, config, t, {}, &cache), 4, 2, "0 0 1 1\n0 0 1 1");
    REQUIRE(cache[0].sourceIndices.data() == mapA);
    REQUIRE(cache[1].sourceIndices.data() == mapB);
}

TEST_CASE("ImgDetectionsFilter rebuilds mask geometry when its inputs change", "[ImgDetectionsFilter][MK-8][RT-4][RT-6]") {
    std::optional<dai::ImgTransformation> reference = transformation(4, 4);
    auto input = message(*reference, {{2, 2, 4, 4, .9f}, {2, 2, 4, 4, .8f, 1}});
    input->setSegmentationMask(maskBytes("0 . 1 .\n. 0 . 1\n1 . 0 .\n. 1 . 0"), 4, 4);
    dai::ImgDetectionsFilterConfig config;
    std::vector<dai::impl::MaskRemapCache> cache;
    dai::impl::filterDetectionRound({input}, config, reference, {}, &cache);
    const auto transformations = cache.front().transformations;
    const auto dimensions = cache.front().dimensions;
    SECTION("source crop") {
        input->setTransformation(cropped(transformation(8, 4), 2, 0, 4, 4));
    }
    SECTION("reference rotation with unchanged dimensions") {
        reference->addRotation(90, {2, 2, false});
    }
    SECTION("reference dimensions") {
        reference = scaled(*reference, 2);
    }
    SECTION("source image dimensions") {
        input->setTransformation(transformation(8, 8));
    }
    SECTION("source mask width") {
        input->setSegmentationMask(maskBytes("0 1\n1 0\n0 1\n1 0"), 2, 4);
    }
    SECTION("source mask height") {
        input->setSegmentationMask(maskBytes("0 1 0 1\n1 0 1 0"), 4, 2);
    }
    SECTION("source extrinsics") {
        input->setTransformation(transformation(4, 4, rotation(90)));
    }
    SECTION("source distortion") {
        input->transformation->setDistortionCoefficients({.8f, 0, 0, 0, 0});
    }
    SECTION("change below approximate transformation equality tolerance") {
        input->transformation->addTransformation({{{1, 0, 1e-7f}, {0, 1, 0}, {0, 0, 1}}});
        REQUIRE(input->transformation->isEqualTransformation(*reference));
    }
    const auto cached = dai::impl::filterDetectionRound({input}, config, reference, {}, &cache);
    const auto fresh = dai::impl::filterDetectionRound({input}, config, reference);
    MessageSnapshot(*fresh).requireEqual(*cached);
    REQUIRE((cache.front().transformations != transformations || cache.front().dimensions != dimensions));
    MessageSnapshot(*cached).requireEqual(*dai::impl::filterDetectionRound({input}, config, reference, {}, &cache));
}

TEST_CASE("ImgDetectionsFilter cached mask coordinates preserve invalid pixels and payload bounds", "[ImgDetectionsFilter][MK-9][MK-12]") {
    const auto reference = transformation(8, 4);
    auto input = message(cropped(reference, 2, 0, 4, 4), {{2, 2, 4, 4, .9f}});
    input->setSegmentationMask(std::vector<std::uint8_t>(16, 0), 4, 4);
    dai::ImgDetectionsFilterConfig config;
    std::vector<dai::impl::MaskRemapCache> cache;
    const std::string row = ". . 0 0 0 0 . .";
    requireMask(*dai::impl::filterDetectionRound({input}, config, reference, {}, &cache), 8, 4, row + "\n" + row + "\n" + row + "\n" + row);
    SECTION("current payload is shorter than the cached geometry") {
        input->setData(std::vector<std::uint8_t>{0, 0});
        requireMask(*dai::impl::filterDetectionRound({input}, config, reference, {}, &cache),
                    8,
                    4,
                    ". . 0 0 . . . .\n. . . . . . . .\n. . . . . . . .\n. . . . . . . .");
        input->setSegmentationMask(std::vector<std::uint8_t>(16, 0), 4, 4);
        requireMask(*dai::impl::filterDetectionRound({input}, config, reference, {}, &cache), 8, 4, row + "\n" + row + "\n" + row + "\n" + row);
    }
    SECTION("points behind the source camera stay invalid on cache reuse") {
        input->setTransformation(transformation(4, 4, rotation(180, true)));
        const std::string empty = ". . . . . . . .\n. . . . . . . .\n. . . . . . . .\n. . . . . . . .";
        for(int round = 0; round < 2; ++round) requireMask(*dai::impl::filterDetectionRound({input}, config, reference, {}, &cache), 8, 4, empty);
    }
    SECTION("no reference keeps the direct mask path") {
        requireMask(*dai::impl::filterDetectionRound({input}, config, std::nullopt, {}, &cache), 4, 4, "0 0 0 0\n0 0 0 0\n0 0 0 0\n0 0 0 0");
    }
}

namespace {
struct Object {
    float x, y, width, height;
    std::uint32_t label;
};

struct Scene {
    dai::ImgTransformation reference;
    std::vector<dai::ImgTransformation> cameras;
    std::vector<Object> objects;
};

const std::vector<float> DISTORTION = {-.1f, .02f, 0, 0, 0};

Scene perspectiveScene() {
    const auto reference = transformation();
    return {reference,
            {reference,
             cropped(reference, 64, 32, 384, 384),
             scaled(reference, .5f),
             transformation(512, 512, rotation(12)),
             transformation(512, 512, rotation(8, true)),
             transformation(512, 512, IDENTITY, dai::CameraModel::Perspective, DISTORTION)},
            {{160, 160, 60, 80, 1}, {330, 190, 70, 50, 1}, {250, 340, 80, 70, 2}, {380, 380, 50, 60, 3}}};
}

Scene panoramaScene() {
    // Two pixels per degree; longitude 0 is column 360.
    return {transformation(720, 360, IDENTITY, dai::CameraModel::Equirectangular, {}, 360 / std::acos(-1.0f)),
            {transformation(512, 512, rotation(0, true)),
             transformation(512, 512, rotation(15, true)),
             transformation(512, 512, rotation(-12, true)),
             transformation(512, 512, rotation(5)),
             transformation(512, 512, rotation(10, true)),
             transformation(512, 512, IDENTITY, dai::CameraModel::Perspective, DISTORTION)},
            {{340, 170, 30, 40, 1}, {385, 185, 24, 30, 1}, {360, 215, 28, 28, 2}, {320, 195, 20, 24, 3}}};
}

std::optional<ExpectedDetection> observe(const Scene& scene, const dai::ImgTransformation& camera, const Object& object, float confidence) {
    const dai::RotatedRect box(dai::Point2f(object.x, object.y, false), dai::Size2f(object.width, object.height, false), 0);
    const auto seen = scene.reference.remapRectTo(camera, box);
    const auto size = camera.getSize();
    for(const auto& p : seen.getPoints())
        if(!std::isfinite(p.x) || !std::isfinite(p.y) || p.x < 0 || p.y < 0 || p.x > size.first || p.y > size.second) return std::nullopt;
    return ExpectedDetection{seen.center.x, seen.center.y, seen.size.width, seen.size.height, confidence, object.label, seen.angle};
}

std::vector<dai::ImgDetection> filterRound(const dai::ImgTransformation& reference,
                                           Mode mode,
                                           const std::vector<std::shared_ptr<dai::ImgDetections>>& inputs,
                                           std::optional<std::uint32_t> maxDetections = std::nullopt) {
    FilterSettings s;
    s.reference = reference;
    s.mode = mode;
    s.maxDetections = maxDetections;
    std::vector<std::string> keys;
    for(std::size_t i = 0; i < inputs.size(); ++i) keys.emplace_back(1, static_cast<char>('a' + i));
    FilterHarness h(s, keys);
    h.pipeline.start();
    for(std::size_t i = 0; i < inputs.size(); ++i) h.send(inputs[i], keys[i]);
    return h.receive()->detections;
}

void requireSame(const std::vector<dai::ImgDetection>& actual, const std::vector<dai::ImgDetection>& expected) {
    REQUIRE(actual.size() == expected.size());
    for(std::size_t i = 0; i < actual.size(); ++i) {
        CAPTURE(i);
        REQUIRE(dai::utility::serialize(actual[i]) == dai::utility::serialize(expected[i]));
    }
}
}  // namespace

TEST_CASE("ImgDetectionsFilter C-1: cameras combine consistently with their single camera results", "[ImgDetectionsFilter][OV-1][OV-4][MC-1]") {
    const bool panorama = GENERATE(false, true);
    const auto selection = GENERATE(std::vector<std::size_t>{0, 1},
                                    std::vector<std::size_t>{2, 3},
                                    std::vector<std::size_t>{4, 5},
                                    std::vector<std::size_t>{1, 3, 5},
                                    std::vector<std::size_t>{0, 2, 4});
    CAPTURE(panorama, selection);
    const auto scene = panorama ? panoramaScene() : perspectiveScene();
    std::vector<std::shared_ptr<dai::ImgDetections>> inputs;
    std::vector<std::vector<std::size_t>> objectsOf(selection.size());
    for(std::size_t k = 0; k < selection.size(); ++k) {
        std::vector<ExpectedDetection> seen;
        for(std::size_t j = 0; j < scene.objects.size(); ++j) {
            const auto detection = observe(scene, scene.cameras[selection[k]], scene.objects[j], .9f - .1f * k - .01f * j);
            if(!detection) continue;
            seen.push_back(*detection);
            objectsOf[k].push_back(j);
        }
        inputs.push_back(message(scene.cameras[selection[k]], seen));
    }
    for(std::size_t j = 0; j < scene.objects.size(); ++j) {
        CAPTURE(j);
        REQUIRE(std::count_if(objectsOf.begin(), objectsOf.end(), [j](const auto& objects) { return std::count(objects.begin(), objects.end(), j) > 0; }) >= 2);
    }

    std::vector<std::vector<dai::ImgDetection>> singles;
    for(const auto& input : inputs) {
        singles.push_back(filterRound(scene.reference, Mode::OFF, {input}));
        requireSame(filterRound(scene.reference, Mode::NMS, {input}), singles.back());
    }
    std::vector<dai::ImgDetection> all, firstViews;
    std::vector<bool> reported(scene.objects.size(), false);
    for(std::size_t k = 0; k < singles.size(); ++k) {
        REQUIRE(singles[k].size() == objectsOf[k].size());
        for(std::size_t i = 0; i < singles[k].size(); ++i) {
            all.push_back(singles[k][i]);
            if(reported[objectsOf[k][i]]) continue;
            reported[objectsOf[k][i]] = true;
            firstViews.push_back(singles[k][i]);
        }
    }
    requireSame(filterRound(scene.reference, Mode::OFF, inputs), all);
    const auto nms = filterRound(scene.reference, Mode::NMS, inputs);
    requireSame(nms, firstViews);
    const auto average = filterRound(scene.reference, Mode::AVERAGE, inputs);
    REQUIRE(average.size() == nms.size());
    for(std::size_t i = 0; i < nms.size(); ++i) {
        CAPTURE(i);
        REQUIRE(average[i].label == nms[i].label);
        REQUIRE(average[i].confidence == nms[i].confidence);
    }
    std::vector<std::size_t> order(nms.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&nms](auto a, auto b) { return nms[a].confidence > nms[b].confidence; });
    order.resize(2);
    std::sort(order.begin(), order.end());
    std::vector<dai::ImgDetection> limited;
    for(const auto i : order) limited.push_back(nms[i]);
    requireSame(filterRound(scene.reference, Mode::NMS, inputs, 2), limited);
}
