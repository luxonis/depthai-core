#include "img_detections_filter_test_harness.hpp"

using namespace filtertest;

namespace {
const Rotation BACKWARD = {{{-1, 0, 0}, {0, 1, 0}, {0, 0, -1}}}, BACKWARD_UPSIDE_DOWN = {{{1, 0, 0}, {0, -1, 0}, {0, 0, -1}}};

dai::ImgTransformation degreePanorama() {
    return transformation(360, 180, IDENTITY, dai::CameraModel::Equirectangular, {}, 360 / (2 * std::acos(-1.0f)));
}

ExpectedDetection span(float from, float to, float confidence = .9f) {
    const auto column = [](float degrees) { return 256 + 256 * std::tan(degrees * std::acos(-1.0f) / 180); };
    return {(column(from) + column(to)) / 2, 256, column(to) - column(from), 120, confidence, 5};
}

void requireColumns(const dai::ImgDetections& out, const std::vector<std::array<float, 2>>& columns, float tolerance = .02f) {
    REQUIRE(out.detections.size() == columns.size());
    for(std::size_t i = 0; i < columns.size(); ++i) {
        CAPTURE(i);
        const auto box = out.detections[i].getBoundingBox().denormalize(360, 180);
        REQUIRE_THAT(box.center.x - box.size.width / 2, Catch::Matchers::WithinAbs(columns[i][0], tolerance));
        REQUIRE_THAT(box.center.x + box.size.width / 2, Catch::Matchers::WithinAbs(columns[i][1], tolerance));
    }
}

std::shared_ptr<dai::ImgFrame> halfMask(bool right) {
    auto mask = std::make_shared<dai::ImgFrame>();
    mask->setType(dai::ImgFrame::Type::GRAY8);
    mask->setSize(360, 180);
    mask->setTransformation(degreePanorama());
    std::vector<std::uint8_t> pixels(360 * 180, 0);
    for(std::size_t i = 0; i < pixels.size(); ++i)
        if((i % 360 >= 180) == right) pixels[i] = 255;
    mask->setData(pixels);
    return mask;
}
}  // namespace

TEST_CASE("ImgDetectionsFilter keeps a fragment that any camera of the duplicate group sees", "[ImgDetectionsFilter][panorama]") {
    // Both cameras report longitudes 172 to 192. The mask of camera a shows only the 8 px part at the right canvas edge,
    // the mask of camera b only the 12 px part at the left edge, so camera b has the greater visible fraction.
    FilterSettings s;
    s.reference = degreePanorama();
    s.mode = GENERATE(Mode::OFF, Mode::NMS, Mode::AVERAGE);
    FilterHarness h(s, {"a", "b"});
    h.linkMask("a");
    h.linkMask("b");
    h.pipeline.start();
    h.sendMask(halfMask(true), "a");
    h.sendMask(halfMask(false), "b");
    h.send(message(transformation(512, 512, BACKWARD), {span(-8, 12, .9f)}), "a");
    h.send(message(transformation(512, 512, BACKWARD), {span(-8, 12, .8f)}), "b");
    if(*s.mode == Mode::OFF)
        requireColumns(*h.receive(), {{352, 360}, {0, 12}});
    else
        requireColumns(*h.receive(), {{0, 12}, {352, 360}});
}

TEST_CASE("ImgDetectionsFilter keeps wrapped mask indices with their fragments", "[ImgDetectionsFilter][panorama]") {
    const auto model = GENERATE(dai::CameraModel::Equirectangular, dai::CameraModel::Cylindrical);
    FilterSettings s;
    s.reference = transformation(256, 128, IDENTITY, model, {}, 256 / (2 * std::acos(-1.0f)));
    int visibleSide = 0;
    SECTION("both fragments") {}
    SECTION("left fragment visible") {
        visibleSide = -1;
    }
    SECTION("right fragment visible") {
        visibleSide = 1;
    }
    SECTION("maximum count removes a fragment") {
        s.maxDetections = 1;
    }
    FilterHarness h(s);
    h.linkMask();
    auto mask = std::make_shared<dai::ImgFrame>();
    mask->setType(dai::ImgFrame::Type::GRAY8);
    mask->setSize(256, 128);
    mask->setTransformation(*s.reference);
    std::vector<std::uint8_t> visible(256 * 128, 255);
    for(std::size_t i = 0; i < visible.size(); ++i)
        if((visibleSide < 0 && i % 256 >= 128) || (visibleSide > 0 && i % 256 < 128)) visible[i] = 0;
    mask->setData(visible);
    const auto input = message(transformation(512, 512, rotation(179, true)), {{256, 256, 80, 120}});
    input->setSegmentationMask(std::vector<std::uint8_t>(8 * 8, 0), 8, 8);
    h.pipeline.start();
    h.sendMask(mask);
    h.send(input);
    const auto out = h.receive();
    REQUIRE(out->detections.size() == (visibleSide != 0 || s.maxDetections ? 1 : 2));
    REQUIRE(out->getMaskData().has_value());
    REQUIRE(out->getSegmentationMaskWidth() == 256);
    REQUIRE(out->getSegmentationMaskHeight() == 128);
    const auto bytes = *out->getMaskData();
    std::vector<std::size_t> counts(out->detections.size(), 0);
    for(std::size_t i = 0; i < bytes.size(); ++i) {
        if(bytes[i] == 255) continue;
        REQUIRE(bytes[i] < out->detections.size());
        ++counts[bytes[i]];
        const auto& detection = out->detections[bytes[i]];
        const float x = (i % 256 + .5f) / 256;
        REQUIRE(x >= detection.xmin);
        REQUIRE(x <= detection.xmax);
    }
    for(const auto count : counts) REQUIRE(count > 0);
    if(visibleSide != 0) REQUIRE((out->detections[0].getBoundingBox().center.x < .5f) == (visibleSide < 0));
}

TEST_CASE("ImgDetectionsFilter preserves bounds in a rotated panorama", "[ImgDetectionsFilter][panorama]") {
    FilterSettings s;
    s.reference = transformation(256, 128, IDENTITY, dai::CameraModel::Equirectangular, {}, 256 / (2 * std::acos(-1.0f)));
    s.reference->addRotation(90, dai::Point2f(128, 64, false));
    FilterHarness h(s);
    h.pipeline.start();
    h.send(message(transformation(), {{256, 256, 80, 120}}));
    const auto out = h.receive();
    REQUIRE(out->detections.size() == 1);
    const float focal = 256 / (2 * std::acos(-1.0f));
    const auto box = out->detections[0].getBoundingBox().denormalize(256, 128);
    REQUIRE_THAT(box.center.x, Catch::Matchers::WithinAbs(128, .02));
    REQUIRE_THAT(box.center.y, Catch::Matchers::WithinAbs(64, .02));
    REQUIRE_THAT(box.size.width, Catch::Matchers::WithinAbs(2 * focal * std::atan(60.f / 256), .02));
    REQUIRE_THAT(box.size.height, Catch::Matchers::WithinAbs(2 * focal * std::atan(40.f / 256), .02));
}

TEST_CASE("ImgDetectionsFilter keeps full longitude coverage around a pole", "[ImgDetectionsFilter][panorama]") {
    // One pixel is one degree. The box corners lie 35.264 degrees from the pole, its edge midpoints 26.565 degrees.
    float sign = 1, side = 256, minY = 0, maxY = 35.264f;
    bool crop = false;
    auto model = dai::CameraModel::Equirectangular;
    SECTION("north pole") {}
    SECTION("south pole") {
        sign = -1;
        minY = 144.736f;
        maxY = 180;
    }
    SECTION("crop inside the former longitude gap") {
        crop = true;
        minY = -33;
        maxY = 2.264f;
    }
    SECTION("cylindrical pole reaches the canvas edge") {
        // The sampled edges span rows 16.661 to 38.142; the pole lies at infinity above them.
        model = dai::CameraModel::Cylindrical;
        side = 400;
        maxY = 38.142f;
    }
    FilterSettings s;
    s.reference = transformation(360, 180, IDENTITY, model, {}, 360 / (2 * std::acos(-1.0f)));
    if(crop) s.reference->addCrop(226, 33, 1, 3);
    const Rotation pitch = {{{1, 0, 0}, {0, 0, -sign}, {0, sign, 0}}};
    FilterHarness h(s);
    h.pipeline.start();
    h.send(message(transformation(512, 512, pitch), {{256, 256, side, side}}));
    const auto out = h.receive();
    REQUIRE(out->detections.size() == 1);
    const auto size = s.reference->getSize();
    const auto box = out->detections[0].getBoundingBox().denormalize(size.first, size.second);
    REQUIRE_THAT(box.center.x, Catch::Matchers::WithinAbs(crop ? -46 : 180, .01));
    REQUIRE_THAT(box.size.width, Catch::Matchers::WithinAbs(360, .01));
    REQUIRE_THAT(box.center.y, Catch::Matchers::WithinAbs((minY + maxY) / 2, .01));
    REQUIRE_THAT(box.size.height, Catch::Matchers::WithinAbs(maxY - minY, .01));
}
