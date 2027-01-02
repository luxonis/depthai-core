#include "img_detections_filter_test_harness.hpp"

using namespace filtertest;

TEST_CASE("ImgDetectionsFilter invalid messages stop the pipeline without terminating the process", "[ImgDetectionsFilter][ER-5]") {
    FilterSettings settings;
    settings.reference = transformation();
    FilterHarness h(settings);
    auto detections = message();
    std::shared_ptr<dai::ADatatype> input = detections;
    SECTION("wrong input datatype") {
        input = std::make_shared<dai::ImgFrame>();
    }
    SECTION("unsupported panorama input remap") {
        detections->setTransformation(transformation(512, 512, IDENTITY, dai::CameraModel::Equirectangular));
    }
    SECTION("unsupported distortion model") {
        detections->setTransformation(transformation(512, 512, IDENTITY, dai::CameraModel::RadialDivision, {.2f}));
    }
    h.pipeline.start();
    h.node->inputs["cam"].send(input);
    h.requireStopped();
}
