#include <limits>
#include <opencv2/imgproc.hpp>

#include "depthai/pipeline/node/Stitching.hpp"
#include "img_detections_filter_test_harness.hpp"

using namespace filtertest;

TEST_CASE("ImgDetectionsFilter chooses boxes from visible panorama sources", "[ImgDetectionsFilter][Stitching]") {
    bool useMasks = true;
    auto seamFinder = dai::node::Stitching::SeamFinder::NONE;
    FilterSettings settings;
    settings.mode = Mode::NMS;
    SECTION("direct composition") {}
    SECTION("blended composition") {
        seamFinder = dai::node::Stitching::SeamFinder::VORONOI;
    }
    SECTION("averaging also excludes hidden sources") {
        settings.mode = Mode::AVERAGE;
    }
    SECTION("unlinked masks preserve confidence selection") {
        useMasks = false;
    }
    FilterHarness h(settings, {"a", "b"});
    auto stitching = h.pipeline.create<dai::node::Stitching>()->build(2);
    stitching->setCameraModel(dai::CameraModel::Perspective);
    stitching->setSeamFinder(seamFinder);
    h.linkReference(stitching->out);
    if(useMasks) {
        stitching->outSourceMasks["input0"].link(h.node->inputSourceMasks["a"]);
        stitching->outSourceMasks["input1"].link(h.node->inputSourceMasks["b"]);
    }
    const auto panoramaQueue = stitching->out.createOutputQueue();
    const auto mask0Queue = stitching->outSourceMasks["input0"].createOutputQueue();
    const auto mask1Queue = stitching->outSourceMasks["input1"].createOutputQueue();
    std::array<std::shared_ptr<dai::InputQueue>, 2> imageQueues = {stitching->inputs["input0"].createInputQueue(),
                                                                   stitching->inputs["input1"].createInputQueue()};
    auto camera = transformation();
    auto extrinsics = camera.getExtrinsics();
    extrinsics.toDeviceId = "test-rig";
    camera.setExtrinsics(extrinsics);
    h.pipeline.start();
    for(std::size_t i = 0; i < imageQueues.size(); ++i) {
        cv::Mat pixels(512, 512, CV_8UC3, cv::Scalar(32, 32, 32));
        cv::rectangle(pixels, cv::Rect(i == 0 ? 236 : 216, 216, 81, 81), i == 0 ? cv::Scalar(0, 0, 255) : cv::Scalar(0, 255, 0), cv::FILLED);
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(pixels, dai::ImgFrame::Type::BGR888i);
        frame->setTransformation(camera);
        frame->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(10)));
        imageQueues[i]->send(frame);
    }
    bool timedOut = false;
    const auto panorama = panoramaQueue->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(panorama != nullptr);
    const auto hidden = mask0Queue->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(hidden != nullptr);
    const auto visible = mask1Queue->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(visible != nullptr);
    REQUIRE(hidden->getTransformation().isEqualTransformation(panorama->getTransformation()));
    REQUIRE(visible->getTransformation().isEqualTransformation(panorama->getTransformation()));
    REQUIRE(hidden->getCvFrame().at<std::uint8_t>(256, 276) == 0);
    REQUIRE(visible->getCvFrame().at<std::uint8_t>(256, 256) > 0);
    // The stitcher delivers to the test queues and to the filter in turn. Make sure the filter has the reference and the masks first.
    FilterHarness::waitForMessage(h.node->inputReference);
    if(useMasks)
        for(const auto* key : {"a", "b"}) FilterHarness::waitForMessage(h.node->inputSourceMasks[key]);
    for(int round = 0; round < 2; ++round) {
        h.send(message(camera, {{276, 256, 80, 80, .9f, 1}}), "a");
        h.send(message(camera, {{256, 256, 80, 80, .8f, 1}}), "b");
        const auto out = h.receive();
        REQUIRE(out->detections.size() == 1);
        const auto box = out->detections[0].getBoundingBox().denormalize(panorama->getWidth(), panorama->getHeight());
        REQUIRE_THAT(box.center.x, Catch::Matchers::WithinAbs(useMasks ? 256 : 276, .2));
        REQUIRE_THAT(out->detections[0].confidence, Catch::Matchers::WithinAbs(useMasks ? .8 : .9, .001));
        cv::Mat green;
        cv::inRange(panorama->getCvFrame(), cv::Scalar(0, 64, 0), cv::Scalar(64, 255, 64), green);
        REQUIRE(cv::countNonZero(green) > 0);
        if(useMasks) {
            const auto bounds = cv::boundingRect(green);
            REQUIRE_THAT(box.center.x, Catch::Matchers::WithinAbs(bounds.x + bounds.width / 2.0, 1.5));
        }
    }
}

TEST_CASE("ImgDetectionsFilter latches and updates optional source masks", "[ImgDetectionsFilter][Stitching]") {
    FilterSettings settings;
    settings.reference = transformation();
    FilterHarness h(settings);
    h.linkMask();
    h.pipeline.start();
    SECTION("missing mask") {}
    SECTION("mismatched mask transformation") {
        auto mismatched = std::make_shared<dai::ImgFrame>();
        mismatched->setTransformation(scaled(transformation(), .5f));
        h.sendMask(mismatched);
    }
    auto unmasked = message();
    unmasked->setSequenceNum(1);
    h.sendTaken(unmasked);
    h.requireNoOutput();
    auto mask = std::make_shared<dai::ImgFrame>();
    cv::Mat pixels(512, 512, CV_8U, cv::Scalar(255));
    pixels(cv::Rect(0, 0, 256, 512)).setTo(0);
    mask->setCvFrame(pixels, dai::ImgFrame::Type::GRAY8);
    mask->setTransformation(transformation());
    h.sendMask(mask);
    for(int round = 0; round < 2; ++round) {
        h.send(message(transformation(), {{100, 100, 64, 64, .9f, 1}, {400, 100, 64, 64, .8f, 2}}));
        const auto out = h.receive();
        REQUIRE(out->getSequenceNum() == 42);
        requireOutput(*out, transformation(), {{400, 100, 64, 64, .8f, 2}});
    }
    auto replacement = std::make_shared<dai::ImgFrame>();
    replacement->setCvFrame(cv::Mat::zeros(512, 512, CV_8U), dai::ImgFrame::Type::GRAY8);
    replacement->setTransformation(transformation());
    h.sendMask(replacement);
    h.send(message(transformation(), {{400, 100, 64, 64, .8f, 2}}));
    REQUIRE(h.receive()->detections.empty());
}

TEST_CASE("ImgDetectionsFilter source visibility respects rotated and clipped footprints", "[ImgDetectionsFilter][Stitching]") {
    FilterSettings settings;
    settings.reference = transformation();
    FilterHarness h(settings);
    h.linkMask();
    cv::Mat pixels(512, 512, CV_8U, cv::Scalar(0));
    ExpectedDetection detection{256, 256, 80, 40, .9f, 0, 45};
    bool visible = true;
    SECTION("visible away from the center") {
        pixels.at<std::uint8_t>(256, 270) = 255;
    }
    SECTION("pixel in enclosing bounds but outside the rotated box") {
        pixels.at<std::uint8_t>(220, 220) = 255;
        visible = false;
    }
    SECTION("center outside image but part of the box remains visible") {
        pixels.setTo(255);
        detection = {-16, 256, 128, 128, .9f, 0};
    }
    auto mask = std::make_shared<dai::ImgFrame>();
    mask->setCvFrame(pixels, dai::ImgFrame::Type::GRAY8);
    mask->setTransformation(*settings.reference);
    mask->setStride(520);
    mask->fb.p1Offset = 3;
    std::vector<std::uint8_t> data(3 + 520 * 512, 0);
    for(int y = 0; y < pixels.rows; ++y) std::copy_n(pixels.ptr<std::uint8_t>(y), pixels.cols, data.begin() + 3 + y * 520);
    mask->setData(data);
    h.pipeline.start();
    h.sendMask(mask);
    h.send(message(transformation(), {detection}));
    requireOutput(*h.receive(), *settings.reference, visible ? std::vector<ExpectedDetection>{detection} : std::vector<ExpectedDetection>{});
}
