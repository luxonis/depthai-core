#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#ifdef YOLOV6N_RVC2NG_PATH
    #include <opencv2/imgcodecs.hpp>
    #include <opencv2/imgproc.hpp>
#endif

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/depthai.hpp"
#include "depthai/pipeline/datatype/SpatialImgDetections.hpp"
#include "depthai/pipeline/node/SpatialDetectionNetwork.hpp"

TEST_CASE("SpatialDetectionNetwork sets device for all subnodes", "[rvc2ng]") {
    // Create pipeline
    dai::Pipeline p;
    auto nn = p.create<dai::node::SpatialDetectionNetwork>();
    auto pipelineDevice = p.getDefaultDevice();

    REQUIRE(nn->getDevice() == pipelineDevice);
    REQUIRE(nn->neuralNetwork->getDevice() == pipelineDevice);
    REQUIRE(nn->detectionParser->getDevice() == pipelineDevice);
    REQUIRE(nn->spatialLocationCalculator->getDevice() == pipelineDevice);
}

TEST_CASE("Detection network model description API") {
    // Create pipeline
    dai::Pipeline p;
    auto camera = p.create<dai::node::Camera>()->build();
    auto nn = p.create<dai::node::DetectionNetwork>();
    auto detectionsQueue = nn->out.createOutputQueue();
    // Load NNArchive
    dai::NNModelDescription modelDesc{"yolov6-nano"};
    REQUIRE_NOTHROW(nn->build(camera, modelDesc));
    p.start();

    for(int i = 0; i < 10; i++) {
        auto tensor = detectionsQueue->get<dai::ImgDetections>();
        REQUIRE(tensor != nullptr);
    }
}

TEST_CASE("Detection network NNArchive API") {
    // Create pipeline
    dai::Pipeline p;
    auto camera = p.create<dai::node::Camera>()->build();
    auto nn = p.create<dai::node::DetectionNetwork>();
    auto detectionsQueue = nn->out.createOutputQueue();
    // Load NNArchive
    auto platform = p.getDefaultDevice()->getPlatformAsString();
    dai::NNModelDescription modelDesc{"yolov6-nano", platform};
    auto nnArchive = dai::NNArchive(dai::getModelFromZoo(modelDesc));
    REQUIRE_NOTHROW(nn->build(camera, nnArchive));
    p.start();

    for(int i = 0; i < 10; i++) {
        auto tensor = detectionsQueue->get<dai::ImgDetections>();
        REQUIRE(tensor != nullptr);
    }
}

TEST_CASE("SpatialDetectionNetwork model description API") {
    // Create pipeline
    dai::Pipeline p;
    auto camera = p.create<dai::node::Camera>()->build();
    auto left = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    auto right = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);
    auto stereo = p.create<dai::node::StereoDepth>()->build(*left->requestOutput(std::make_pair(640, 400)), *right->requestOutput(std::make_pair(640, 400)));
    stereo->setSubpixel(false);

    dai::NNModelDescription modelDesc{"yolov6-nano"};
    // Load NNArchive
    auto nn = p.create<dai::node::SpatialDetectionNetwork>();
    REQUIRE_NOTHROW(nn->build(camera, stereo, modelDesc));
    auto detectionsQueue = nn->out.createOutputQueue();
    p.start();

    for(int i = 0; i < 10; i++) {
        auto tensor = detectionsQueue->get<dai::SpatialImgDetections>();
        REQUIRE(tensor != nullptr);
    }
}

TEST_CASE("SpatialDetectionNetwork NNArchive API") {
    // Create pipeline
    dai::Pipeline p;
    auto camera = p.create<dai::node::Camera>()->build();
    auto left = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    auto right = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);
    auto stereo = p.create<dai::node::StereoDepth>()->build(*left->requestOutput(std::make_pair(640, 400)), *right->requestOutput(std::make_pair(640, 400)));
    stereo->setSubpixel(false);
    // Load NNArchive
    auto platform = p.getDefaultDevice()->getPlatformAsString();
    dai::NNModelDescription modelDesc{"yolov6-nano", platform};
    auto nnArchive = dai::NNArchive(dai::getModelFromZoo(modelDesc));
    auto nn = p.create<dai::node::SpatialDetectionNetwork>();
    REQUIRE_NOTHROW(nn->build(camera, stereo, nnArchive));
    auto detectionsQueue = nn->out.createOutputQueue();
    p.start();

    for(int i = 0; i < 10; i++) {
        auto tensor = detectionsQueue->get<dai::SpatialImgDetections>();
        REQUIRE(tensor != nullptr);
    }
}

TEST_CASE("SpatialDetectionNetwork model description API with Depth source") {
    dai::Pipeline p;
    auto camera = p.create<dai::node::Camera>()->build();
    auto depth = p.create<dai::node::Depth>()->build(dai::node::Depth::Algorithm::AUTO, 30.0f, std::pair<uint32_t, uint32_t>{640, 400});

    dai::NNModelDescription modelDesc{"yolov6-nano"};
    auto nn = p.create<dai::node::SpatialDetectionNetwork>();
    REQUIRE_NOTHROW(nn->build(camera, depth, modelDesc));

    auto detectionsQueue = nn->out.createOutputQueue();
    p.start();

    for(int i = 0; i < 10; i++) {
        auto tensor = detectionsQueue->get<dai::SpatialImgDetections>();
        REQUIRE(tensor != nullptr);
    }
}

#ifdef YOLOV6N_RVC2NG_PATH
TEST_CASE("SpatialDetectionNetwork projects real detections onto a known depth plane", "[.][rvc2ng]") {
    using namespace std::chrono_literals;
    dai::Pipeline pipeline;
    const dai::NNArchive archive{YOLOV6N_RVC2NG_PATH};
    auto network = pipeline.create<dai::node::SpatialDetectionNetwork>();
    network->setNNArchive(archive);
    network->setDepthLowerThreshold(500);
    network->setDepthUpperThreshold(2000);
    network->setBoundingBoxScaleFactor(0.5f);
    auto images = network->input.createInputQueue();
    auto depths = network->inputDepth.createInputQueue();
    auto spatial = network->out.createOutputQueue();
    auto frames = network->passthrough.createOutputQueue();
    auto depthFrames = network->passthroughDepth.createOutputQueue();

    const auto size = archive.getInputSize();
    REQUIRE(size.has_value());
    const auto [width, height] = *size;
    auto image = cv::imread(KITCHEN_IMAGE_PATH);
    REQUIRE_FALSE(image.empty());
    cv::resize(image, image, cv::Size(width, height));
    const auto cx = width / 2.0f;
    const auto cy = height / 2.0f;
    dai::ImgTransformation transform(width, height, {{{400, 0, cx}, {0, 360, cy}, {0, 0, 1}}});

    pipeline.start();
    // The second plane is outside the configured range. Detections must survive with zero XYZ.
    for(const int distance : {1200, 2500}) {
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(image, dai::ImgFrame::Type::BGR888p);
        frame->setTransformation(transform);
        frame->setSequenceNum(distance);
        auto depth = std::make_shared<dai::ImgFrame>();
        depth->setCvFrame(cv::Mat(height, width, CV_16UC1, cv::Scalar(distance)), dai::ImgFrame::Type::RAW16);
        depth->setTransformation(transform);
        depth->setSequenceNum(distance + 1);
        images->send(frame);
        depths->send(depth);

        bool timedOut = false;
        auto result = spatial->get<dai::SpatialImgDetections>(10s, timedOut);
        REQUIRE(result);
        REQUIRE_FALSE(result->detections.empty());
        CHECK(result->getSequenceNum() == frame->getSequenceNum());
        REQUIRE(result->transformation.has_value());
        CHECK(result->transformation->isAlignedTo(transform));
        auto rgb = frames->get<dai::ImgFrame>(5s, timedOut);
        auto raw = depthFrames->get<dai::ImgFrame>(5s, timedOut);
        REQUIRE(rgb);
        REQUIRE(raw);
        CHECK(rgb->getSequenceNum() == frame->getSequenceNum());
        CHECK(raw->getSequenceNum() == depth->getSequenceNum());
        CHECK(raw->getFrame().at<std::uint16_t>(0, 0) == distance);

        const float z = distance == 1200 ? 1200.0f : 0.0f;
        for(const auto& detection : result->detections) {
            const auto center = detection.getBoundingBox().denormalize(width, height).center;
            CHECK(detection.spatialCoordinates.x == Catch::Approx((center.x - cx) * z / 400).margin(0.01));
            CHECK(detection.spatialCoordinates.y == Catch::Approx((center.y - cy) * z / 360).margin(0.01));
            CHECK(detection.spatialCoordinates.z == z);
        }
    }
}
#endif
