#include "depthai/pipeline/node/Vpp.hpp"

#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>

#include "depthai/depthai.hpp"

using namespace dai;

std::shared_ptr<ImgFrame> openCvToFrame(const cv::Mat& mat, ImgFrame::Type type) {
    auto frame = std::make_shared<ImgFrame>();
    frame->setType(type);

    // Set width and height
    frame->setWidth(mat.cols);
    frame->setHeight(mat.rows);

    // Determine number of bytes per pixel
    size_t totalBytes = mat.total() * mat.elemSize();

    // Copy data
    if(mat.isContinuous()) {
        frame->setData(std::vector<uint8_t>(reinterpret_cast<uint8_t*>(mat.data), reinterpret_cast<uint8_t*>(mat.data) + totalBytes));
    } else {
        std::vector<uint8_t> data;
        data.reserve(totalBytes);
        for(int i = 0; i < mat.rows; ++i) {
            const uint8_t* rowPtr = reinterpret_cast<const uint8_t*>(mat.ptr(i));
            data.insert(data.end(), rowPtr, rowPtr + mat.cols * mat.elemSize());
        }
        frame->setData(data);
    }

    return frame;
}

TEST_CASE("DepthAI VPP RAW8") {
    const bool groupedInput = GENERATE(true, false);
    // Configure VPP
    auto vppConfig = std::make_shared<VppConfig>();
    vppConfig->maxPatchSize = 20;
    vppConfig->patchColoringType = VppConfig::PatchColoringType::MAXDIST;
    vppConfig->blending = 0.5f;
    vppConfig->uniformPatch = true;

    // Modify nested injection parameters
    vppConfig->injectionParameters.textureThreshold = 4.0;
    vppConfig->injectionParameters.useInjection = true;

    // Build the pipeline
    Pipeline pipeline;
    auto vpp = pipeline.create<node::Vpp>();
    vpp->sync->setTimestampSource(node::Sync::TimestampSource::HOST);
    auto syncQueue = groupedInput ? vpp->syncedInputs.createInputQueue() : nullptr;
    auto leftQueue = groupedInput ? nullptr : vpp->left.createInputQueue();
    auto rightQueue = groupedInput ? nullptr : vpp->right.createInputQueue();
    auto disparityQueue = groupedInput ? nullptr : vpp->disparity.createInputQueue();
    auto confidenceQueue = groupedInput ? nullptr : vpp->confidence.createInputQueue();
    auto configQueue = vpp->inputConfig.createInputQueue();
    auto outLeftQueue = vpp->leftOut.createOutputQueue();
    auto outRightQueue = vpp->rightOut.createOutputQueue();

    // Send config
    configQueue->send(vppConfig);

    // Create fake disparity and confidence frames
    cv::Mat disparity(16, 16, CV_16UC1, cv::Scalar(32));
    cv::Mat confidence(16, 16, CV_16UC1, cv::Scalar(0));

    cv::Mat left(1280, 800, CV_8UC1, cv::Scalar(0));
    cv::Mat right(1280, 800, CV_8UC1, cv::Scalar(0));

    auto leftFrame = std::make_shared<ImgFrame>();
    leftFrame->setCvFrame(left, ImgFrame::Type::RAW8);

    auto rightFrame = std::make_shared<ImgFrame>();
    rightFrame->setCvFrame(right, ImgFrame::Type::RAW8);

    auto disparityFrame = std::make_shared<ImgFrame>();
    disparityFrame->setCvFrame(disparity, ImgFrame::Type::RAW16);

    auto confidenceFrame = std::make_shared<ImgFrame>();
    confidenceFrame->setCvFrame(confidence, ImgFrame::Type::RAW16);

    pipeline.start();
    const auto timestamp = std::chrono::steady_clock::now();
    leftFrame->setTimestamp(timestamp);
    rightFrame->setTimestamp(timestamp);
    disparityFrame->setTimestamp(timestamp);
    confidenceFrame->setTimestamp(timestamp);
    if(groupedInput) {
        auto group = std::make_shared<MessageGroup>();
        group->add("left", leftFrame);
        group->add("right", rightFrame);
        group->add("disparity", disparityFrame);
        group->add("confidence", confidenceFrame);
        syncQueue->send(group);
    } else {
        leftQueue->send(leftFrame);
        rightQueue->send(rightFrame);
        disparityQueue->send(disparityFrame);
        confidenceQueue->send(confidenceFrame);
    }

    // Try to read outputs
    bool timedOut = false;
    auto leftOut = outLeftQueue->get<ImgFrame>(std::chrono::seconds(10), timedOut);
    REQUIRE_FALSE(timedOut);
    auto rightOut = outRightQueue->get<ImgFrame>(std::chrono::seconds(10), timedOut);
    REQUIRE_FALSE(timedOut);

    bool gotOutput = (leftOut && rightOut);

    REQUIRE(gotOutput);  // ✅ Pass if any output frame was received

    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("DepthAI VPP gray8") {
    using namespace dai;

    // Configure VPP
    auto vppConfig = std::make_shared<VppConfig>();
    vppConfig->maxPatchSize = 20;
    vppConfig->patchColoringType = VppConfig::PatchColoringType::MAXDIST;
    vppConfig->blending = 0.5f;
    vppConfig->uniformPatch = true;

    // Modify nested injection parameters
    vppConfig->injectionParameters.textureThreshold = 4.0;
    vppConfig->injectionParameters.useInjection = true;

    // Build the pipeline
    Pipeline pipeline;
    auto vpp = pipeline.create<node::Vpp>();
    vpp->sync->setTimestampSource(node::Sync::TimestampSource::HOST);
    auto leftQueue = vpp->left.createInputQueue();
    auto rightQueue = vpp->right.createInputQueue();
    auto disparityQueue = vpp->disparity.createInputQueue();
    auto confidenceQueue = vpp->confidence.createInputQueue();
    auto configQueue = vpp->inputConfig.createInputQueue();
    auto outLeftQueue = vpp->leftOut.createOutputQueue();
    auto outRightQueue = vpp->rightOut.createOutputQueue();

    // Send config
    configQueue->send(vppConfig);

    // Create fake disparity and confidence frames
    cv::Mat disparity(16, 16, CV_16UC1, cv::Scalar(32));
    cv::Mat confidence(16, 16, CV_16UC1, cv::Scalar(0));

    cv::Mat left(1280, 800, CV_8UC1, cv::Scalar(0));
    cv::Mat right(1280, 800, CV_8UC1, cv::Scalar(0));

    auto leftFrame = std::make_shared<ImgFrame>();
    leftFrame->setCvFrame(left, ImgFrame::Type::GRAY8);

    auto rightFrame = std::make_shared<ImgFrame>();
    rightFrame->setCvFrame(right, ImgFrame::Type::GRAY8);

    auto disparityFrame = std::make_shared<ImgFrame>();
    disparityFrame->setCvFrame(disparity, ImgFrame::Type::RAW16);

    auto confidenceFrame = std::make_shared<ImgFrame>();
    confidenceFrame->setCvFrame(confidence, ImgFrame::Type::RAW16);

    pipeline.start();
    const auto timestamp = std::chrono::steady_clock::now();
    leftFrame->setTimestamp(timestamp);
    rightFrame->setTimestamp(timestamp);
    disparityFrame->setTimestamp(timestamp);
    confidenceFrame->setTimestamp(timestamp);
    leftQueue->send(leftFrame);
    rightQueue->send(rightFrame);
    disparityQueue->send(disparityFrame);
    confidenceQueue->send(confidenceFrame);

    // Try to read outputs
    auto leftOut = outLeftQueue->get<ImgFrame>();
    auto rightOut = outRightQueue->get<ImgFrame>();

    bool gotOutput = (leftOut && rightOut);

    REQUIRE(gotOutput);  // ✅ Pass if any output frame was received

    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("DepthAI VPP multiple configs without recreating pipeline") {
    using namespace dai;

    // Create pipeline once
    Pipeline pipeline;
    auto vpp = pipeline.create<node::Vpp>();
    vpp->sync->setTimestampSource(node::Sync::TimestampSource::HOST);
    auto leftQueue = vpp->left.createInputQueue();
    auto rightQueue = vpp->right.createInputQueue();
    auto disparityQueue = vpp->disparity.createInputQueue();
    auto confidenceQueue = vpp->confidence.createInputQueue();
    auto configQueue = vpp->inputConfig.createInputQueue();
    auto outLeftQueue = vpp->leftOut.createOutputQueue();
    auto outRightQueue = vpp->rightOut.createOutputQueue();
    pipeline.start();

    // Define parameter combinations
    struct VppParams {
        int maxPatchSize;
        float blending;
        bool uniformPatch;
        float textureThreshold;
        bool useInjection;
        VppConfig::PatchColoringType patchColoring;
    };

    std::vector<VppParams> paramSets = {
        {10, 0.1f, true, 1.0f, false, VppConfig::PatchColoringType::RANDOM},
        {20, 0.5f, false, 4.0f, false, VppConfig::PatchColoringType::MAXDIST},
        {30, 1.0f, true, 8.0f, true, VppConfig::PatchColoringType::MAXDIST},
        {100, 1.0f, true, 8.0f, false, VppConfig::PatchColoringType::MAXDIST},
    };

    for(auto& params : paramSets) {
        // Configure VPP
        auto vppConfig = std::make_shared<VppConfig>();
        vppConfig->maxPatchSize = params.maxPatchSize;
        vppConfig->blending = params.blending;
        vppConfig->uniformPatch = params.uniformPatch;
        vppConfig->patchColoringType = params.patchColoring;
        vppConfig->injectionParameters.textureThreshold = params.textureThreshold;
        vppConfig->injectionParameters.useInjection = params.useInjection;
        vppConfig->injectionParameters.confidenceThreshold = 1.5;

        // Fake input frames
        cv::Mat left(800, 1280, CV_8UC1, cv::Scalar(0));
        cv::Mat right(800, 1280, CV_8UC1, cv::Scalar(0));
        cv::Mat disparity(16, 16, CV_16UC1, cv::Scalar(32));
        cv::Mat confidence(16, 16, CV_16UC1, cv::Scalar(32));

        // Send config and frames
        configQueue->send(vppConfig);
        auto leftFrame = openCvToFrame(left, ImgFrame::Type::GRAY8);
        auto rightFrame = openCvToFrame(right, ImgFrame::Type::GRAY8);
        auto disparityFrame = openCvToFrame(disparity, ImgFrame::Type::RAW16);
        auto confidenceFrame = openCvToFrame(confidence, ImgFrame::Type::RAW16);

        const auto timestamp = std::chrono::steady_clock::now();
        leftFrame->setTimestamp(timestamp);
        rightFrame->setTimestamp(timestamp);
        disparityFrame->setTimestamp(timestamp);
        confidenceFrame->setTimestamp(timestamp);
        leftQueue->send(leftFrame);
        rightQueue->send(rightFrame);
        disparityQueue->send(disparityFrame);
        confidenceQueue->send(confidenceFrame);

        // Check outputs
        auto leftOut = outLeftQueue->get<ImgFrame>();
        auto rightOut = outRightQueue->get<ImgFrame>();
        REQUIRE(leftOut != nullptr);
        REQUIRE(rightOut != nullptr);
        auto leftOutCV = leftOut->getCvFrame();
        auto rightOutCV = rightOut->getCvFrame();

        REQUIRE(leftOutCV.rows == left.rows);
        REQUIRE(leftOutCV.cols == left.cols);
        REQUIRE(rightOutCV.rows == right.rows);
        REQUIRE(rightOutCV.cols == right.cols);

        // Assert that output types match the input frames
        REQUIRE(leftOutCV.type() == left.type());
        REQUIRE(rightOutCV.type() == right.type());
        REQUIRE(cv::countNonZero(leftOutCV) > 0);
        REQUIRE(cv::countNonZero(rightOutCV) > 0);
    }

    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("DepthAI VPP accepts direct synchronized groups", "[vpp-host]") {
    auto source = node::Sync::create();
    auto vpp = node::Vpp::create();
    source->out.link(vpp->syncedInputs);
    for(int build = 0; build < 2; ++build) {
        REQUIRE_NOTHROW(vpp->buildStage1());
        REQUIRE_NOTHROW(vpp->postBuildStage());
    }

    // The internal Sync connection alone must not count as a direct producer.
    source->out.unlink(vpp->syncedInputs);
    vpp->buildStage1();
    REQUIRE_THROWS_AS(vpp->postBuildStage(), std::invalid_argument);
}

TEST_CASE("DepthAI VPP preserves unlinked optional inputs", "[vpp-host]") {
    const bool useDepth = GENERATE(true, false);
    auto source = node::ImageManip::create();
    auto vpp = node::Vpp::create();
    source->out.link(vpp->left);
    source->out.link(vpp->right);
    source->out.link(useDepth ? vpp->depth : vpp->disparity);
    auto* depth = &vpp->depth;
    auto* disparity = &vpp->disparity;
    auto* confidence = &vpp->confidence;

    // Starting again must preserve the public inputs as well as the active Sync inputs.
    for(int build = 0; build < 2; ++build) {
        REQUIRE_NOTHROW(vpp->postBuildStage());
        REQUIRE(vpp->sync->inputs.has("depth") == useDepth);
        REQUIRE(vpp->sync->inputs.has("disparity") == !useDepth);
        REQUIRE_FALSE(vpp->sync->inputs.has("confidence"));
        REQUIRE(&vpp->depth == depth);
        REQUIRE(&vpp->disparity == disparity);
        REQUIRE(&vpp->confidence == confidence);
        REQUIRE(vpp->depth.isConnected() == useDepth);
        REQUIRE(vpp->disparity.isConnected() == !useDepth);
        REQUIRE_FALSE(vpp->confidence.isConnected());
        REQUIRE(vpp->depth.getName() == "depth");
        REQUIRE(vpp->disparity.getName() == "disparity");
        REQUIRE(vpp->confidence.getName() == "confidence");
    }

    // A previously inactive public input can be connected before the next build stage.
    source->out.link(vpp->confidence);
    REQUIRE_NOTHROW(vpp->postBuildStage());
    REQUIRE(vpp->sync->inputs.has("confidence"));
    REQUIRE(&vpp->confidence == confidence);
    REQUIRE(vpp->confidence.isConnected());

    source->out.link(useDepth ? vpp->disparity : vpp->depth);
    REQUIRE_THROWS_AS(vpp->postBuildStage(), std::invalid_argument);
}

TEST_CASE("DepthAI VPP accepts depth or disparity without confidence", "[depth-fw]") {
    const bool useDepth = GENERATE(true, false);
    Pipeline pipeline;
    auto vpp = pipeline.create<node::Vpp>();
    vpp->initialConfig->injectionParameters.useInjection = false;
    vpp->initialConfig->patchColoringType = VppConfig::PatchColoringType::RANDOM;
    vpp->initialConfig->blending = 1.0f;
    vpp->sync->setTimestampSource(node::Sync::TimestampSource::HOST);
    auto leftQueue = vpp->left.createInputQueue();
    auto rightQueue = vpp->right.createInputQueue();
    auto priorQueue = (useDepth ? vpp->depth : vpp->disparity).createInputQueue();
    auto outLeftQueue = vpp->leftOut.createOutputQueue();
    auto outRightQueue = vpp->rightOut.createOutputQueue();

    cv::Mat image(800, 1280, CV_8UC1, cv::Scalar(0));
    // 800 px focal length * 75 mm baseline / 1000 mm = 60 px (960 in Q4).
    cv::Mat prior(image.size(), CV_16UC1, cv::Scalar(useDepth ? 1000 : 960));
    auto leftFrame = std::make_shared<ImgFrame>();
    leftFrame->setCvFrame(image, ImgFrame::Type::GRAY8);
    auto rightFrame = std::make_shared<ImgFrame>();
    rightFrame->setCvFrame(image, ImgFrame::Type::GRAY8);
    auto priorFrame = std::make_shared<ImgFrame>();
    priorFrame->setCvFrame(prior, ImgFrame::Type::RAW16);

    // Depth conversion needs rectified intrinsics and a nonzero stereo baseline.
    ImgTransformation leftTransform(image.cols, image.rows);
    leftTransform.setIntrinsicMatrix({{{800.0f, 0.0f, 640.0f}, {0.0f, 800.0f, 400.0f}, {0.0f, 0.0f, 1.0f}}});
    Extrinsics leftExtrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, CameraBoardSocket::CAM_B, LengthUnit::MILLIMETER);
    leftTransform.setExtrinsics(leftExtrinsics);
    auto rightTransform = leftTransform;
    auto rightExtrinsics = leftExtrinsics;
    rightExtrinsics.translation.x = 75.0f;
    rightTransform.setExtrinsics(rightExtrinsics);
    leftFrame->setTransformation(leftTransform);
    rightFrame->setTransformation(rightTransform);
    priorFrame->setTransformation(leftTransform);
    const auto timestamp = std::chrono::steady_clock::now();
    leftFrame->setTimestamp(timestamp);
    rightFrame->setTimestamp(timestamp);
    priorFrame->setTimestamp(timestamp);

    pipeline.start();
    leftQueue->send(leftFrame);
    rightQueue->send(rightFrame);
    priorQueue->send(priorFrame);

    bool timedOut = false;
    auto leftOut = outLeftQueue->get<ImgFrame>(std::chrono::seconds(10), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(leftOut != nullptr);
    auto rightOut = outRightQueue->get<ImgFrame>(std::chrono::seconds(10), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(rightOut != nullptr);
    REQUIRE(leftOut->getCvFrame().size() == image.size());
    REQUIRE(rightOut->getCvFrame().size() == image.size());
    // With a nonzero prior and injection disabled, VPP must project a pattern.
    REQUIRE(cv::countNonZero(leftOut->getCvFrame()) > 0);
    REQUIRE(cv::countNonZero(rightOut->getCvFrame()) > 0);

    pipeline.stop();
    pipeline.wait();
}

static std::array<cv::Mat, 2> projectOnce(const VppConfig& config, const cv::Mat& image, const cv::Mat& disparity, const cv::Mat& confidence = {}) {
    Pipeline pipeline;
    auto vpp = pipeline.create<node::Vpp>();
    *vpp->initialConfig = config;
    vpp->sync->setTimestampSource(node::Sync::TimestampSource::HOST);
    const auto timestamp = std::chrono::steady_clock::now();
    std::vector<std::pair<std::shared_ptr<InputQueue>, std::shared_ptr<ImgFrame>>> inputs;
    const auto addInput = [&](Node::Input& input, const cv::Mat& mat, ImgFrame::Type type) {
        auto frame = std::make_shared<ImgFrame>();
        frame->setCvFrame(mat, type);
        frame->setTimestamp(timestamp);
        inputs.emplace_back(input.createInputQueue(), frame);
    };
    addInput(vpp->left, image, ImgFrame::Type::GRAY8);
    addInput(vpp->right, image, ImgFrame::Type::GRAY8);
    addInput(vpp->disparity, disparity, ImgFrame::Type::RAW16);
    if(!confidence.empty()) addInput(vpp->confidence, confidence, ImgFrame::Type::RAW16);
    auto leftQueue = vpp->leftOut.createOutputQueue();
    auto rightQueue = vpp->rightOut.createOutputQueue();

    pipeline.start();
    for(const auto& [queue, frame] : inputs) queue->send(frame);
    std::array<cv::Mat, 2> outputs;
    for(size_t i = 0; i < outputs.size(); ++i) {
        bool timedOut = false;
        const auto frame = (i == 0 ? leftQueue : rightQueue)->get<ImgFrame>(std::chrono::seconds(10), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(frame != nullptr);
        outputs[i] = frame->getCvFrame().clone();
    }
    pipeline.stop();
    pipeline.wait();
    return outputs;
}

TEST_CASE("DepthAI VPP injects only into low texture when a small disparity has no confidence", "[depth-fw]") {
    VppConfig config;
    config.injectionParameters.useInjection = true;
    config.patchColoringType = VppConfig::PatchColoringType::RANDOM;
    config.blending = 1.0f;

    // Left half flat, right half two-pixel stripes: every striped pixel has a strong horizontal gradient.
    cv::Mat image(800, 1280, CV_8UC1, cv::Scalar(0));
    for(int x = image.cols / 2; x < image.cols; ++x) image.col(x).setTo((x / 2) % 2 * 255);
    const auto [left, right] = projectOnce(config, image, cv::Mat(200, 320, CV_16UC1, cv::Scalar(80)));

    // The morphology may move the mask border by a few disparity pixels.
    const int border = 64;
    const cv::Mat changed = left != image;
    REQUIRE(cv::countNonZero(changed.colRange(0, image.cols / 2 - border)) > 0);
    REQUIRE(cv::countNonZero(changed.colRange(image.cols / 2 + border, image.cols)) == 0);
    REQUIRE(cv::countNonZero(right != image) > 0);
}

TEST_CASE("DepthAI VPP projects the same pattern as OpenCV on the camera", "[depth-fw]") {
    // The mask settings of NeuralAssistedStereo. MAXDIST gives the same colors in every run.
    VppConfig config;
    config.patchColoringType = VppConfig::PatchColoringType::MAXDIST;
    config.uniformPatch = true;
    config.maxPatchSize = 4;
    config.blending = 0.3f;
    config.injectionParameters.useInjection = true;
    config.injectionParameters.kernelSize = 9;
    config.injectionParameters.textureThreshold = 13493.682f;

    // Checkerboard of dark and bright blocks with noise that grows from left to right.
    cv::Mat image(800, 1280, CV_8UC1);
    cv::Mat disparity(300, 480, CV_16UC1);
    cv::Mat confidence(300, 480, CV_16UC1);
    for(int y = 0; y < image.rows; ++y) {
        for(int x = 0; x < image.cols; ++x) {
            const int noise = (x * 31 + y * 17 + x * y) % 64 - 32;
            image.at<uint8_t>(y, x) = static_cast<uint8_t>(128 + ((x / 160 + y / 160) % 2 ? 50 : -50) + noise * x / image.cols);
        }
    }
    for(int y = 0; y < disparity.rows; ++y) {
        for(int x = 0; x < disparity.cols; ++x) {
            disparity.at<uint16_t>(y, x) = static_cast<uint16_t>((x + 2 * y) % 400);
            confidence.at<uint16_t>(y, x) = static_cast<uint16_t>(y / 20 % 4 * 8);
        }
    }

    // The checksums come from the firmware that still used OpenCV for every patch.
    const std::array<uint32_t, 2> checksums{0x6ff75851u, 0xd7d51f2cu};
    const auto outputs = projectOnce(config, image, disparity, confidence);
    for(size_t i = 0; i < outputs.size(); ++i) {
        const int changed = cv::countNonZero(outputs[i] != image);
        CHECK(changed > 0);
        uint32_t checksum = 2166136261u;  // FNV-1a
        std::for_each(outputs[i].datastart, outputs[i].dataend, [&](uint8_t value) { checksum = (checksum ^ value) * 16777619u; });
        CAPTURE(i, changed);
        CHECK(checksum == checksums[i]);
    }
}

namespace {

std::shared_ptr<ImgFrame> makeFeatureTrackerGridFrame(unsigned width, unsigned height, unsigned shiftX, int64_t seq) {
    cv::Mat gray(static_cast<int>(height), static_cast<int>(width), CV_8UC1, cv::Scalar(32));
    constexpr int cell = 32;
    for(int y = 0; y < gray.rows; ++y) {
        auto* row = gray.ptr<uint8_t>(y);
        for(int x = 0; x < gray.cols; ++x) {
            const int gx = (x + static_cast<int>(shiftX)) / cell;
            const int gy = y / cell;
            const bool dark = ((gx + gy) % 2) == 0;
            row[x] = dark ? 30 : 225;
        }
    }
    auto frame = std::make_shared<ImgFrame>();
    frame->setCvFrame(gray, ImgFrame::Type::GRAY8);
    frame->setSequenceNum(seq);
    frame->setTimestamp(std::chrono::steady_clock::now());
    return frame;
}

std::shared_ptr<ImgFrame> makeFeatureTrackerTwinPatchFrame(unsigned width, unsigned height, int xLeft, int xRight, int yCenter, int64_t seq) {
    cv::Mat gray(static_cast<int>(height), static_cast<int>(width), CV_8UC1, cv::Scalar(128));
    // Place two identical isolated asymmetric corner patterns at the same y, one at x < height and one at x > height.
    auto stampPatch = [&](int cx, int cy) {
        cv::rectangle(gray, cv::Rect(cx - 12, cy - 12, 12, 12), cv::Scalar(20), cv::FILLED);
        cv::rectangle(gray, cv::Rect(cx, cy, 12, 12), cv::Scalar(240), cv::FILLED);
        cv::rectangle(gray, cv::Rect(cx - 12, cy, 12, 12), cv::Scalar(200), cv::FILLED);
        cv::rectangle(gray, cv::Rect(cx, cy - 12, 12, 12), cv::Scalar(40), cv::FILLED);
        cv::rectangle(gray, cv::Rect(cx + 4, cy - 10, 6, 6), cv::Scalar(235), cv::FILLED);
    };
    stampPatch(xLeft, yCenter);
    stampPatch(xRight, yCenter);

    auto frame = std::make_shared<ImgFrame>();
    frame->setCvFrame(gray, ImgFrame::Type::GRAY8);
    frame->setSequenceNum(seq);
    frame->setTimestamp(std::chrono::steady_clock::now());
    return frame;
}

}  // namespace

TEST_CASE("RVC4 FeatureTracker non-square ORB descriptor mode computes descriptors without swapping width and height", "[feature_tracker][rvc4]") {
    Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != Platform::RVC4) {
        SKIP("RVC4-only FeatureTracker test");
    }

    constexpr unsigned width = 640;
    constexpr unsigned height = 384;
    constexpr int xLeft = 160;
    constexpr int xRight = 480;
    constexpr int yCenter = 192;
    constexpr int32_t maxFeatures = 128;

    auto featureTracker = pipeline.create<node::FeatureTracker>();
    featureTracker->initialConfig->setMotionEstimator(false);
    FeatureTrackerConfig::CornerDetector cornerDetector{};
    cornerDetector.type = FeatureTrackerConfig::CornerDetector::Type::HARRIS;
    cornerDetector.numMaxFeatures = maxFeatures;
    cornerDetector.numTargetFeatures = maxFeatures;
    cornerDetector.thresholds.initialValue = 1000.f;
    featureTracker->initialConfig->setCornerDetector(cornerDetector);

    auto imageQueue = featureTracker->inputImage.createInputQueue();
    auto featuresQueue = featureTracker->outputFeatures.createOutputQueue();

    pipeline.start();

    imageQueue->send(makeFeatureTrackerTwinPatchFrame(width, height, xLeft, xRight, yCenter, 1));
    bool timedOut = false;
    auto tracked = featuresQueue->get<TrackedFeatures>(std::chrono::seconds(10), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(tracked != nullptr);
    REQUIRE_FALSE(tracked->trackedFeatures.empty());
    CHECK(tracked->trackedFeatures.size() <= static_cast<size_t>(maxFeatures));

    std::vector<const TrackedFeature*> leftFeatures;
    std::vector<const TrackedFeature*> rightFeatures;
    for(const auto& feature : tracked->trackedFeatures) {
        CHECK(feature.position.x >= 0.f);
        CHECK(feature.position.x < static_cast<float>(width));
        CHECK(feature.position.y >= 0.f);
        CHECK(feature.position.y < static_cast<float>(height));
        if(std::abs(feature.position.x - static_cast<float>(xLeft)) <= 20.f && std::abs(feature.position.y - static_cast<float>(yCenter)) <= 20.f) {
            leftFeatures.push_back(&feature);
        }
        if(feature.position.x > static_cast<float>(height) && std::abs(feature.position.x - static_cast<float>(xRight)) <= 20.f
           && std::abs(feature.position.y - static_cast<float>(yCenter)) <= 20.f) {
            rightFeatures.push_back(&feature);
        }
    }

    REQUIRE_FALSE(leftFeatures.empty());
    REQUIRE_FALSE(rightFeatures.empty());

    // Find a corresponding corner pair at the same relative (dx, dy) within the two identical patches.
    // On unpatched firmware, xRight > height was clamped to height - 1 so the right descriptor sampled uniform background instead of the patch.
    bool matchedTranslatedPair = false;
    const float expectedDx = static_cast<float>(xRight - xLeft);
    for(const auto* lf : leftFeatures) {
        CHECK(std::any_of(lf->descriptor.begin(), lf->descriptor.end(), [](uint8_t byte) { return byte != 0; }));
        for(const auto* rf : rightFeatures) {
            if(std::abs((rf->position.x - lf->position.x) - expectedDx) <= 1.f && std::abs(rf->position.y - lf->position.y) <= 1.f) {
                CHECK(rf->descriptor == lf->descriptor);
                matchedTranslatedPair = true;
                break;
            }
        }
    }
    REQUIRE(matchedTranslatedPair);

    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("RVC4 FeatureTracker accepts runtime config updates while motionEstimator is enabled", "[feature_tracker][rvc4]") {
    Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != Platform::RVC4) {
        SKIP("RVC4-only FeatureTracker test");
    }

    constexpr unsigned width = 640;
    constexpr unsigned height = 384;
    constexpr int32_t initialMaxFeatures = 128;
    constexpr int32_t updatedMaxFeatures = 64;

    auto featureTracker = pipeline.create<node::FeatureTracker>();
    featureTracker->initialConfig->setMotionEstimator(true);
    FeatureTrackerConfig::CornerDetector cornerDetector{};
    cornerDetector.type = FeatureTrackerConfig::CornerDetector::Type::HARRIS;
    cornerDetector.numMaxFeatures = initialMaxFeatures;
    cornerDetector.numTargetFeatures = initialMaxFeatures;
    cornerDetector.thresholds.initialValue = 1000.f;
    featureTracker->initialConfig->setCornerDetector(cornerDetector);

    auto imageQueue = featureTracker->inputImage.createInputQueue();
    auto configQueue = featureTracker->inputConfig.createInputQueue();
    auto featuresQueue = featureTracker->outputFeatures.createOutputQueue();

    pipeline.start();

    auto sendAndVerify = [&](int seq, unsigned shiftX, size_t maxExpected, bool requireDescriptors = false) {
        imageQueue->send(makeFeatureTrackerGridFrame(width, height, shiftX, seq));
        bool timedOut = false;
        auto tracked = featuresQueue->get<TrackedFeatures>(std::chrono::seconds(10), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(tracked != nullptr);
        REQUIRE_FALSE(tracked->trackedFeatures.empty());
        CHECK(tracked->trackedFeatures.size() <= maxExpected);
        bool sawNonZeroDescriptor = false;
        for(const auto& feature : tracked->trackedFeatures) {
            CHECK(feature.position.x >= 0.f);
            CHECK(feature.position.x < static_cast<float>(width));
            CHECK(feature.position.y >= 0.f);
            CHECK(feature.position.y < static_cast<float>(height));
            if(std::any_of(feature.descriptor.begin(), feature.descriptor.end(), [](uint8_t byte) { return byte != 0; })) {
                sawNonZeroDescriptor = true;
            }
        }
        if(requireDescriptors) {
            CHECK(sawNonZeroDescriptor);
        }
        return tracked;
    };

    bool sawAgedTrack = false;
    for(int i = 0; i < 3; ++i) {
        const auto tracked = sendAndVerify(i + 1, static_cast<unsigned>(i * 2), static_cast<size_t>(initialMaxFeatures));
        if(i > 0) {
            for(const auto& feature : tracked->trackedFeatures) {
                if(feature.age > 1) {
                    sawAgedTrack = true;
                    break;
                }
            }
        }
    }
    CHECK(sawAgedTrack);

    // Runtime config update with motionEstimator still enabled must not touch uninitialized descriptorCalculator.
    auto updatedConfig = std::make_shared<FeatureTrackerConfig>();
    updatedConfig->setMotionEstimator(true);
    cornerDetector.numMaxFeatures = updatedMaxFeatures;
    cornerDetector.numTargetFeatures = updatedMaxFeatures;
    cornerDetector.thresholds.initialValue = 2000.f;
    updatedConfig->setCornerDetector(cornerDetector);
    configQueue->send(updatedConfig);

    for(int i = 3; i < 6; ++i) {
        sendAndVerify(i + 1, static_cast<unsigned>(i * 2), static_cast<size_t>(initialMaxFeatures));
    }
    sendAndVerify(7, 14, static_cast<size_t>(updatedMaxFeatures));

    // Switching motionEstimator off at runtime must initialize and run ORB descriptors cleanly.
    auto descriptorConfig = std::make_shared<FeatureTrackerConfig>();
    descriptorConfig->setMotionEstimator(false);
    descriptorConfig->setCornerDetector(cornerDetector);
    configQueue->send(descriptorConfig);

    sendAndVerify(8, 14, static_cast<size_t>(updatedMaxFeatures));
    sendAndVerify(9, 16, static_cast<size_t>(updatedMaxFeatures), true);

    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("RVC4 FeatureTracker keeps a resized GRAY8 camera output running", "[feature_tracker][rvc4]") {
    Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != Platform::RVC4) {
        SKIP("RVC4-only FeatureTracker test");
    }
    auto camera = pipeline.create<node::Camera>()->build();
    auto featureTracker = pipeline.create<node::FeatureTracker>();
    camera->requestOutput({640, 480}, ImgFrame::Type::GRAY8)->link(featureTracker->inputImage);
    auto passthrough = featureTracker->passthroughInputImage.createOutputQueue();
    pipeline.start();
    constexpr int moreFramesThanTheCameraPool = 30;
    for(int i = 0; i < moreFramesThanTheCameraPool; ++i) {
        bool timedOut = false;
        REQUIRE(passthrough->get<ImgFrame>(std::chrono::seconds(5), timedOut) != nullptr);
        REQUIRE_FALSE(timedOut);
    }
}
