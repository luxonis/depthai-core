#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <optional>

#include "depthai/depthai.hpp"

TEST_CASE("Intermediate ToF depth selection survives device serialization", "[ToFConfig]") {
    dai::Pipeline pipeline;
    auto script = pipeline.create<dai::node::Script>();
    script->setScript("while True:\n    node.io['out'].send(node.io['in'].get())\n");
    auto input = script->inputs["in"].createInputQueue();
    auto output = script->outputs["out"].createOutputQueue();
    pipeline.start();

    for(bool enable : {false, true}) {
        auto config = std::make_shared<dai::ToFConfig>();
        config->enableIntermediateDepth = enable;
        input->send(config);

        bool timedOut = false;
        const auto received = output->get<dai::ToFConfig>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(received != nullptr);
        REQUIRE(dai::utility::serialize(*received) == dai::utility::serialize(*config));
    }
}

TEST_CASE("ToF confidence threshold survives device serialization", "[ToFConfig]") {
    dai::Pipeline pipeline;
    auto script = pipeline.create<dai::node::Script>();
    script->setScript("while True:\n    node.io['out'].send(node.io['in'].get())\n");
    auto input = script->inputs["in"].createInputQueue();
    auto output = script->outputs["out"].createOutputQueue();
    pipeline.start();

    REQUIRE_FALSE(dai::ToFConfig().confidenceThreshold.has_value());

    for(uint8_t threshold : {uint8_t{0}, uint8_t{1}, uint8_t{100}, uint8_t{255}}) {
        auto config = std::make_shared<dai::ToFConfig>();
        config->setConfidenceThreshold(threshold);
        input->send(config);

        bool timedOut = false;
        const auto received = output->get<dai::ToFConfig>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(received != nullptr);
        REQUIRE(received->confidenceThreshold == threshold);
        REQUIRE(dai::utility::serialize(*received) == dai::utility::serialize(*config));
    }
}

TEST_CASE("ToF depth is invalid where the confidence is below the threshold", "[ToFConfig]") {
    auto device = std::make_shared<dai::Device>();
    bool hasToF = false;
    for(const auto& features : device->getConnectedCameraFeatures()) {
        for(const auto type : features.supportedTypes) hasToF = hasToF || type == dai::CameraSensorType::TOF;
    }
    if(!hasToF) SKIP("Requires a device with a ToF sensor.");
    const bool isRVC2 = device->getPlatform() == dai::Platform::RVC2;
    const uint8_t defaultThreshold = isRVC2 ? dai::ToFConfig::DEFAULT_CONFIDENCE_THRESHOLD_RVC2 : dai::ToFConfig::DEFAULT_CONFIDENCE_THRESHOLD_RVC4;

    dai::Pipeline pipeline(device);
    auto tof = pipeline.create<dai::node::ToF>()->build();
    // On RVC2 depth is the output of the image filters, which can fill invalid pixels again; rawDepth is the depth that the threshold filters
    auto depthQueue = (isRVC2 ? tof->rawDepth : tof->depth).createOutputQueue(8, true);
    auto confidenceQueue = tof->confidence.createOutputQueue(8, true);
    auto configQueue = tof->inputConfig.createInputQueue();
    pipeline.start();

    struct Counts {
        size_t valid = 0;
        size_t validBelow200 = 0;
        size_t validBelowDefault = 0;
    };
    // Counts the pixels with a valid depth, in a depth and a confidence frame of the same sequence number
    const auto count = [&]() {
        auto depth = depthQueue->get<dai::ImgFrame>();
        auto confidence = confidenceQueue->get<dai::ImgFrame>();
        while(confidence->getSequenceNum() != depth->getSequenceNum()) {
            if(confidence->getSequenceNum() < depth->getSequenceNum()) {
                confidence = confidenceQueue->get<dai::ImgFrame>();
            } else {
                depth = depthQueue->get<dai::ImgFrame>();
            }
        }
        const auto* depthMm = reinterpret_cast<const uint16_t*>(depth->getData().data());
        // The confidence output is 8-bit on RVC4; on RVC2 it is the 16-bit amplitude
        const bool confidence16 = confidence->getType() == dai::ImgFrame::Type::RAW16;
        const auto* confidenceU8 = confidence->getData().data();
        const auto* confidenceU16 = reinterpret_cast<const uint16_t*>(confidenceU8);
        const size_t pixels = static_cast<size_t>(depth->getWidth()) * depth->getHeight();
        Counts counts;
        for(size_t i = 0; i < pixels; ++i) {
            if(depthMm[i] == 0) continue;
            const uint16_t pixelConfidence = confidence16 ? confidenceU16[i] : confidenceU8[i];
            ++counts.valid;
            counts.validBelow200 += pixelConfidence < 200;
            counts.validBelowDefault += pixelConfidence < defaultThreshold;
        }
        return counts;
    };
    // Sends the config, drops the frames from before it and counts in a frame after it
    const auto countWith = [&](std::optional<uint8_t> threshold) {
        auto config = std::make_shared<dai::ToFConfig>();
        if(threshold) config->setConfidenceThreshold(*threshold);
        // RVC2 undistorts depth and confidence after the filter; the interpolation would mix neighbouring pixels
        if(isRVC2) config->enableDistortionCorrection = false;
        configQueue->send(config);
        for(int frame = 0; frame < 30; ++frame) count();
        return count();
    };

    // A scene qualifies with this many pixels, so that sensor noise between frames cannot empty the set
    constexpr size_t minPixels = 100;

    const Counts unfiltered = countWith(0);
    const Counts filtered = countWith(200);
    if(unfiltered.valid < minPixels && filtered.valid < minPixels) SKIP("The scene has too little valid depth.");
    REQUIRE(unfiltered.valid >= minPixels);
    if(unfiltered.validBelow200 < minPixels) SKIP("The scene has too few valid depth pixels with a confidence below 200: the filter cannot be verified.");
    REQUIRE(filtered.validBelow200 == 0);

    // Not set: the default of the platform
    const Counts byDefault = countWith(std::nullopt);
    if(defaultThreshold == 0) {
        REQUIRE(byDefault.validBelow200 > 0);
    } else if(unfiltered.validBelowDefault < minPixels) {
        SKIP("The scene has too few valid depth pixels with a confidence below the default threshold: the default cannot be verified.");
    } else {
        REQUIRE(byDefault.validBelowDefault == 0);
    }
}

TEST_CASE("ToF confidence threshold raised from 0 at runtime filters depth without a confidence output", "[ToFConfig]") {
    auto device = std::make_shared<dai::Device>();
    if(device->getPlatform() != dai::Platform::RVC4) SKIP("RVC4 creates its ToF processing without the confidence plane in this case; RVC2 has no such state.");
    bool hasToF = false;
    for(const auto& features : device->getConnectedCameraFeatures()) {
        for(const auto type : features.supportedTypes) hasToF = hasToF || type == dai::CameraSensorType::TOF;
    }
    if(!hasToF) SKIP("Requires a device with a ToF sensor.");

    dai::Pipeline pipeline(device);
    auto tof = pipeline.create<dai::node::ToF>()->build();
    tof->tofBaseNode.initialConfig->setConfidenceThreshold(0);
    auto depthQueue = tof->depth.createOutputQueue(8, true);
    auto configQueue = tof->inputConfig.createInputQueue();
    pipeline.start();

    // Drops the frames from before a config change, then sums the valid depth pixels of a window of frames
    const auto validDepth = [&]() {
        constexpr int framesToDrop = 30;
        constexpr int framesToSum = 15;
        for(int frame = 0; frame < framesToDrop; ++frame) depthQueue->get<dai::ImgFrame>();
        size_t count = 0;
        for(int frame = 0; frame < framesToSum; ++frame) {
            const auto depth = depthQueue->get<dai::ImgFrame>();
            const auto* depthMm = reinterpret_cast<const uint16_t*>(depth->getData().data());
            const size_t pixels = static_cast<size_t>(depth->getWidth()) * depth->getHeight();
            for(size_t i = 0; i < pixels; ++i) count += depthMm[i] != 0;
        }
        return count;
    };

    const size_t unfiltered = validDepth();
    if(unfiltered == 0) SKIP("The scene has no valid depth.");
    auto config = std::make_shared<dai::ToFConfig>(*tof->tofBaseNode.initialConfig);
    config->setConfidenceThreshold(255);
    configQueue->send(config);
    const size_t filtered = validDepth();
    CAPTURE(unfiltered, filtered);
    // The highest threshold removes most of the depth; frame-to-frame noise changes the count by far less than a half
    REQUIRE(filtered < unfiltered / 2);
}
