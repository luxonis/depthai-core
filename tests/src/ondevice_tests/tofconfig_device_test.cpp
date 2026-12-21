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

    // Counts the pixels with a valid depth and a confidence below the threshold, in a depth and a confidence frame of the same sequence number
    const auto validDepthBelow = [&](uint8_t threshold) {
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
        size_t count = 0;
        for(size_t i = 0; i < pixels; ++i) count += depthMm[i] != 0 && (confidence16 ? confidenceU16[i] : confidenceU8[i]) < threshold;
        return count;
    };

    // Not set: the default of the platform (no filtering on RVC2)
    for(const std::optional<uint8_t> threshold : {std::optional<uint8_t>{}, std::optional<uint8_t>{0}, std::optional<uint8_t>{200}}) {
        auto config = std::make_shared<dai::ToFConfig>();
        if(threshold) config->setConfidenceThreshold(*threshold);
        // RVC2 undistorts depth and confidence after the filter; the interpolation would mix neighbouring pixels
        if(isRVC2) config->enableDistortionCorrection = false;
        configQueue->send(config);
        const uint8_t effective = threshold.value_or(defaultThreshold);
        for(int frame = 0; frame < 30; ++frame) validDepthBelow(effective);
        if(effective == 0) {
            // Whether such pixels exist depends on the scene, so their absence does not fail the test
            if(validDepthBelow(200) == 0) WARN("No valid depth pixel with a confidence below 200 in the scene: cannot tell that threshold 0 keeps them.");
        } else {
            REQUIRE(validDepthBelow(effective) == 0);
        }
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

    const auto validDepth = [&]() {
        size_t count = 0;
        for(int frame = 0; frame < 30; ++frame) {
            const auto depth = depthQueue->get<dai::ImgFrame>();
            const auto* depthMm = reinterpret_cast<const uint16_t*>(depth->getData().data());
            const size_t pixels = static_cast<size_t>(depth->getWidth()) * depth->getHeight();
            count = 0;
            for(size_t i = 0; i < pixels; ++i) count += depthMm[i] != 0;
        }
        return count;
    };

    const size_t unfiltered = validDepth();
    if(unfiltered == 0) SKIP("The scene has no valid depth.");
    auto config = std::make_shared<dai::ToFConfig>(*tof->tofBaseNode.initialConfig);
    config->setConfidenceThreshold(255);
    configQueue->send(config);
    REQUIRE(validDepth() < unfiltered);
}
