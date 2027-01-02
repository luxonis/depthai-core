#pragma once
#include "../../../helpers/law_test.hpp"

using Type = dai::ImgFrame::Type;
using Config = dai::ImageManipConfig;
using Frame = std::shared_ptr<dai::ImgFrame>;

struct Manip {
    HostPipeline pipeline;
    std::shared_ptr<dai::node::ImageManip> node = pipeline.create<dai::node::ImageManip>();
    std::shared_ptr<dai::MessageQueue> outputs = node->out.createOutputQueue();
    Manip() {
        node->setRunOnHost(true);
        node->inputConfig.setWaitForMessage(true);
        pipeline.start();
    }
    Frame operator()(const Frame& frame, const Config& config) {
        node->inputConfig.send(std::make_shared<Config>(config));
        node->inputImage.send(frame);
        bool timedOut = false;
        const auto out = outputs->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
        REQUIRE(out != nullptr);
        return out;
    }
};
