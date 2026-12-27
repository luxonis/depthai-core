#include <iostream>
#include <map>
#include <opencv2/opencv.hpp>
#include <string>

#include "depthai/depthai.hpp"

constexpr float FPS = 30.0f;
cv::Mat normalizeFrame(const cv::Mat& frame) {
    cv::Mat normalized;
    cv::normalize(frame, normalized, 0, 255, cv::NORM_MINMAX, CV_8U);
    return normalized;
}

// Sends the confidence threshold of the slider to the ToF node
struct ConfidenceControl {
    std::shared_ptr<dai::InputQueue> configInputQueue;
    dai::ToFConfig::Profile profile;
};

void setConfidenceThreshold(int value, void* userdata) {
    const auto* control = static_cast<const ConfidenceControl*>(userdata);
    auto config = std::make_shared<dai::ToFConfig>();
    config->setProfilePreset(control->profile);
    config->setConfidenceThreshold(static_cast<uint8_t>(value));
    control->configInputQueue->send(config);
}

int main() {
    dai::Pipeline pipeline;

    constexpr float minDepth = 100.0f;
    constexpr float maxDepth = 7000.0f;

    auto profile = dai::ToFConfig::Profile::MID_RANGE;

    auto tof = pipeline.create<dai::node::ToF>()->build(dai::CameraBoardSocket::AUTO, profile, FPS);

    bool isRVC2 = pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2;

    std::map<std::string, std::shared_ptr<dai::MessageQueue>> outputQueues = {
        {"depth", tof->depth.createOutputQueue(1, false)},
        {"amplitude", tof->amplitude.createOutputQueue(1, false)},
        {"intensity", tof->intensity.createOutputQueue(1, false)},
    };
    if(isRVC2) {
        outputQueues["rawDepth"] = tof->rawDepth.createOutputQueue(1, false);
    } else {
        outputQueues["confidence"] = tof->confidence.createOutputQueue(1, false);
    }

    std::cout << "Detected " << (isRVC2 ? "RVC2" : "RVC4") << std::endl;

    ConfidenceControl confidenceControl{tof->inputConfig.createInputQueue(), profile};

    pipeline.start();

    // Slider with the confidence threshold of the depth; it starts at the default of the platform.
    // On RVC2 the confidence is the amplitude and the default is 0: no filtering.
    cv::namedWindow("depth");
    cv::createTrackbar("Confidence", "depth", nullptr, 255, setConfidenceThreshold, &confidenceControl);
    cv::setTrackbarPos("Confidence", "depth", isRVC2 ? dai::ToFConfig::DEFAULT_CONFIDENCE_THRESHOLD_RVC2 : dai::ToFConfig::DEFAULT_CONFIDENCE_THRESHOLD_RVC4);
    while(pipeline.isRunning()) {
        for(const auto& [name, queue] : outputQueues) {
            auto frame = queue->tryGet<dai::ImgFrame>();
            if(frame == nullptr) {
                continue;
            }

            cv::Mat displayFrame;

            if(name == "depth" || name == "rawDepth") {
                displayFrame = dai::utility::colorizeDepthFrame(*frame, minDepth, maxDepth, cv::COLORMAP_JET, true).getCvFrame();
            } else {
                displayFrame = normalizeFrame(frame->getCvFrame());
            }

            cv::imshow(name, displayFrame);
        }

        if(cv::waitKey(1) == 'q') {
            break;
        }
    }

    return 0;
}
