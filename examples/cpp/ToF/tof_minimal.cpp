#include <opencv2/opencv.hpp>

#include "depthai/depthai.hpp"

constexpr float FPS = 30.0f;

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
    auto device = std::make_shared<dai::Device>();
    dai::Pipeline pipeline(device);

    constexpr float minDepth = 100.0f;
    constexpr float maxDepth = 7000.0f;

    auto profile = dai::ToFConfig::Profile::MID_RANGE;

    auto tof = pipeline.create<dai::node::ToF>()->build(dai::CameraBoardSocket::AUTO, profile, FPS);

    auto depthOutputQueue = tof->depth.createOutputQueue();
    ConfidenceControl confidenceControl{tof->inputConfig.createInputQueue(), profile};

    pipeline.start();

    // Slider with the confidence threshold of the depth; it starts at the default of the platform.
    // On RVC2 the confidence is the amplitude and the default is 0: no filtering.
    const bool isRVC2 = device->getPlatform() == dai::Platform::RVC2;
    cv::namedWindow("depth");
    cv::createTrackbar("Confidence", "depth", nullptr, 255, setConfidenceThreshold, &confidenceControl);
    cv::setTrackbarPos("Confidence", "depth", isRVC2 ? dai::ToFConfig::DEFAULT_CONFIDENCE_THRESHOLD_RVC2 : dai::ToFConfig::DEFAULT_CONFIDENCE_THRESHOLD_RVC4);
    while(pipeline.isRunning()) {
        auto depth = depthOutputQueue->get<dai::ImgFrame>();
        cv::imshow("depth", dai::utility::colorizeDepthFrame(*depth, minDepth, maxDepth, cv::COLORMAP_JET, true).getCvFrame());

        if(cv::waitKey(1) == 'q') {
            break;
        }
    }

    return 0;
}
