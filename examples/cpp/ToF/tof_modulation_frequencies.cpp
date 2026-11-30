// ToF depth with modulation frequencies of your choice (RVC4).
//
// Give 1 to 3 frequencies in MHz, one for each sensor context: tof_modulation_frequencies 150 20
// Their number selects the sensor mode. When the sensor of the device runs other frequencies, the device restarts
// once at the pipeline start and the host reconnects to it.
#include <iostream>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "depthai/depthai.hpp"

int main(int argc, char** argv) {
    std::vector<float> frequenciesMHz;
    for(int i = 1; i < argc; ++i) frequenciesMHz.push_back(std::stof(argv[i]));
    if(frequenciesMHz.empty()) frequenciesMHz = {150.0f, 20.0f};

    auto device = std::make_shared<dai::Device>();
    dai::Pipeline pipeline(device);

    constexpr float minDepth = 100.0f;
    constexpr float maxDepth = 15000.0f;

    auto tof = pipeline.create<dai::node::ToF>()->build(dai::CameraBoardSocket::AUTO, dai::ToFConfig::Profile::MID_RANGE, std::nullopt, frequenciesMHz);
    std::cout << "Modulation frequencies:";
    for(const auto f : tof->tofBaseNode.getModulationFrequencies()) std::cout << " " << f;
    std::cout << " MHz" << std::endl;

    auto depthQueue = tof->depth.createOutputQueue();

    pipeline.start();
    while(pipeline.isRunning()) {
        auto depth = depthQueue->get<dai::ImgFrame>();
        cv::imshow("depth", dai::utility::colorizeDepthFrame(*depth, minDepth, maxDepth, cv::COLORMAP_JET, true).getCvFrame());
        if(cv::waitKey(1) == 'q') break;
    }
    return 0;
}
