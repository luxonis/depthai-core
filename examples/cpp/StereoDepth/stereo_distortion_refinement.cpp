#include <atomic>
#include <csignal>
#include <opencv2/opencv.hpp>

#include "depthai/depthai.hpp"

std::atomic<bool> quitEvent(false);

void signalHandler(int) {
    quitEvent = true;
}

// Usage: stereo_distortion_refinement [calibration.json with distortion refinements of CAM_B and CAM_C; default: the device calibration]
int main(int argc, char** argv) {
    signal(SIGTERM, signalHandler);
    signal(SIGINT, signalHandler);

    dai::Pipeline pipeline;
    if(argc > 1) pipeline.setCalibrationData(dai::CalibrationHandler(argv[1]));
    // Every node that uses a camera's lens model applies its distortion refinement; a camera without one keeps its OpenCV model
    pipeline.enableDistortionRefinement();

    auto monoLeft = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    auto monoRight = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);
    auto stereo = pipeline.create<dai::node::StereoDepth>();
    monoLeft->requestFullResolutionOutput()->link(stereo->left);
    monoRight->requestFullResolutionOutput()->link(stereo->right);

    auto depthQueue = stereo->depth.createOutputQueue();

    pipeline.start();
    while(pipeline.isRunning() && !quitEvent) {
        if(auto depth = depthQueue->tryGet<dai::ImgFrame>()) {
            cv::imshow("depth", dai::utility::colorizeDepthFrame(*depth).getCvFrame());
        }
        if(cv::waitKey(1) == 'q') break;
    }

    pipeline.stop();
    pipeline.wait();
    return 0;
}
