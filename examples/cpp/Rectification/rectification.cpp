#include <argparse/argparse.hpp>
#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <map>
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>

#include "depthai/depthai.hpp"

std::atomic<bool> quitEvent(false);

void signalHandler(int) {
    quitEvent = true;
}

// Rectify a live stereo pair on the device or host. Press q to quit.
int main(int argc, char** argv) {
    signal(SIGTERM, signalHandler);
    signal(SIGINT, signalHandler);
    argparse::ArgumentParser program("rectification");
    program.add_argument("--device").default_value(std::string("")).help("Device IP address or ID; auto-discover by default");
    program.add_argument("--backend").default_value(std::string("auto")).choices("auto", "cpu", "gpu", "hw", "host");
    program.add_argument("--alpha").scan<'g', float>().help(
        "0 crops toward valid pixels; 1 retains source pixels with borders; omitted keeps input intrinsics");
    try {
        program.parse_args(argc, argv);
    } catch(const std::runtime_error& error) {
        std::cerr << error.what() << '\n' << program;
        return 1;
    }

    const auto deviceArg = program.get<std::string>("--device");
    auto device = deviceArg.empty() ? std::make_shared<dai::Device>() : std::make_shared<dai::Device>(dai::DeviceInfo(deviceArg));
    const auto pairs = device->getAvailableStereoPairs();
    if(pairs.empty()) {
        std::cerr << "This example requires a calibrated stereo pair\n";
        return 1;
    }
    const auto pair = pairs.front();
    dai::Pipeline pipeline(device);
    auto left = pipeline.create<dai::node::Camera>()->build(pair.left);
    auto right = pipeline.create<dai::node::Camera>()->build(pair.right);
    auto rectification = pipeline.create<dai::node::Rectification>();
    const auto backend = program.get<std::string>("--backend");
    const std::map<std::string, dai::Backend> backends = {
        {"auto", dai::Backend::AUTO}, {"cpu", dai::Backend::CPU}, {"gpu", dai::Backend::GPU}, {"hw", dai::Backend::HW}, {"host", dai::Backend::CPU}};
    rectification->setRunOnHost(backend == "host");
    rectification->setBackend(backends.at(backend));
    if(program.is_used("--alpha")) rectification->setAlphaScaling(program.get<float>("--alpha"));
    left->requestOutput({640, 400}, dai::ImgFrame::Type::GRAY8, dai::ImgResizeMode::CROP, 30.0f, false)->link(rectification->input1);
    right->requestOutput({640, 400}, dai::ImgFrame::Type::GRAY8, dai::ImgResizeMode::CROP, 30.0f, false)->link(rectification->input2);
    auto leftQueue = rectification->output1.createOutputQueue(1, false);
    auto rightQueue = rectification->output2.createOutputQueue(1, false);

    pipeline.start();
    std::this_thread::sleep_for(std::chrono::seconds(3));
    while(pipeline.isRunning() && !quitEvent) {
        bool timedOut = false;
        const auto leftFrame = leftQueue->get<dai::ImgFrame>(std::chrono::seconds(1), timedOut);
        const auto rightFrame = rightQueue->get<dai::ImgFrame>(std::chrono::seconds(1), timedOut);
        if(!leftFrame || !rightFrame) continue;  // Check quitEvent also when the frames stop
        cv::Mat view;
        cv::hconcat(leftFrame->getCvFrame(), rightFrame->getCvFrame(), view);
        cv::cvtColor(view, view, cv::COLOR_GRAY2BGR);
        for(int row = 40; row < view.rows; row += 40) {
            cv::line(view, {0, row}, {view.cols - 1, row}, cv::Scalar(0, 255, 0), 1);
        }
        cv::imshow("Rectified stereo", view);
        if(cv::waitKey(1) == 'q') break;
    }
    pipeline.stop();
    pipeline.wait();
    cv::destroyAllWindows();
    return 0;
}
