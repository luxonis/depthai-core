#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <opencv2/opencv.hpp>

#include "depthai/depthai.hpp"
#include "yolov6.hpp"

std::atomic<bool> quitEvent(false);

void signalHandler(int) {
    quitEvent = true;
}

int main() {
    signal(SIGTERM, signalHandler);
    signal(SIGINT, signalHandler);

    // Create pipeline
    dai::Pipeline pipeline;

    // Create nodes
    auto cameraNode = pipeline.create<dai::node::Camera>();
    auto neuralNetwork = pipeline.create<dai::node::NeuralNetwork>();

    // Build nodes
    cameraNode->build();
    neuralNetwork->build(cameraNode, yolov6Nano(pipeline.getDefaultDevice()->getPlatform()));

    // Create output queue
    auto qNNData = neuralNetwork->out.createOutputQueue();

    // Start pipeline
    pipeline.start();

    // Main loop
    auto lastPrintTime = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    while(pipeline.isRunning() && !quitEvent) {
        auto inNNData = qNNData->get<dai::NNData>();
        auto tensor = inNNData->getFirstTensor<float>();
        const auto now = std::chrono::steady_clock::now();
        if(now - lastPrintTime < std::chrono::seconds(1)) continue;
        lastPrintTime = now;

        std::cout << "Received NN data: " << tensor.shape()[0] << "x" << tensor.shape()[1] << std::endl;
    }

    pipeline.stop();
    pipeline.wait();

    return 0;
}
