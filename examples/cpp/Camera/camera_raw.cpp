#include <atomic>
#include <csignal>
#include <iostream>
#include <limits>
#include <magic_enum/magic_enum.hpp>
#include <memory>
#include <opencv2/opencv.hpp>
#include <stdexcept>

#include "depthai/depthai.hpp"

std::atomic<bool> quitEvent(false);

void signalHandler(int) {
    quitEvent = true;
}

cv::Mat unpackRaw10(const dai::ImgFrame& frame) {
    const auto rawData = frame.getData();
    const auto width = frame.getWidth();
    const auto height = frame.getHeight();
    const auto stride = frame.getStride();
    if(width == 0 || height == 0 || width > std::numeric_limits<int>::max() || height > std::numeric_limits<int>::max() || (width + 3) / 4 > stride / 5
       || stride > rawData.size() / height) {
        throw std::runtime_error("Invalid packed RAW10 layout");
    }

    cv::Mat result(static_cast<int>(height), static_cast<int>(width), CV_16UC1);
    for(int row = 0; row < result.rows; ++row) {
        // Each group stores four high bytes followed by the four pairs of low bits.
        for(int x = 0; x < result.cols; ++x) {
            const auto group = static_cast<std::size_t>(row) * stride + static_cast<std::size_t>(x / 4) * 5;
            const auto low = (rawData[group + 4] >> (2 * (x % 4))) & 3;
            result.at<uint16_t>(row, x) = static_cast<uint16_t>(((rawData[group + x % 4] << 2) | low) << 6);
        }
    }

    return result;
}

int main() {
    signal(SIGTERM, signalHandler);
    signal(SIGINT, signalHandler);

    // Create device
    std::shared_ptr<dai::Device> device = std::make_shared<dai::Device>();

    // Create pipeline
    dai::Pipeline pipeline(device);

    // Create nodes
    auto cam = pipeline.create<dai::node::Camera>()->build();
    auto rawQueue = cam->raw.createOutputQueue();
    auto videoQueue = cam->requestFullResolutionOutput()->createOutputQueue();

    // Start pipeline
    pipeline.start();

    while(pipeline.isRunning() && !quitEvent) {
        auto videoIn = videoQueue->tryGet<dai::ImgFrame>();
        auto rawFrame = rawQueue->tryGet<dai::ImgFrame>();

        if(rawFrame != nullptr) {
            const auto type = rawFrame->getType();
            try {
                cv::Mat parsedImage;
                if(type == dai::ImgFrame::Type::RAW16) {
                    parsedImage = rawFrame->getFrame();
                } else if(type == dai::ImgFrame::Type::PACK10 || type == dai::ImgFrame::Type::RAW10) {
                    parsedImage = unpackRaw10(*rawFrame);
                } else {
                    std::cerr << "Expected PACK10, RAW10 or RAW16, got " << magic_enum::enum_name(type) << std::endl;
                    return 1;
                }
                cv::imshow("raw", parsedImage);
            } catch(const std::exception& e) {
                std::cerr << "Error processing " << magic_enum::enum_name(type) << " frame: " << e.what() << std::endl;
            }
        }

        if(videoIn != nullptr) {
            cv::imshow("video", videoIn->getCvFrame());
        }

        if(cv::waitKey(1) == 'q') {
            break;
        }
    }

    pipeline.stop();
    pipeline.wait();

    return 0;
}
