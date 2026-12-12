#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <optional>
#include <string>

#include "depthai/depthai.hpp"
#include "yolov6.hpp"

int main(int argc, char** argv) {
    const std::string modelName = argc > 1 ? argv[1] : "yolov6-nano";
    if(modelName == "--help") {
        std::cout << "Usage: img_detections_filter [COCO model zoo slug or RVC2NG NNArchive path, default yolov6-nano]\n";
        return 0;
    }
    dai::Pipeline pipeline;
    const auto platform = pipeline.getDefaultDevice()->getPlatform();
    const bool rvc2ng = platform == dai::Platform::RVC2NG;
    // Let RVC2NG choose a supported sensor mode, including fixed-rate cameras.
    const auto fps = rvc2ng ? std::nullopt : std::optional<float>{10};
    const auto socket = rvc2ng ? dai::CameraBoardSocket::AUTO : dai::CameraBoardSocket::CAM_A;
    auto camera = pipeline.create<dai::node::Camera>()->build(socket, std::nullopt, fps);
    dai::node::DetectionNetwork::Model model;
    if(modelName == "yolov6-nano") {
        model = yolov6Nano(platform);
    } else if(rvc2ng) {
        model = dai::NNArchive(modelName);
    } else {
        model = modelName;
    }
    auto network = pipeline.create<dai::node::DetectionNetwork>()->build(camera, model, fps);
    auto filter = pipeline.create<dai::node::ImgDetectionsFilter>();
    filter->initialConfig->labelsToKeep = std::vector<std::uint32_t>{0};  // COCO person
    filter->initialConfig->setConfidenceRange(.6f);
    filter->initialConfig->maxDetections = 10;
    network->out.link(filter->inputs["cam"]);
    auto display = pipeline.create<dai::node::Sync>();
    display->setRunOnHost(true);
    display->setSyncThreshold(std::chrono::milliseconds(30));
    network->passthrough.link(display->inputs["image"]);
    filter->out.link(display->inputs["detections"]);
    auto queue = display->out.createOutputQueue();
    pipeline.start();
    while(pipeline.isRunning()) {
        auto group = queue->tryGet<dai::MessageGroup>();
        if(group) {
            auto frame = group->get<dai::ImgFrame>("image")->getCvFrame();
            for(const auto& detection : group->get<dai::ImgDetections>("detections")->detections) {
                const auto points = detection.getBoundingBox().denormalize(frame.cols, frame.rows).getPoints();
                for(std::size_t i = 0; i < points.size(); ++i) {
                    const auto& a = points[i];
                    const auto& b = points[(i + 1) % points.size()];
                    cv::line(frame, cv::Point(cvRound(a.x), cvRound(a.y)), cv::Point(cvRound(b.x), cvRound(b.y)), cv::Scalar(0, 255, 0), 2);
                }
            }
            cv::imshow("Filtered people", frame);
        }
        if(cv::waitKey(1) == 'q') break;
    }
    pipeline.stop();
}
