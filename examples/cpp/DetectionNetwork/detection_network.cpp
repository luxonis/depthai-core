#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <opencv2/opencv.hpp>

#include "depthai/depthai.hpp"

std::atomic<bool> quitEvent(false);

void signalHandler(int) {
    quitEvent = true;
}

// Helper function to normalize frame coordinates
cv::Rect frameNorm(const cv::Mat& frame, const dai::Point2f& topLeft, const dai::Point2f& bottomRight) {
    float width = frame.cols, height = frame.rows;
    return cv::Rect(cv::Point(topLeft.x * width, topLeft.y * height), cv::Point(bottomRight.x * width, bottomRight.y * height));
}

int main() {
    signal(SIGTERM, signalHandler);
    signal(SIGINT, signalHandler);

    // Create pipeline
    dai::Pipeline pipeline;

    // Create and configure camera node
    auto cameraNode = pipeline.create<dai::node::Camera>();
    cameraNode->build();

    // Create and configure detection network node
    auto detectionNetwork = pipeline.create<dai::node::DetectionNetwork>();

    dai::NNModelDescription modelDescription;
    modelDescription.model = "yolov6-nano";
    detectionNetwork->build(cameraNode, modelDescription);
    auto labelMap = detectionNetwork->getClasses();

    // Create output queues
    auto qRgb = detectionNetwork->passthrough.createOutputQueue();
    auto qDet = detectionNetwork->out.createOutputQueue();
    // Start with the thresholds loaded from the model and update them while running.
    auto configQueue = detectionNetwork->detectionParser->inputConfig.createInputQueue();
    auto config = detectionNetwork->detectionParser->initialConfig;

    cv::Mat frame;
    auto startTime = std::chrono::steady_clock::now();
    int counter = 0;
    cv::Scalar color(255, 0, 0);
    cv::Scalar textColor(255, 255, 255);

    pipeline.start();
    std::cout << "Controls: w/s confidence +/- 0.05, e/d IoU +/- 0.05, q quit." << std::endl;
    auto lastPrintTime = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    while(pipeline.isRunning() && !quitEvent) {
        auto inRgb = qRgb->get<dai::ImgFrame>();
        auto inDet = qDet->get<dai::ImgDetections>();

        if(inRgb != nullptr) {
            frame = inRgb->getCvFrame();

            // Add FPS text
            auto currentTime = std::chrono::steady_clock::now();
            float fps = counter / std::chrono::duration<float>(currentTime - startTime).count();
            cv::putText(frame, "NN fps: " + std::to_string(fps), cv::Point(2, frame.rows - 4), cv::FONT_HERSHEY_TRIPLEX, 0.4, textColor);
        }

        if(inDet != nullptr) {
            counter++;
        }

        if(!frame.empty()) {
            // Display detections
            for(const auto& detection : inDet->detections) {
                auto bbox = frameNorm(frame, dai::Point2f(detection.xmin, detection.ymin), dai::Point2f(detection.xmax, detection.ymax));

                // Draw label
                std::string label = std::to_string(detection.label);
                if(labelMap && detection.label < labelMap->size()) label = (*labelMap)[detection.label];
                cv::putText(frame, label, cv::Point(bbox.x + 10, bbox.y + 20), cv::FONT_HERSHEY_TRIPLEX, 0.5, textColor);

                // Draw confidence
                cv::putText(frame,
                            std::to_string(static_cast<int>(detection.confidence * 100)) + "%",
                            cv::Point(bbox.x + 10, bbox.y + 40),
                            cv::FONT_HERSHEY_TRIPLEX,
                            0.5,
                            textColor);

                // Draw rectangle
                cv::rectangle(frame, bbox, color, 2);
            }

            // Show the frame
            cv::imshow("rgb", frame);

            auto currentTime = std::chrono::steady_clock::now();
            float fps = counter / std::chrono::duration<float>(currentTime - startTime).count();
            if(currentTime - lastPrintTime >= std::chrono::seconds(1)) {
                std::cout << "FPS: " << fps << std::endl;
                lastPrintTime = currentTime;
            }
        }

        const int key = cv::waitKey(1);
        if(key == 'w' || key == 's' || key == 'e' || key == 'd') {
            if(key == 'w' || key == 's') {
                const float delta = key == 'w' ? 0.05f : -0.05f;
                config->setConfidenceThreshold(std::clamp(config->getConfidenceThreshold() + delta, 0.0f, 1.0f));
            } else {
                const float delta = key == 'e' ? 0.05f : -0.05f;
                config->setIouThreshold(std::clamp(config->getIouThreshold() + delta, 0.0f, 1.0f));
            }
            configQueue->send(config);
            std::cout << "Confidence: " << config->getConfidenceThreshold() << ", IoU: " << config->getIouThreshold() << std::endl;
        }
        if(key == 'q') {
            break;
        }
    }

    return 0;
}
