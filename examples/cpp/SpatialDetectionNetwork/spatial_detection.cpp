#include <argparse/argparse.hpp>
#include <atomic>
#include <csignal>
#include <iostream>
#include <memory>
#include <opencv2/opencv.hpp>
#include <vector>

#include "depthai/depthai.hpp"
#include "yolov6.hpp"

constexpr float NEURAL_FPS = 8.0f;
constexpr float STEREO_DEFAULT_FPS = 20.0f;

std::atomic<bool> quitEvent(false);

void signalHandler(int) {
    quitEvent = true;
}

class SpatialVisualizer {
   public:
    void displayResults(dai::ImgFrame& rgb, const dai::ImgFrame& depth, const std::vector<dai::SpatialImgDetection>& detections) {
        cv::Mat rgbFrame = rgb.getCvFrame();
        cv::Mat depthFrameColor = dai::utility::colorizeDepthFrame(depth, 500.0f, 12000.0f, cv::COLORMAP_HOT, true).getCvFrame();
        int height = rgbFrame.rows;
        int width = rgbFrame.cols;

        for(const auto& detection : detections) {
            drawBoundingBoxes(depthFrameColor, detection);
            drawDetections(rgbFrame, detection, width, height);
        }

        cv::imshow("depth", depthFrameColor);
        cv::imshow("rgb", rgbFrame);
    }

   private:
    void drawBoundingBoxes(cv::Mat& depthFrameColor, const dai::SpatialImgDetection& detection) {
        auto roi = detection.boundingBoxMapping.roi;
        roi = roi.denormalize(depthFrameColor.cols, depthFrameColor.rows);
        auto topLeft = roi.topLeft();
        auto bottomRight = roi.bottomRight();
        cv::rectangle(depthFrameColor,
                      cv::Point(static_cast<int>(topLeft.x), static_cast<int>(topLeft.y)),
                      cv::Point(static_cast<int>(bottomRight.x), static_cast<int>(bottomRight.y)),
                      cv::Scalar(255, 255, 255),
                      1);
    }

    void drawDetections(cv::Mat& frame, const dai::SpatialImgDetection& detection, int frameWidth, int frameHeight) {
        int x1 = static_cast<int>(detection.xmin * frameWidth);
        int x2 = static_cast<int>(detection.xmax * frameWidth);
        int y1 = static_cast<int>(detection.ymin * frameHeight);
        int y2 = static_cast<int>(detection.ymax * frameHeight);

        const auto label = detection.labelName.empty() ? std::to_string(detection.label) : detection.labelName;
        cv::Scalar color(255, 255, 255);
        cv::putText(frame, label, cv::Point(x1 + 10, y1 + 20), cv::FONT_HERSHEY_TRIPLEX, 0.5, color);
        cv::putText(frame, std::to_string(detection.confidence * 100), cv::Point(x1 + 10, y1 + 35), cv::FONT_HERSHEY_TRIPLEX, 0.5, color);
        cv::putText(frame,
                    "X: " + std::to_string(static_cast<int>(detection.spatialCoordinates.x)) + " mm",
                    cv::Point(x1 + 10, y1 + 50),
                    cv::FONT_HERSHEY_TRIPLEX,
                    0.5,
                    color);
        cv::putText(frame,
                    "Y: " + std::to_string(static_cast<int>(detection.spatialCoordinates.y)) + " mm",
                    cv::Point(x1 + 10, y1 + 65),
                    cv::FONT_HERSHEY_TRIPLEX,
                    0.5,
                    color);
        cv::putText(frame,
                    "Z: " + std::to_string(static_cast<int>(detection.spatialCoordinates.z)) + " mm",
                    cv::Point(x1 + 10, y1 + 80),
                    cv::FONT_HERSHEY_TRIPLEX,
                    0.5,
                    color);
        cv::rectangle(frame, cv::Point(x1, y1), cv::Point(x2, y2), color, 1);
    }
};

int main(int argc, char** argv) {
    signal(SIGTERM, signalHandler);
    signal(SIGINT, signalHandler);

    // Initialize argument parser
    argparse::ArgumentParser program("spatial_detection", "1.0.0");
    program.add_description("Spatial detection network example with configurable depth source");
    program.add_argument("--depthSource").default_value(std::string("stereo")).help("Depth source: stereo, neural, tof");

    try {
        // Parse arguments
        program.parse_args(argc, argv);
    } catch(const std::runtime_error& err) {
        std::cerr << err.what() << '\n';
        std::cerr << program;
        return EXIT_FAILURE;
    }

    // Get arguments
    std::string depthSourceArg = program.get<std::string>("--depthSource");

    // Validate depth source argument
    if(depthSourceArg != "stereo" && depthSourceArg != "neural" && depthSourceArg != "tof") {
        std::cerr << "Invalid depth source: " << depthSourceArg << '\n';
        std::cerr << "Valid options are: stereo, neural, tof" << '\n';
        return EXIT_FAILURE;
    }

    try {
        float fps = STEREO_DEFAULT_FPS;
        if(depthSourceArg == "neural") {
            fps = NEURAL_FPS;
        }

        // Create pipeline
        dai::Pipeline pipeline;

        // Define sources and outputs
        auto colorSockets = pipeline.getDefaultDevice()->getConnectedCameras(dai::CameraSensorType::COLOR);
        auto colorSocket = colorSockets.empty() ? dai::CameraBoardSocket::CAM_A : colorSockets.front();
        auto camRgb = pipeline.create<dai::node::Camera>();
        camRgb->build(colorSocket, std::nullopt, fps);

        // Create depth source based on argument
        dai::node::DepthSource depthSource;

        if(depthSourceArg == "stereo") {
            auto depth = pipeline.create<dai::node::Depth>();
            depth->build(dai::node::Depth::Algorithm::AUTO, fps, std::make_pair(640u, 400u));

            depthSource = depth;
        } else if(depthSourceArg == "neural") {
            auto monoLeft = pipeline.create<dai::node::Camera>();
            auto monoRight = pipeline.create<dai::node::Camera>();

            monoLeft->build(dai::CameraBoardSocket::CAM_B, std::nullopt, fps);
            monoRight->build(dai::CameraBoardSocket::CAM_C, std::nullopt, fps);

            auto neuralDepth = pipeline.create<dai::node::NeuralDepth>();
            neuralDepth->build(*monoLeft->requestFullResolutionOutput(), *monoRight->requestFullResolutionOutput(), dai::DeviceModelZoo::NEURAL_DEPTH_LARGE);

            depthSource = neuralDepth;
        } else if(depthSourceArg == "tof") {
            auto tof = pipeline.create<dai::node::ToF>();
            depthSource = tof;
        }

        // Create spatial detection network using the unified build method with DepthSource variant
        auto spatialDetectionNetwork = pipeline.create<dai::node::SpatialDetectionNetwork>();

        // Configure spatial detection network
        spatialDetectionNetwork->input.setBlocking(false);
        spatialDetectionNetwork->setBoundingBoxScaleFactor(0.5f);
        spatialDetectionNetwork->setDepthLowerThreshold(100);
        spatialDetectionNetwork->setDepthUpperThreshold(5000);

        // For better results on OAK4, use a segmentation model like "luxonis/yolov8-instance-segmentation-large:coco-640x480"
        // for depth estimation over the objects mask instead of the full bounding box.
        const auto platform = pipeline.getDefaultDevice()->getPlatform();
        spatialDetectionNetwork->build(camRgb, depthSource, yolov6Nano(platform));
        if(platform == dai::Platform::RVC2NG) {
            // Keep the latest RGB and depth inputs when inference falls behind the cameras.
            spatialDetectionNetwork->input.setMaxSize(1);
            spatialDetectionNetwork->inputDepth.setMaxSize(1);
        }

        spatialDetectionNetwork->spatialLocationCalculator->initialConfig->setSegmentationPassthrough(false);

        // RGB and detections share a sequence number. The calculator emits one depth
        // passthrough per result, with the stereo camera's own sequence number.
        auto rgbQueue = spatialDetectionNetwork->passthrough.createOutputQueue(4, true);
        auto depthQueue = spatialDetectionNetwork->passthroughDepth.createOutputQueue(4, true);
        auto detectionsQueue = spatialDetectionNetwork->out.createOutputQueue(4, true);
        SpatialVisualizer visualizer;
        std::cout << "Pipeline starting with depth source: " << depthSourceArg << '\n';
        pipeline.start();
        while(pipeline.isRunning() && !quitEvent) {
            auto detections = detectionsQueue->get<dai::SpatialImgDetections>();
            auto rgb = rgbQueue->get<dai::ImgFrame>();
            auto depth = depthQueue->get<dai::ImgFrame>();
            while(rgb && detections && rgb->getSequenceNum() != detections->getSequenceNum()) {
                if(rgb->getSequenceNum() < detections->getSequenceNum()) {
                    rgb = rgbQueue->get<dai::ImgFrame>();
                } else {
                    detections = detectionsQueue->get<dai::SpatialImgDetections>();
                    depth = depthQueue->get<dai::ImgFrame>();
                }
            }
            if(!detections || !rgb || !depth) break;
            visualizer.displayResults(*rgb, *depth, detections->detections);
            if(cv::waitKey(1) == 'q') break;
        }
        pipeline.stop();
    } catch(const dai::MessageQueue::QueueException&) {
        return EXIT_SUCCESS;
    } catch(const std::exception& e) {
        std::cerr << "Error: " << e.what() << '\n';
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
