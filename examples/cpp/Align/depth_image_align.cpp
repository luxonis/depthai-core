#include <atomic>
#include <chrono>
#include <csignal>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "depthai/depthai.hpp"

// Aligns a depth frame and the image it was computed on to the RGB camera in one step.
//
// StereoDepth gives the depth and the rectified left image on the same pixel grid. Sync puts them in one
// MessageGroup, and Align warps the whole group to the RGB camera: each image pixel moves with its depth
// pixel, so the two stay registered after the alignment.

constexpr float FPS = 15.0f;

const dai::CameraBoardSocket RGB_SOCKET = dai::CameraBoardSocket::CAM_A;
const dai::CameraBoardSocket LEFT_SOCKET = dai::CameraBoardSocket::CAM_B;
const dai::CameraBoardSocket RIGHT_SOCKET = dai::CameraBoardSocket::CAM_C;

std::atomic<bool> quitEvent(false);

void signalHandler(int) {
    quitEvent = true;
}

cv::Mat toBgr(const cv::Mat& frame) {
    cv::Mat bgr;
    if(frame.channels() == 1) {
        cv::cvtColor(frame, bgr, cv::COLOR_GRAY2BGR);
    } else {
        bgr = frame;
    }
    return bgr;
}

int main() {
    signal(SIGTERM, signalHandler);
    signal(SIGINT, signalHandler);

    dai::Pipeline pipeline;

    auto camRgb = pipeline.create<dai::node::Camera>()->build(RGB_SOCKET);
    auto left = pipeline.create<dai::node::Camera>()->build(LEFT_SOCKET);
    auto right = pipeline.create<dai::node::Camera>()->build(RIGHT_SOCKET);
    auto stereo = pipeline.create<dai::node::StereoDepth>();
    auto sync = pipeline.create<dai::node::Sync>();
    auto align = pipeline.create<dai::node::Align>();

    auto rgbOut = camRgb->requestOutput(std::make_pair(640, 480), dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, FPS, true);
    auto leftOut = left->requestOutput(std::make_pair(640, 400), std::nullopt, dai::ImgResizeMode::CROP, FPS);
    auto rightOut = right->requestOutput(std::make_pair(640, 400), std::nullopt, dai::ImgResizeMode::CROP, FPS);

    // The depth and the rectified left image must share one pixel grid
    stereo->setDepthAlign(dai::StereoDepthConfig::AlgorithmControl::DepthAlign::RECTIFIED_LEFT);
    leftOut->link(stereo->left);
    rightOut->link(stereo->right);

    // One group per frame pair. Align needs the entry with the depth to have the name "depth"
    sync->setSyncThreshold(std::chrono::duration<int64_t, std::nano>(static_cast<int64_t>(1e9 / (2.0 * FPS))));
    stereo->depth.link(sync->inputs["depth"]);
    stereo->rectifiedLeft.link(sync->inputs["left"]);

    // MessageGroup inputs are supported only on the host
    align->setRunOnHost(true);
    sync->out.link(align->input);
    rgbOut->link(align->inputAlignTo);

    auto alignedQueue = align->outputAligned.createOutputQueue();
    auto rgbQueue = rgbOut->createOutputQueue(1, false);

    pipeline.start();

    cv::Mat rgb;
    while(pipeline.isRunning() && !quitEvent) {
        auto aligned = alignedQueue->get<dai::MessageGroup>();
        if(aligned == nullptr) continue;
        auto depth = aligned->get<dai::ImgFrame>("depth");
        auto leftAligned = aligned->get<dai::ImgFrame>("left");
        if(auto rgbFrame = rgbQueue->tryGet<dai::ImgFrame>()) rgb = rgbFrame->getCvFrame();

        if(rgb.empty()) continue;

        // Both entries now have the size and the view of the RGB camera
        cv::Mat leftBgr = toBgr(leftAligned->getCvFrame());
        cv::Mat depthColorized = dai::utility::colorizeDepthFrame(*depth).getCvFrame();
        cv::Mat depthOnRgb;
        cv::addWeighted(rgb, 0.5, depthColorized, 0.5, 0, depthOnRgb);

        cv::putText(leftBgr, "Aligned left image", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(255, 255, 255), 2);
        cv::Mat rgbLabeled = rgb.clone();
        cv::putText(rgbLabeled, "RGB", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(255, 255, 255), 2);
        cv::putText(depthOnRgb, "Aligned depth + RGB", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(255, 255, 255), 2);

        cv::Mat view;
        cv::hconcat(std::vector<cv::Mat>{leftBgr, rgbLabeled, depthOnRgb}, view);
        cv::imshow("Aligned left image | RGB | aligned depth + RGB", view);

        if(cv::waitKey(1) == 'q') {
            break;
        }
    }

    pipeline.stop();
    pipeline.wait();

    return 0;
}
