#include "depthai/pipeline/node/host/HostCamera.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/videoio.hpp>
#include <thread>

#include "imgproc/Color.hpp"
#include "imgproc/Resize.hpp"
#include "utility/CvMatViews.hpp"

namespace dai {
namespace node {

void HostCamera::run() {
    cv::VideoCapture cap(0);
    if(!cap.isOpened()) {
        throw std::runtime_error("Couldn't open camera");
    }
    int64_t seqNum = 0;
    while(mainLoop()) {
        cv::Mat frame;
        auto success = cap.read(frame);
        if(frame.empty() || !success) {
            throw std::runtime_error("Couldn't capture frame");
        }
        cv::Mat frameResized(480, 640, frame.type());
        imgproc::resize(utility::constView(frame), utility::mutableView(frameResized));
        auto imgFrame = std::make_shared<ImgFrame>();
        imgFrame->setFrame(frameResized);
        imgFrame->setTimestamp(std::chrono::steady_clock::now());
        imgFrame->setSequenceNum(seqNum++);
        imgFrame->setType(ImgFrame::Type::RGB888i);
        imgFrame->setWidth(frameResized.cols);
        imgFrame->setHeight(frameResized.rows);

        cv::Mat preview(frameResized.size(), frameResized.type());
        imgproc::swapRb(utility::constView(frameResized), utility::mutableView(preview));
        cv::imshow("HostCameraPreview", preview);
        out.send(imgFrame);
    }
}

}  // namespace node
}  // namespace dai
