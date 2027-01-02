#include "depthai/pipeline/node/host/HostCamera.hpp"

#include <opencv2/videoio.hpp>
#include <thread>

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
        imgFrame->setCvFrame(frameResized, ImgFrame::Type::BGR888i);
        imgFrame->setTimestamp(std::chrono::steady_clock::now());
        imgFrame->setSequenceNum(seqNum++);
        out.send(imgFrame);
    }
}

}  // namespace node
}  // namespace dai
