#include "depthai/pipeline/node/host/Display.hpp"

#include <spdlog/spdlog.h>

#include <chrono>
#include <opencv2/opencv.hpp>

#include "depthai/pipeline/Pipeline.hpp"
#include "imgproc/Contour.hpp"
#include "utility/CvMatViews.hpp"

namespace dai {
namespace node {

class FPSCounter {
   public:
    void update() {
        if(frames.size() >= 30) {
            frames.pop_front();
        }
        frames.push_back(std::chrono::steady_clock::now());
    }

    float getFPS() {
        if(frames.size() < 2) {
            return 0;
        }
        auto first = frames.front();
        auto last = frames.back();
        auto duration = last - first;
        return frames.size() / std::chrono::duration_cast<std::chrono::duration<float>>(duration).count();
    }

   private:
    std::deque<std::chrono::steady_clock::time_point> frames;
};

Display::Display(std::string name) : name(std::move(name)) {}

Display& Display::setWindowName(std::string windowName) {
    if(isRunning()) throw std::runtime_error("Display: setWindowName must be called before the pipeline starts");
    name = std::move(windowName);
    return *this;
}

std::string Display::getWindowName() const {
    return name;
}

void Display::run() {
    const auto windowName = name;  // stop() clears isRunning() before this thread exits, so a setter call then must not race with imshow
    auto fpsCounter = FPSCounter();
    while(mainLoop()) {
        std::shared_ptr<dai::ImgFrame> imgFrame = nullptr;
        {
            auto blockEvent = this->inputBlockEvent();
            imgFrame = input.get<dai::ImgFrame>();
        }
        if(imgFrame != nullptr) {
            fpsCounter.update();
            auto fps = fpsCounter.getFPS();
            using namespace std::chrono;
            auto latencyMs = duration_cast<milliseconds>(steady_clock::now() - imgFrame->getTimestamp());
            auto frame = imgFrame->getCvFrame();
            if(!frame.empty()) {
                const auto view = utility::mutableView(frame);
                imgproc::putText(view, fmt::format("FPS: {:.2f}", fps), {10, 30}, {0.0, 255.0, 0.0, 0.0});
                imgproc::putText(view, fmt::format("Latency: {}ms", latencyMs.count()), {10, 60}, {0.0, 255.0, 0.0, 0.0});
            }
            cv::imshow(windowName, frame);
            auto key = cv::waitKey(1);
            if(key == 'q') {
                stopPipeline();
                break;
            }
        }
    }
}
}  // namespace node
}  // namespace dai
