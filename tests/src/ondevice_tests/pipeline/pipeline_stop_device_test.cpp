#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "depthai/depthai.hpp"

namespace {
// Calls the device after the stop signal, like the DynamicCalibration thread that finishes a solve during Pipeline::stop()
class LateDeviceCallNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, LateDeviceCallNode> {
   public:
    constexpr static const char* NAME = "LateDeviceCallNode";
    std::shared_ptr<dai::Device> device;
    std::shared_ptr<std::string> error = std::make_shared<std::string>("not called");
    void run() override {
        while(mainLoop()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        try {
            device->getConnectedCameraFeatures();
            error->clear();
        } catch(const std::exception& ex) {
            *error = ex.what();
        }
    }
};
}  // namespace

TEST_CASE("Pipeline::stop() keeps the device open until the host node threads have finished") {
    dai::Pipeline p;
    auto node = p.create<LateDeviceCallNode>();
    node->device = p.getDefaultDevice();
    auto cam = p.create<dai::node::Camera>()->build();
    auto queue = cam->requestOutput({640, 400})->createOutputQueue();
    p.start();
    REQUIRE(queue->get<dai::ImgFrame>() != nullptr);
    p.stop();
    p.wait();
    REQUIRE(*node->error == "");
}
