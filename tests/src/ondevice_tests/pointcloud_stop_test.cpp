#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <depthai/depthai.hpp>
#include <memory>
#include <thread>

class PointCloudWaitingForDeviceClose : public dai::node::PointCloud {
   public:
    explicit PointCloudWaitingForDeviceClose(const std::shared_ptr<dai::Device>& device) : PointCloud(device) {}

    using PointCloud::buildInternal;

   protected:
    std::shared_ptr<dai::node::internal::PointCloudGpuBackend> createGpuBackend(uint32_t, std::shared_ptr<spdlog::logger>) override {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
        while(!device->isClosed() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return nullptr;
    }
};

TEST_CASE("PointCloud on the host stops without an error when the pipeline stop closes the device before its device read") {
    auto device = std::make_shared<dai::Device>();
    dai::Pipeline pipeline(device);
    auto pointCloud = std::make_shared<PointCloudWaitingForDeviceClose>(device);
    pointCloud->buildInternal();
    pipeline.add(pointCloud);
    pointCloud->setRunOnHost(true);
    pointCloud->setBackend(dai::node::PointCloud::Backend::GPU);
    auto depthInput = pointCloud->inputDepth.createInputQueue();

    pipeline.start();
    pipeline.stop();
    pipeline.wait();

    REQUIRE(device->isClosed());
}
