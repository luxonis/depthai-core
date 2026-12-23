#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "depthai/basalt/BasaltVIO.hpp"
#include "depthai/depthai.hpp"
#include "depthai/log/LogCallback.hpp"

// BasaltVIO start-up on a device with an IMU and two mono cameras (CAM_B, CAM_C). Run by hand: ctest -L vio

namespace {

using Clock = std::chrono::steady_clock;

constexpr auto kTimeout = std::chrono::seconds(20);

// Log messages of the host library whose payload holds `text`.
class LogCollector {
   public:
    explicit LogCollector(std::string text) : text(std::move(text)) {
        id = dai::addLogCallback([this](dai::LogMessage msg) {
            if(msg.payload.find(this->text) == std::string::npos) return;
            std::lock_guard<std::mutex> lock(mtx);
            messages.push_back(std::move(msg));
        });
    }
    ~LogCollector() {
        dai::removeLogCallback(id);
    }
    std::vector<dai::LogMessage> get() {
        std::lock_guard<std::mutex> lock(mtx);
        return messages;
    }

   private:
    std::string text;
    int id = -1;
    std::mutex mtx;
    std::vector<dai::LogMessage> messages;
};

struct VioPipeline {
    dai::Pipeline pipeline;
    std::shared_ptr<dai::node::BasaltVIO> vio;
    dai::Node::Output* leftOut = nullptr;

    VioPipeline(int width, int height) {
        auto left = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B, std::nullopt, 30);
        auto right = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C, std::nullopt, 30);
        auto imu = pipeline.create<dai::node::IMU>();
        vio = pipeline.create<dai::node::BasaltVIO>();
        imu->enableIMUSensor({dai::IMUSensor::ACCELEROMETER_RAW, dai::IMUSensor::GYROSCOPE_RAW}, 200);
        imu->setBatchReportThreshold(1);
        imu->setMaxBatchReports(10);
        leftOut = left->requestOutput(std::make_pair(width, height));
        leftOut->link(vio->left);
        right->requestOutput(std::make_pair(width, height))->link(vio->right);
        imu->out.link(vio->imu);
    }
};

}  // namespace

TEST_CASE("BasaltVIO: a cropped output uses the intrinsics of its frame", "[vio][basalt][device]") {
    // 640x480 is a crop of the 1280x800 sensor: the calibration scaled to the frame size has another focal length.
    LogCollector used("BasaltVIO camera");
    VioPipeline p(640, 480);
    p.vio->setLogLevel(dai::LogLevel::DEBUG);
    auto leftQueue = p.leftOut->createOutputQueue(1, false);
    auto odometryQueue = p.vio->transform.createOutputQueue();

    p.pipeline.start();
    bool timedOut = false;
    REQUIRE(odometryQueue->get<dai::Odometry>(kTimeout, timedOut) != nullptr);
    REQUIRE_FALSE(timedOut);
    const auto frame = leftQueue->get<dai::ImgFrame>();
    REQUIRE(frame != nullptr);
    const auto frameFx = frame->getTransformation().getIntrinsicMatrix()[0][0];
    p.pipeline.stop();

    const auto messages = used.get();
    REQUIRE(messages.size() == 2);  // left, right
    const auto& left = messages.front().payload;
    float fx = 0.0f;
    REQUIRE(std::sscanf(left.substr(left.find("fx=")).c_str(), "fx=%f", &fx) == 1);
    CAPTURE(left, frameFx);
    REQUIRE(fx == Catch::Approx(frameFx).epsilon(0.001));
}

TEST_CASE("BasaltVIO: a missing calibration file fails in start()", "[vio][basalt][device]") {
    VioPipeline p(640, 400);
    p.vio->setCalibrationPath("/nonexistent/basalt_calibration.json");
    REQUIRE_THROWS_WITH(p.pipeline.start(), Catch::Matchers::ContainsSubstring("BasaltVIO"));
}

TEST_CASE("BasaltVIO: a start-up error is a BasaltVIO error, not a communication error", "[vio][basalt][device]") {
    // The estimator starts on the thread that delivers the first stereo pair; with the on-device Sync that is the
    // XLink reader. A calibration file that exists but does not parse fails there.
    const std::string path = "basalt_vio_test_invalid_calibration.json";
    std::ofstream(path) << "not json";
    LogCollector communication("Communication exception");
    LogCollector named("BasaltVIO failed to start");
    VioPipeline p(640, 400);
    p.vio->setCalibrationPath(path);

    p.pipeline.start();
    const auto deadline = Clock::now() + kTimeout;
    while(p.pipeline.isRunning() && Clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const bool stopped = !p.pipeline.isRunning();
    p.pipeline.stop();
    std::remove(path.c_str());

    REQUIRE(stopped);
    REQUIRE(communication.get().empty());
    REQUIRE(named.get().size() == 1);
}
