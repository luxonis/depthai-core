#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"

namespace {

// Opens the default device first, then the same device again after the previous pipeline
// has closed it. A PoE device is still in use for a few seconds while it reboots.
std::shared_ptr<dai::Device> openDevice(const std::string& deviceId) {
    if(deviceId.empty()) {
        return std::make_shared<dai::Device>();
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    std::string lastError = "device not found";
    do {
        for(const auto& info : dai::Device::getAllAvailableDevices()) {
            if(info.deviceId == deviceId && info.status == X_LINK_SUCCESS) {
                try {
                    return std::make_shared<dai::Device>(info);
                } catch(const std::exception& e) {
                    lastError = e.what();
                }
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    } while(std::chrono::steady_clock::now() < deadline);
    FAIL("Device " << deviceId << " was not available again within 60 seconds (" << lastError << ")");
    return nullptr;
}

}  // namespace

// On RVC2 the IMU driver resets and configures the IMU while the cameras start. With a
// BNO08x the first read after the reset can come too late; the IMU then times out and
// sends its startup message again. The firmware read the empty transfer in between as
// the startup message and failed with "IMU driver failed with error code 1".
TEST_CASE("RVC2 IMU starts together with the cameras after every boot") {
    constexpr int BOOTS = 10;
    constexpr const char* SCRIPT = R"(
while True:
    frame = node.inputs['in'].get()
    node.outputs['out'].send(frame)
)";

    std::string deviceId;
    std::string imuName;
    for(int boot = 0; boot < BOOTS; boot++) {
        CAPTURE(boot);
        // Declared before the device: the log callback uses them until the device closes
        std::mutex logMutex;
        std::vector<std::string> imuErrors;
        auto device = openDevice(deviceId);
        if(boot == 0) {
            if(device->getPlatform() != dai::Platform::RVC2) {
                SKIP("The IMU startup race is specific to the RVC2 firmware");
            }
            deviceId = device->getDeviceId();
            imuName = device->getConnectedIMU();
            if(imuName.empty()) {
                SKIP("The device has no IMU");
            }
        } else {
            // The firmware detects the IMU at boot. A later boot without it is a failure, not a skip.
            REQUIRE(device->getConnectedIMU() == imuName);
        }
        dai::Pipeline p(device);

        device->setLogLevel(dai::LogLevel::WARN);
        device->addLogCallback([&](dai::LogMessage message) {
            if(message.level >= dai::LogLevel::ERR && message.nodeIdName.find("IMU") != std::string::npos) {
                std::lock_guard<std::mutex> lock(logMutex);
                imuErrors.push_back(message.payload);
            }
        });

        auto imu = p.create<dai::node::IMU>();
        imu->enableIMUSensor({dai::IMUSensor::ACCELEROMETER_RAW, dai::IMUSensor::GYROSCOPE_RAW}, 200);
        imu->setBatchReportThreshold(1);
        imu->setMaxBatchReports(10);
        auto imuQueue = imu->out.createOutputQueue();

        // The camera startup load that reproduced the failure: the color camera through
        // ImageManip and a LEON_MSS Script, and the mono cameras at 640x400.
        std::vector<std::shared_ptr<dai::MessageQueue>> cameraQueues;
        for(const auto& features : device->getConnectedCameraFeatures()) {
            auto camera = p.create<dai::node::Camera>()->build(features.socket);
            if(features.socket == dai::CameraBoardSocket::CAM_A) {
                auto* colorOutput = camera->requestOutput({1280, 800}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 10.0f);
                REQUIRE(colorOutput != nullptr);
                auto manip = p.create<dai::node::ImageManip>();
                manip->initialConfig->setOutputSize(416, 416);
                manip->initialConfig->setFrameType(dai::ImgFrame::Type::BGR888p);
                manip->setMaxOutputFrameSize(416 * 416 * 3);
                colorOutput->link(manip->inputImage);
                auto script = p.create<dai::node::Script>();
                script->setProcessor(dai::ProcessorType::LEON_MSS);
                script->setScript(SCRIPT);
                manip->out.link(script->inputs["in"]);
                cameraQueues.push_back(script->outputs["out"].createOutputQueue(4, false));
            } else {
                auto* monoOutput = camera->requestOutput({640, 400}, dai::ImgFrame::Type::GRAY8, dai::ImgResizeMode::CROP, 15.0f);
                REQUIRE(monoOutput != nullptr);
                cameraQueues.push_back(monoOutput->createOutputQueue(4, false));
            }
        }

        const auto loggedImuErrors = [&]() {
            std::lock_guard<std::mutex> lock(logMutex);
            return imuErrors;
        };

        p.start();
        bool hasTimedOut = false;
        auto imuData = imuQueue->get<dai::IMUData>(std::chrono::duration<double>(5), hasTimedOut);
        for(const auto& error : loggedImuErrors()) {
            UNSCOPED_INFO("IMU error: " << error);
        }
        REQUIRE_FALSE(hasTimedOut);
        REQUIRE(imuData != nullptr);
        REQUIRE_FALSE(imuData->packets.empty());
        // The cameras must keep running next to the IMU
        for(auto& queue : cameraQueues) {
            bool cameraTimedOut = false;
            auto frame = queue->get(std::chrono::duration<double>(5), cameraTimedOut);
            REQUIRE_FALSE(cameraTimedOut);
            REQUIRE(frame != nullptr);
        }
        // An IMU error fails the boot even when IMU data arrives
        const auto imuErrorsAtEnd = loggedImuErrors();
        CAPTURE(imuErrorsAtEnd);
        REQUIRE(imuErrorsAtEnd.empty());
        p.stop();
        device->close();
    }
}
