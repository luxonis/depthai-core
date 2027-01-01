#include <algorithm>
#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <chrono>
#include <cstdlib>
#include <limits>
#include <thread>

#include "XLink/XLinkPublicDefines.h"
#include "depthai/capabilities/ImgFrameCapability.hpp"
#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/CameraFeatures.hpp"
#include "depthai/depthai.hpp"
#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/pipeline/datatype/BenchmarkReport.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/xlink/XLinkConnection.hpp"

TEST_CASE("Camera sensor configs configurations") {
    using std::chrono::steady_clock;
    constexpr auto RESET_REMOTE_TIMEOUT_MS = std::chrono::milliseconds(2000);
    // Minimum FPS is incorrectly advertised, so this test sets the minimum to 8 FPS.
    constexpr float MINIMUM_FPS_RVC4 = 8.0f;  // TODO(Jakob) - remove this when fixed on device side

    // Maximum FPS on RVC2 is 120, because of 3A limitations
    constexpr float MAXIMUM_FPS_RVC2 = 120.0f;

    dai::DeviceInfo connectedDeviceInfo;
    std::vector<dai::CameraFeatures> connectedCameraFeautres;
    {
        auto device = dai::Device();
        connectedCameraFeautres = device.getConnectedCameraFeatures();
        connectedDeviceInfo.deviceId = device.getDeviceId();
        connectedDeviceInfo.platform = device.getDeviceInfo().platform;
    }

    for(const auto& cameraFeatures : connectedCameraFeautres) {
        for(const auto& config : cameraFeatures.configs) {
            auto minimumFps = connectedDeviceInfo.platform == X_LINK_RVC4 ? std::max(MINIMUM_FPS_RVC4, config.minFps) : config.minFps;
            auto maximumFps = connectedDeviceInfo.platform == X_LINK_MYRIAD_X ? std::min(MAXIMUM_FPS_RVC2, config.maxFps) : config.maxFps;
            for(const auto& fpsVariant : {maximumFps, minimumFps}) {
                std::cout << "Testing camera " << cameraFeatures.socket << " with resolution " << config.width << "x" << config.height << " at fps "
                          << fpsVariant << " on device " << connectedDeviceInfo.getDeviceId() << "\n"
                          << std::flush;

                auto disappearStart = steady_clock::now();
                while(steady_clock::now() - disappearStart < RESET_REMOTE_TIMEOUT_MS) {
                    std::vector<dai::DeviceInfo> devices = dai::XLinkConnection::getAllConnectedDevices(X_LINK_ANY_STATE, true, 50);
                    bool found = false;
                    for(const auto& dev : devices) {
                        if(dev.deviceId == connectedDeviceInfo.deviceId) {
                            found = true;
                        }
                    }
                    if(!found) {
                        break;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
                dai::Pipeline pipeline{std::make_shared<dai::Device>(connectedDeviceInfo)};
                auto benchmarkIn = pipeline.create<dai::node::BenchmarkIn>();
                benchmarkIn->sendReportEveryNMessages(static_cast<uint32_t>(std::round(fpsVariant)));
                auto camera = pipeline.create<dai::node::Camera>()->build(cameraFeatures.socket, std::pair(config.width, config.height), fpsVariant);
                camera->requestOutput(std::pair(config.width, config.height))->link(benchmarkIn->input);
                auto benchmarkQueue = benchmarkIn->report.createOutputQueue();
                pipeline.start();
                benchmarkQueue->get<dai::BenchmarkReport>();
                for(int i = 0; i < 3; i++) {
                    auto benchmarkReport = benchmarkQueue->get<dai::BenchmarkReport>();
                    if(!pipeline.isHolisticReplayEnabled()) REQUIRE(benchmarkReport->fps == Catch::Approx(fpsVariant).margin(fpsVariant * 0.15f));
                }
            }
        }
    }
}

TEST_CASE("Camera pool sizes") {
    auto firstDevice = dai::Device::getFirstAvailableDevice();
    auto isRvc4 = std::get<1>(firstDevice).platform == X_LINK_RVC4;
    for(const int overrideQueueSize : (isRvc4 ? std::vector<int>{-1, 2, 17, 3, 50, 4, 5} : std::vector<int>{-1, 2, 17, 3, 4, 5})) {
        std::cout << "Testing num frames = " << overrideQueueSize << "\n" << std::flush;
        dai::Pipeline pipeline;
        std::map<dai::CameraBoardSocket, std::vector<std::tuple<int, int, float>>> streamsRvc4{
            // Has to be (for now):
            // - without FpsRegulator (different fps per same sensor)(different fps on different sensors also doesn't work right now)
            // - without ManipResizer so size should be supported by ISP directly
            {dai::CameraBoardSocket::CAM_A, {{640, 480, 30.0f}, {1920, 1440, 30.0f}}},
            {dai::CameraBoardSocket::CAM_B, {{640, 400, 30.0f}, {1280, 800, 30.0f}}},
            {dai::CameraBoardSocket::CAM_C, {{640, 400, 30.0f}, {1280, 800, 30.0f}}},
        };
        // RVC2 is more RAM bound so use smaller sizes for the test
        std::map<dai::CameraBoardSocket, std::vector<std::tuple<int, int, float>>> streamsRvc2{
            // Has to be (for now):
            // - not a size supported directly by ISP as then isp is passed trough and the isp pool size value is used not the outputs pool size
            {dai::CameraBoardSocket::CAM_A, {{300, 300, 30.0f}}},
            {dai::CameraBoardSocket::CAM_B, {{300, 300, 30.0f}, {200, 200, 30.0f}}},
            {dai::CameraBoardSocket::CAM_C, {{200, 200, 30.0f}}},
        };
        auto streams = isRvc4 ? streamsRvc4 : streamsRvc2;
        std::vector<std::shared_ptr<dai::MessageQueue>> outQueues;
        std::vector<int> outQueuesCounter;
        std::vector<std::shared_ptr<dai::node::Camera>> cameras;
        auto script = pipeline.create<dai::node::Script>();
        // If startup AutoCalibration is enabled globally, default pool count is increased by 3.
        const char* autoCalibrationEnv = std::getenv("DEPTHAI_AUTOCALIBRATION");
        const bool autoCalibrationOnStartup =
            autoCalibrationEnv != nullptr && (std::string(autoCalibrationEnv) == "ON_START" || std::string(autoCalibrationEnv) == "CONTINUOUS");
        const int defaultQueueSizeBase = isRvc4 ? 7 : 3;
        const int defaultQueueSize = defaultQueueSizeBase + (autoCalibrationOnStartup ? 3 : 0);
        int queueSize = overrideQueueSize == -1 ? defaultQueueSize : overrideQueueSize;
        constexpr unsigned int messageQueueSize = 1000;
        for(const auto& [socket, resolutions] : streams) {
            auto camera = pipeline.create<dai::node::Camera>()->build(socket);
            camera->properties.maxSizePoolOutputs = 1 * 1024 * 1024 * 1024;
            if(overrideQueueSize != -1) {
                camera->properties.numFramesPoolOutputs = overrideQueueSize;
            }
            for(const auto& resolution : resolutions) {
                std::string theKey = std::to_string(outQueues.size());
                std::string inputName = "in" + theKey;
                std::string outputName = "out" + theKey;
                camera->requestOutput({std::get<0>(resolution), std::get<1>(resolution)}, std::nullopt, dai::ImgResizeMode::CROP, std::get<2>(resolution))
                    ->link(script->inputs[inputName]);
                script->inputs[inputName].setBlocking(false);
                script->inputs[inputName].setMaxSize(messageQueueSize);
                outQueues.push_back(script->outputs[outputName].createOutputQueue(messageQueueSize, false));
                outQueuesCounter.push_back(0);
            }
            cameras.push_back(camera);
        }
        auto release = script->inputs["release"].createInputQueue();
        std::string scriptContent = isRvc4 ? R"(
            from depthai import BenchmarkReport)"
                                           : "";
        scriptContent += R"(
            all_frames=[]
            max_id = )" + std::to_string(outQueues.size() - 1)
                         + R"(
            while node.inputs["release"].tryGet() is None:
                for idx in range(max_id + 1):
                    the_key = str(idx)
                    frame = node.inputs["in" + the_key].tryGet()
                    if frame is not None:
                        all_frames.append(frame)
                        out = BenchmarkReport()
                        node.outputs["out" + the_key].send(out)
            all_frames = []
            while True:
                for idx in range(max_id + 1):
                    the_key = str(idx)
                    frame = node.inputs["in" + the_key].tryGet()
                    if frame is not None:
                        out = BenchmarkReport()
                        node.outputs["out" + the_key].send(out)
        )";
        script->setScript(scriptContent);
        pipeline.start();
        std::vector<std::reference_wrapper<dai::MessageQueue>> anyQueue;
        for(const auto& queue : outQueues) anyQueue.push_back(*queue);
        const auto countFrames = [&](std::chrono::steady_clock::duration limit, int enough) {
            const auto end = std::chrono::steady_clock::now() + limit;
            while(*std::min_element(outQueuesCounter.begin(), outQueuesCounter.end()) < enough) {
                const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(end - std::chrono::steady_clock::now());
                if(left.count() <= 0 || !dai::MessageQueue::waitAny(anyQueue, left)) return;
                for(size_t idx = 0; idx < outQueues.size(); ++idx) {
                    while(outQueues[idx]->tryGet()) ++outQueuesCounter[idx];
                }
            }
        };
        countFrames(std::chrono::seconds(20), queueSize);
        countFrames(std::chrono::seconds(2), std::numeric_limits<int>::max());
        for(const auto& count : outQueuesCounter) {
            REQUIRE(count == queueSize);
        }
        release->send(std::make_shared<dai::Buffer>());
        countFrames(std::chrono::seconds(30), queueSize + 200);
        for(const auto& count : outQueuesCounter) {
            REQUIRE(count >= queueSize + 200);
        }
    }
}
