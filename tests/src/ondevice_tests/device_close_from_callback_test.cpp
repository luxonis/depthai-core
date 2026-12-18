#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "depthai/depthai.hpp"
#include "depthai/log/LogLevel.hpp"
#include "depthai/pipeline/InputQueue.hpp"

TEST_CASE("Device close from a log callback does not self-join the logging thread") {
    // Declared outside the inner scope so it outlives the Pipeline and the Device (and their threads)
    std::mutex mtx;
    std::condition_variable cv;
    std::atomic<bool> called{false};
    bool done = false;
    std::string closeError;

    {
        dai::Pipeline pipeline;
        auto device = pipeline.getDefaultDevice();

        auto script = pipeline.create<dai::node::Script>();
        script->setScript(R"(
            _ = node.io["log"].get()
            node.warn("trigger close")
            )");
        auto in = script->inputs["log"].createInputQueue();

        device->setLogLevel(dai::LogLevel::WARN);
        device->setLogOutputLevel(dai::LogLevel::WARN);

        pipeline.start();

        // A raw pointer: holding a shared_ptr (or locking a weak_ptr) here could let the logging thread
        // drop the last reference and run ~DeviceBase() on itself
        dai::Device* devicePtr = device.get();
        const std::string expectedNodeIdName = "Script(" + std::to_string(script->id) + ")";
        device->addLogCallback([&mtx, &cv, &called, &done, &closeError, devicePtr, expectedNodeIdName](dai::LogMessage message) {
            if(message.nodeIdName != expectedNodeIdName) return;
            if(message.payload.find("trigger close") == std::string::npos) return;
            if(called.exchange(true)) return;

            std::string err;
            try {
                devicePtr->close();  // Runs on the logging thread
            } catch(const std::exception& e) {
                err = e.what();
            } catch(...) {
                err = "unknown exception";
            }
            {
                std::lock_guard<std::mutex> lock(mtx);
                closeError = std::move(err);
                done = true;
            }
            cv.notify_all();
        });

        in->send(std::make_shared<dai::Buffer>());
        {
            std::unique_lock<std::mutex> lock(mtx);
            cv.wait_for(lock, std::chrono::seconds(10), [&] { return done; });
            REQUIRE(done);  // Checked under the lock: on a timeout the callback could still write
            INFO(closeError);
            REQUIRE(closeError.empty());
        }
        REQUIRE(device->isClosed());
    }  // ~Pipeline() releases the default device: ~DeviceBase() runs here, on the main thread, and joins the logging thread
}
