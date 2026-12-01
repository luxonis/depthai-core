#include <atomic>
#include <catch2/catch_all.hpp>

#include "depthai/log/LogCallback.hpp"
#include "utility/Logging.hpp"

namespace {

// A global object is constructed before the library logging, so its destructor runs after the library logging would be destroyed
class LogBridge {
   public:
    void start() {
        id = dai::addLogCallback([this](dai::LogMessage) { messages++; });
    }
    ~LogBridge() {
        if(id < 0) return;
        dai::removeLogCallback(id);
        dai::Logging::getInstance().logger.warn("log_callback_exit_test log after the callback was removed");
    }
    int id = -1;
    std::atomic<int> messages{0};
};

LogBridge bridge;

}  // namespace

TEST_CASE("A global object can remove its log callback and log in its destructor") {
    bridge.start();
    dai::Logging::getInstance().logger.error("log_callback_exit_test message");
    REQUIRE(bridge.messages == 1);
}
