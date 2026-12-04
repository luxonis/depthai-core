#include <sys/wait.h>
#include <unistd.h>

#include <catch2/catch_all.hpp>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <thread>

#include "utility/Resources.hpp"

// The library starts threads that a fork() child does not get: Resources unpacks the firmware on them, and the
// ThreadedNode logger writes from one.

namespace {

// Forks a child that runs body and leaves through std::exit(), so static destructors run. Returns the wait status,
// or -1 if the child had to be killed after the timeout.
template <typename Body>
int runInForkedChild(Body body) {
    const auto childPid = ::fork();
    REQUIRE(childPid >= 0);
    if(childPid == 0) {
        body();
        std::exit(EXIT_SUCCESS);
    }
    int status = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while(std::chrono::steady_clock::now() < deadline) {
        const auto waitResult = ::waitpid(childPid, &status, WNOHANG);
        REQUIRE(waitResult >= 0);
        if(waitResult == childPid) {
            return status;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    REQUIRE(::kill(childPid, SIGKILL) == 0);
    REQUIRE(::waitpid(childPid, &status, 0) == childPid);
    return -1;
}

bool exitedCleanly(int status) {
    return status != -1 && WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS;
}

}  // namespace

TEST_CASE("a fork child gets the firmware while the parent is still unpacking it") {
    // The unpack takes hundreds of milliseconds, so this forks while it runs.
    dai::Resources::getInstance();
    const int status = runInForkedChild([] {
        (void)dai::Resources::getInstance().getDeviceFirmware(false);
        (void)dai::Resources::getInstance().getBootloaderFirmware();
    });
    REQUIRE(exitedCleanly(status));
}

TEST_CASE("a fork child exits through exit() without waiting for the parent's threads") {
    (void)dai::Resources::getInstance().getDeviceFirmware(false);
    const int status = runInForkedChild([] {});
    REQUIRE(exitedCleanly(status));
}
