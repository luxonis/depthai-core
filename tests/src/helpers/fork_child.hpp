#pragma once

#include <sys/wait.h>
#include <unistd.h>

#include <catch2/catch_all.hpp>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <thread>

namespace dai::test {

inline bool inForkedChild = false;

enum class ChildExit {
    Normal,     // std::exit(): static destructors run, like sys.exit() after os.fork() in Python
    Immediate,  // _exit(): like a Python multiprocessing worker
};

// Forks a child that runs body and leaves as `how` says. Returns its wait status, or -1 if it had to be killed after
// the timeout. A body that throws makes the child exit with EXIT_FAILURE.
template <typename Body>
int runInForkedChild(Body body, ChildExit how = ChildExit::Normal, std::chrono::seconds timeout = std::chrono::seconds(10)) {
    const auto childPid = ::fork();
    REQUIRE(childPid >= 0);
    if(childPid == 0) {
        inForkedChild = true;
        int code = EXIT_SUCCESS;
        try {
            body();
        } catch(const std::exception& e) {
            std::cerr << "fork child failed: " << e.what() << std::endl;
            code = EXIT_FAILURE;
        } catch(...) {
            code = EXIT_FAILURE;  // never return into the test runner's copy in the child
        }
        if(how == ChildExit::Immediate) _exit(code);
        std::exit(code);
    }
    int status = 0;
    const auto deadline = std::chrono::steady_clock::now() + timeout;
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

inline bool exitedCleanly(int status) {
    return status != -1 && WIFEXITED(status) && WEXITSTATUS(status) == EXIT_SUCCESS;
}

}  // namespace dai::test

extern "C" __attribute__((used, visibility("default"))) inline int __lsan_is_turned_off() {
    return dai::test::inForkedChild ? 1 : 0;
}
