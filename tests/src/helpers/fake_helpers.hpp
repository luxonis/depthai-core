#pragma once
#include <filesystem>
#include <fstream>
#include <future>

#include "fake_camera.hpp"
#include "law_test.hpp"
using Json = nlohmann::json;
using Socket = dai::CameraBoardSocket;
using namespace std::chrono_literals;

struct Joined {  // Declare it before the pipeline: the end of the pipeline ends the function
    std::thread t;
    ~Joined() {
        if(t.joinable()) t.join();
    }
};

// Runs hidden cases of this program, each in its own process and all at the same time: {case, {environment of the first run, of the second run, ...}}.
// depthai reads an environment variable one time, and some of its functions have pauses of more than a second
inline void inNewProcesses(const std::vector<std::pair<std::string, std::vector<std::string>>>& runs) {
    const auto self = std::filesystem::read_symlink("/proc/self/exe").string();
    std::vector<std::pair<std::string, std::future<int>>> results;
    for(const auto& [testCase, environments] : runs) {
        std::string name;
        for(char c : testCase) name += c == ',' ? "\\," : std::string(1, c);  // Catch2 takes a comma for the end of the name
        for(const auto& environment : environments) {
            const auto command = environment + " '" + self + "' '" + name + "' >&2";
            results.emplace_back(environment + " " + testCase, std::async(std::launch::async, [command] { return std::system(command.c_str()); }));
        }
    }
    for(auto& [run, result] : results) {
        INFO(run);
        CHECK(result.get() == 0);
    }
}
// For DEPTHAI_WATCHDOG, in milliseconds. A short limit shows a loss of the link fast. But on a busy PC it takes a slow thread for a loss, so the limit grows
// with the number of threads that want a CPU
inline int watchdogLimit() {
    static const int limit = [] {
        double average = 0, running = 0;
        std::string other;
        std::ifstream("/proc/loadavg") >> average >> other >> other >> running;
        return 200 * (1 + static_cast<int>(std::max(average, running) / std::thread::hardware_concurrency()));
    }();
    return limit;
}

inline std::string mode() {  // What the parent process asks for: LAW_MODE=
    const char* m = std::getenv("LAW_MODE");
    return m ? m : "";
}

inline std::string text(Rand& r) {
    std::string s(static_cast<size_t>(r.integer(0, 20)), ' ');
    for(auto& c : s) c = static_cast<char>(r.integer(32, 126));
    return s;
}
inline std::vector<uint8_t> bytes(Rand& r, size_t n) {
    std::vector<uint8_t> b(n);
    for(auto& x : b) x = static_cast<uint8_t>(r.g());
    return b;
}
inline dai::EepromData eeprom(Rand& r, const std::vector<Socket>& sockets) {
    dai::EepromData e;
    e.productName = "OAK-" + std::to_string(r.g()), e.boardName = text(r), e.batchTime = r.g(), e.boardOptions = r.g();
    const auto pixels = [&] { return static_cast<float>(r.real(1, 4000)); };
    for(auto s : sockets) {
        auto& c = e.cameraData[s];
        c.width = static_cast<uint16_t>(r.integer(1, 4000)), c.height = static_cast<uint16_t>(r.integer(1, 4000));
        c.intrinsicMatrix = {{pixels(), 0, pixels()}, {0, pixels(), pixels()}, {0, 0, 1}};
        c.distortionCoeff.assign(14, static_cast<float>(r.real(-1, 1)));
    }
    return e;
}
