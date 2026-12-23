#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "depthai/depthai.hpp"

namespace {

double processCpuSeconds() {
    std::ifstream stat("/proc/self/stat");
    std::string text((std::istreambuf_iterator<char>(stat)), std::istreambuf_iterator<char>());
    std::istringstream fields(text.substr(text.rfind(')') + 2));
    std::string field;
    unsigned long long utime = 0, stime = 0;
    for(int i = 3; i <= 15 && fields >> field; ++i) {
        if(i == 14) utime = std::stoull(field);
        if(i == 15) stime = std::stoull(field);
    }
    return static_cast<double>(utime + stime) / static_cast<double>(sysconf(_SC_CLK_TCK));
}

std::pair<unsigned long long, unsigned long long> systemCpuJiffies() {
    std::ifstream stat("/proc/stat");
    std::string cpu;
    unsigned long long value = 0, total = 0, idle = 0;
    stat >> cpu;
    for(int i = 0; i < 8 && stat >> value; ++i) {
        total += value;
        if(i == 3 || i == 4) idle += value;
    }
    return {total - idle, total};
}

double processRssMiB(const std::string& pid) {
    std::ifstream status("/proc/" + pid + "/status");
    std::string line;
    while(std::getline(status, line)) {
        if(line.rfind("VmRSS:", 0) == 0) return std::stod(line.substr(6)) / 1024.0;
    }
    return 0.0;
}

double firmwareRssMiB() {
    double rss = 0.0;
    for(const auto& entry : std::filesystem::directory_iterator("/proc")) {
        const auto pid = entry.path().filename().string();
        std::ifstream comm(entry.path() / "comm");
        std::string name;
        if(comm >> name && name.rfind("depthai-device-", 0) == 0) rss += processRssMiB(pid);
    }
    return rss;
}

double percentile(std::vector<double> values, double p) {
    if(values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    return values[std::min(values.size() - 1, static_cast<std::size_t>(p * static_cast<double>(values.size())))];
}

}  // namespace

int main(int argc, char** argv) {
    const int width = argc > 1 ? std::atoi(argv[1]) : 1920;
    const int height = argc > 2 ? std::atoi(argv[2]) : 1080;
    const float fps = argc > 3 ? static_cast<float>(std::atof(argv[3])) : 30.0f;
    const int seconds = argc > 4 ? std::atoi(argv[4]) : 20;
    const bool overXLink = argc > 5 && std::string(argv[5]) == "xlink";

    auto device = overXLink ? std::make_shared<dai::Device>(dai::DeviceInfo::local()) : std::make_shared<dai::Device>();
    dai::Pipeline pipeline(device);
    auto camera = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
    auto queue = camera->requestOutput(std::make_pair(width, height), dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, fps)->createOutputQueue(8, false);
    pipeline.start();

    for(auto warmupEnd = std::chrono::steady_clock::now() + std::chrono::seconds(3); std::chrono::steady_clock::now() < warmupEnd;) queue->get<dai::ImgFrame>();

    std::vector<double> latenciesMs;
    long long frames = 0, missed = 0, lastSequence = -1;
    const auto cpuStart = processCpuSeconds();
    const auto systemStart = systemCpuJiffies();
    const auto start = std::chrono::steady_clock::now();
    const auto end = start + std::chrono::seconds(seconds);
    while(std::chrono::steady_clock::now() < end) {
        auto frame = queue->get<dai::ImgFrame>();
        const auto now = std::chrono::steady_clock::now();
        latenciesMs.push_back(std::chrono::duration<double, std::milli>(now - frame->getTimestamp()).count());
        const auto sequence = frame->getSequenceNum();
        if(lastSequence >= 0 && sequence > lastSequence + 1) missed += sequence - lastSequence - 1;
        lastSequence = sequence;
        ++frames;
    }
    const auto wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    const auto cpu = processCpuSeconds() - cpuStart;
    const auto systemEnd = systemCpuJiffies();
    const double systemCpu = 100.0 * static_cast<double>(systemEnd.first - systemStart.first) / static_cast<double>(systemEnd.second - systemStart.second);
    const double appRss = processRssMiB("self");
    const double firmwareRss = overXLink ? firmwareRssMiB() : 0.0;
    pipeline.stop();

    double latencySum = 0.0;
    for(const auto latency : latenciesMs) latencySum += latency;
    std::printf(
        "{\"mode\": \"%s\", \"language\": \"cpp\", \"width\": %d, \"height\": %d, \"fps_requested\": %.1f, \"seconds\": %.1f, \"frames\": %lld, \"fps\": %.2f, "
        "\"missed\": %lld, "
        "\"latency_ms\": {\"mean\": %.2f, \"p50\": %.2f, \"p95\": %.2f, \"max\": %.2f}, \"app_cpu_percent\": %.1f, \"system_cpu_percent\": %.1f, "
        "\"app_rss_mib\": %.1f, \"firmware_rss_mib\": %.1f}\n",
        overXLink ? "xlink" : "in-process",
        width,
        height,
        fps,
        wall,
        frames,
        static_cast<double>(frames) / wall,
        missed,
        latenciesMs.empty() ? 0.0 : latencySum / static_cast<double>(latenciesMs.size()),
        percentile(latenciesMs, 0.5),
        percentile(latenciesMs, 0.95),
        percentile(latenciesMs, 1.0),
        100.0 * cpu / wall,
        systemCpu,
        appRss,
        firmwareRss);
    return 0;
}
