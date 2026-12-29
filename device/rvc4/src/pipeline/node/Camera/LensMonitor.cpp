#include "pipeline/node/Camera/LensMonitor.hpp"

#include "utility/SensorHealth.hpp"

namespace dai {
namespace gate {

namespace {

constexpr auto PERIOD = std::chrono::seconds(1);

std::mutex resultsMtx;
std::map<CameraBoardSocket, utility::LensHealth> results;
std::map<CameraBoardSocket, std::optional<float>> lightChanges;

}  // namespace

LensMonitor::LensMonitor(CameraBoardSocket socket) : socket(socket), worker([this] { run(); }) {}

LensMonitor::~LensMonitor() {
    {
        std::lock_guard<std::mutex> lock(mtx);
        stopping = true;
    }
    wake.notify_one();
    worker.join();
    std::lock_guard<std::mutex> lock(resultsMtx);
    results.erase(socket);
    lightChanges.erase(socket);
}

void LensMonitor::offer(const std::shared_ptr<ImgFrame>& frame) {
    const auto now = std::chrono::steady_clock::now();
    {
        std::lock_guard<std::mutex> lock(mtx);
        if(pending || now - lastOffer < PERIOD) return;
        lastOffer = now;
        pending = frame;
    }
    wake.notify_one();
}

std::map<CameraBoardSocket, utility::LensHealth> LensMonitor::getAll() {
    std::lock_guard<std::mutex> lock(resultsMtx);
    return results;
}

void LensMonitor::run() {
    utility::LensHealthCheck check;
    std::vector<std::uint8_t> luma;
    while(true) {
        std::shared_ptr<ImgFrame> frame;
        {
            std::unique_lock<std::mutex> lock(mtx);
            wake.wait(lock, [this] { return stopping || pending != nullptr; });
            if(stopping) return;
            frame = std::move(pending);
        }
        std::size_t width = 0;
        std::size_t height = 0;
        const bool readable = utility::copyLuma(*frame, luma, width, height);
        const float exposure = std::chrono::duration<float, std::micro>(frame->getExposureTime()).count() * static_cast<float>(frame->getSensitivity());
        frame.reset();  // The camera gets its buffer back before the check runs
        if(!readable) continue;
        bool othersSteady = false;
        {
            std::lock_guard<std::mutex> lock(resultsMtx);
            for(const auto& [other, change] : lightChanges) othersSteady |= other != socket && change.value_or(0.0f) > utility::LensHealthCheck::STEADY_LIGHT;
        }
        const auto health = check.add(luma.data(), width, height, width, exposure, othersSteady);
        std::lock_guard<std::mutex> lock(resultsMtx);
        results[socket] = health;
        lightChanges[socket] = check.lightChange();
    }
}

}  // namespace gate
}  // namespace dai
