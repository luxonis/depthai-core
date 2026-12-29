#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "utility/LensHealth.hpp"

namespace dai {
namespace gate {

class LensMonitor {  // Checks the lens of one camera on one ISP frame per second, on its own thread
   public:
    explicit LensMonitor(CameraBoardSocket socket);
    ~LensMonitor();
    LensMonitor(const LensMonitor&) = delete;
    LensMonitor& operator=(const LensMonitor&) = delete;

    void offer(const std::shared_ptr<ImgFrame>& frame);
    static std::map<CameraBoardSocket, utility::LensHealth> getAll();

   private:
    void run();

    const CameraBoardSocket socket;
    std::mutex mtx;
    std::condition_variable wake;
    std::shared_ptr<ImgFrame> pending;
    std::chrono::steady_clock::time_point lastOffer;
    bool stopping = false;
    std::thread worker;
};

}  // namespace gate
}  // namespace dai
