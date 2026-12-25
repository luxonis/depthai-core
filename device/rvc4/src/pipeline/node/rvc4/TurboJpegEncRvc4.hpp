#pragma once

#include <pthread.h>
#include <sched.h>
#include <spdlog/async_logger.h>

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include "depthai/pipeline/datatype/ImgFrame.hpp"

namespace dai {
namespace gate {

class TurboJpegEncRvc4 {
   public:
    explicit TurboJpegEncRvc4(std::shared_ptr<spdlog::async_logger> logger);
    ~TurboJpegEncRvc4();

    TurboJpegEncRvc4(const TurboJpegEncRvc4&) = delete;
    TurboJpegEncRvc4& operator=(const TurboJpegEncRvc4&) = delete;
    TurboJpegEncRvc4(TurboJpegEncRvc4&&) = delete;
    TurboJpegEncRvc4& operator=(TurboJpegEncRvc4&&) = delete;

    std::tuple<bool, std::string> encode(const std::shared_ptr<dai::ImgFrame>& frame, int quality, std::vector<std::uint8_t>& outJpeg);

    void requestStop();
    void stop();

   private:
    struct WorkerState;

    struct StripBuffer {
        std::vector<std::uint8_t> bytes;
        std::size_t ecsOffset{0};
        std::size_t ecsLength{0};
    };

    struct FrameJob {
        const std::uint8_t* yPlane{nullptr};
        const std::uint8_t* uvPlane{nullptr};
        std::size_t yAvailableBytes{0};
        std::size_t stride{0};
        std::size_t uvHeight{0};
        int width{0};
        int height{0};
        int quality{95};
        int numStrips{0};
    };

    struct CoreSelection {
        std::vector<int> cores;
        std::size_t bigCoreCount{1};
    };

    void workerLoop(std::size_t workerIndex);
    void processStrips(std::size_t workerIndex);
    static bool encodeStrip(WorkerState& worker, const FrameJob& job, int stripIndex, StripBuffer& outStrip);
    static bool mergeStrips(const std::vector<StripBuffer>& strips, int numStrips, int width, int height, std::vector<std::uint8_t>& outJpeg);
    static CoreSelection selectCores();

    std::shared_ptr<spdlog::async_logger> logger;
    std::deque<WorkerState> workers;
    std::vector<std::thread> threads;
    std::vector<StripBuffer> strips;
    std::size_t bigCoreCount{1};

    FrameJob currentJob{};
    std::atomic<int> nextStrip{0};
    std::atomic<bool> stopping{false};

    std::mutex mutex;
    std::condition_variable workCv;
    std::condition_variable doneCv;
    std::uint64_t jobGeneration{0};
    std::size_t remainingWorkers{0};
    bool shutdownWorkers{false};

    bool savedCallerAffinity{false};
    pthread_t ownerThread{};
    cpu_set_t originalCallerAffinity{};
};

}  // namespace gate
}  // namespace dai
