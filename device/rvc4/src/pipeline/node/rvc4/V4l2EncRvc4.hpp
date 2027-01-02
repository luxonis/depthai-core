#pragma once

#include <spdlog/async_logger.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/properties/VideoEncoderProperties.hpp"
#include "pipeline/node/rvc4/VideoEncoderPts.hpp"
#include "utilities/DmaHeapMemory.hpp"

namespace dai {
namespace gate {

class V4l2EncRvc4 {
   public:
    struct InputSlot {
        bool inUse{false};
        std::shared_ptr<dai::ImgFrame> pinnedFrame;
        std::shared_ptr<DmaHeapMemory> stagingBuf;
    };

    struct CaptureSlot {
        std::shared_ptr<DmaHeapMemory> buf;
    };

    struct PendingMeta {
        std::uint64_t ptsUs{0};
        ImgFrame frameMeta;
        std::chrono::steady_clock::time_point submitTs;
    };

    using FrameCallback = std::function<void(const PendingMeta&, const std::uint8_t* data, std::size_t size, std::uint32_t v4l2Flags)>;

    V4l2EncRvc4(dai::VideoEncoderProperties props, std::shared_ptr<spdlog::async_logger> logger, FrameCallback callback);
    ~V4l2EncRvc4();

    V4l2EncRvc4(const V4l2EncRvc4&) = delete;
    V4l2EncRvc4& operator=(const V4l2EncRvc4&) = delete;

    std::tuple<bool, std::string> pushFrame(std::shared_ptr<dai::ImgFrame> frame);
    void requestKeyframe();
    void requestStop();
    void stop();

   private:
    static constexpr std::uint32_t BUFFER_COUNT = 4U;
    static constexpr std::uint32_t MIN_BITRATE = 1U;
    static constexpr std::uint32_t MAX_BITRATE = 245000000U;

    static int xioctl(int fd, unsigned long request, void* arg);
    static bool setCtrl(int fd, std::uint32_t id, std::int32_t value);
    static bool queryIsMsmEncoder(int fd, bool allowGenericM2m);
    static int openEncoderDevice();
    static std::uint32_t computeAutoBitrate(int width, int height, std::uint32_t fps);

    std::tuple<bool, std::string> configureLocked(int width, int height, dai::ImgFrame::Type type);
    void cleanupLocked() noexcept;
    void pollLoop();
    bool drainOutput();
    bool drainCapture(std::vector<std::uint8_t>& pendingCodecConfig, std::vector<std::uint8_t>& combinedBuf) noexcept;
    PendingMeta popPendingMeta(std::uint64_t ptsUs);
    void signalWake() noexcept;
    void setError(std::string msg);
    std::string getErrorMsg() const;

    dai::VideoEncoderProperties props;
    std::shared_ptr<spdlog::async_logger> logger;
    FrameCallback frameCallback;
    VideoEncoderPts inputPts;

    int v4l2Fd{-1};
    int wakeEventFd{-1};
    int configuredWidth{0};
    int configuredHeight{0};
    std::uint32_t expectedStride{0};
    std::uint32_t expectedScanlines{0};
    std::size_t expectedPlaneStride{0};
    std::uint32_t inputSizeImage{0};
    std::uint32_t captureSizeImage{0};
    std::uint32_t configuredBFrames{0};

    bool outputBufsAllocated{false};
    bool captureBufsAllocated{false};
    bool outputStreaming{false};
    bool captureStreaming{false};

    std::atomic<bool> configured{false};
    std::atomic<bool> stopping{false};
    std::atomic<bool> error{false};
    std::atomic<bool> keyframeRequested{false};
    std::atomic<bool> encoderStarted{false};
    std::atomic<std::uint32_t> inFlightInputs{0};

    std::vector<InputSlot> inputSlots;
    std::vector<CaptureSlot> captureSlots;
    std::deque<PendingMeta> pendingMeta;

    std::mutex lifecycleMutex;
    std::mutex wakeMutex;
    std::mutex slotMutex;
    std::condition_variable slotCv;
    std::mutex metaMutex;
    mutable std::mutex errorMutex;
    std::string errorMsg;

    std::thread pollThread;
};

}  // namespace gate
}  // namespace dai
