#pragma once
#include <stdint.h>

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <tuple>

#include "OfflineJpegEncoder.hpp"
#include "depthai/pipeline/datatype/EncodedFrame.hpp"
#include "depthai/pipeline/node/VideoEncoder.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "rvc4/TurboJpegEncRvc4.hpp"
#include "rvc4/V4l2EncRvc4.hpp"
#include "utilities/DmaHeapMemory.hpp"
#include "utilities/ErrorMacros.hpp"

namespace dai {
class VectorMemory;
namespace gate {

class VideoEncoder : public node::VideoEncoder {
    std::shared_ptr<spdlog::async_logger>& logger = ThreadedNode::pimpl->logger;

   private:
    class DmaBufferPool {
       public:
        explicit DmaBufferPool(std::size_t maxBuffers = 4) : maxBuffers(maxBuffers) {}
        DmaBufferPool(const DmaBufferPool&) = delete;
        DmaBufferPool& operator=(const DmaBufferPool&) = delete;

        std::shared_ptr<DmaHeapMemory> acquire(std::size_t requiredSize);
        void release(std::shared_ptr<DmaHeapMemory> buffer);
        void stop();

       private:
        std::size_t maxBuffers{4};
        std::size_t allocatedCount{0};
        bool stopped{false};
        std::deque<std::shared_ptr<DmaHeapMemory>> freeBuffers;
        std::mutex mtx;
        std::condition_variable cv;
    };

    std::shared_ptr<V4l2EncRvc4> encodePipeline;
    std::shared_ptr<TurboJpegEncRvc4> turboJpegEncoder;
    std::mutex encodePipelineMutex;

   public:
    constexpr static const char* NAME = node::VideoEncoder::NAME;

   public:
    struct PassthroughMessage {
        std::shared_ptr<ImgFrame> input;
        std::shared_ptr<DmaHeapMemory> inputStaging;
        ImgFrame frame;
    };

    struct JpegJob {
        std::shared_ptr<DmaHeapMemory> outputBuffer;
        PassthroughMessage msg;
    };

    VideoEncoder() : VideoEncoder(std::make_unique<VideoEncoder::Properties>()) {}
    VideoEncoder(std::unique_ptr<VideoEncoder::Properties> props) : node::VideoEncoder(std::move(props)) {}
    bool runOnHost() const override {
        return true;
    }
    void run() override;
    void stop() override;
    void requestKeyframe();

    void notifyJpegData(JpegJob* job, uint32_t encodedSize) noexcept;
    void sendBuffer(const ImgFrame& frameMeta,
                    const uint8_t* buffer,
                    std::size_t bufferSize,
                    EncodedFrame::FrameType frameType = EncodedFrame::FrameType::Unknown);
    void sendEncodedMemory(const ImgFrame& frameMeta,
                           std::shared_ptr<VectorMemory> sharedData,
                           EncodedFrame::FrameType frameType = EncodedFrame::FrameType::Unknown);

   private:
    DmaBufferPool jpegOutputPool{4};
    DmaBufferPool jpegInputStagingPool{4};
    std::size_t jpegOutputBufferSize{0};
    OfflineJpegEncoder jpegEncoder{[this](void* jobTag, uint32_t encodedSize) { notifyJpegData(static_cast<JpegJob*>(jobTag), encodedSize); }};
    static EncodedFrame::FrameType frameTypeFromV4l2Flags(std::uint32_t v4l2Flags);
    void initialize(int width, int height);
    std::tuple<bool, std::string> copyFrame(std::shared_ptr<dai::ImgFrame> frame, std::shared_ptr<DmaHeapMemory>& outBuffer);
};

}  // namespace gate
}  // namespace dai
