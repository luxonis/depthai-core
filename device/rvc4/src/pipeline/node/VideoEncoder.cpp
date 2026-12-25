#include "VideoEncoder.hpp"

#include <linux/videodev2.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <memory>

#include "camera/CameraSingleton.hpp"
#include "camera/HalBufferMemory.hpp"
#include "depthai/pipeline/datatype/EncodedFrame.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/utility/OffsetMemory.hpp"
#include "depthai/utility/VectorMemory.hpp"
#include "pipeline/NodeTiming.hpp"
#include "utilities/AcceleratorMemory.hpp"
#include "utilities/DmaBufSyncGuard.hpp"
#include "utilities/ErrorMacros.hpp"

#undef DEBUG
#ifdef DEBUG_ON
    #define DEBUG(A) fprintf(stderr, "VideoEncoder: " A "\n")
    #define DEBUG_V(A, ...) fprintf(stderr, "VideoEncoder: " A "\n", __VA_ARGS__)
#else
    #define DEBUG(...)
    #define DEBUG_V(...)
#endif

#undef DAI_PRINTF_TIME
#ifdef TIME_DEBUG_ON
    #define DAI_PRINTF_TIME(...) printf(__VA_ARGS__)
#else
    #define DAI_PRINTF_TIME(...)
#endif

namespace dai {
namespace gate {

std::shared_ptr<DmaHeapMemory> VideoEncoder::DmaBufferPool::acquire(std::size_t requiredSize) {
    constexpr std::size_t DMA_PAGE_SIZE = 4096U;
    const std::size_t alignedSize = (requiredSize + DMA_PAGE_SIZE - 1U) & ~(DMA_PAGE_SIZE - 1U);
    std::shared_ptr<DmaHeapMemory> undersized;
    {
        std::unique_lock<std::mutex> lock(mtx);
        cv.wait(lock, [this]() { return stopped || !freeBuffers.empty() || allocatedCount < maxBuffers; });
        if(stopped) {
            return nullptr;
        }
        if(!freeBuffers.empty()) {
            auto buf = std::move(freeBuffers.front());
            freeBuffers.pop_front();
            if(buf->getMaxSize() >= alignedSize) {
                return buf;
            }
            undersized = std::move(buf);
            --allocatedCount;
        }
        ++allocatedCount;
    }
    undersized.reset();
    try {
        return std::make_shared<DmaHeapMemory>(alignedSize);
    } catch(...) {
        {
            std::lock_guard<std::mutex> lock(mtx);
            --allocatedCount;
        }
        cv.notify_one();
        throw;
    }
}

void VideoEncoder::DmaBufferPool::release(std::shared_ptr<DmaHeapMemory> buffer) {
    if(!buffer) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mtx);
        if(stopped) {
            if(allocatedCount > 0U) {
                --allocatedCount;
            }
            return;
        }
        freeBuffers.push_back(std::move(buffer));
    }
    cv.notify_one();
}

void VideoEncoder::DmaBufferPool::stop() {
    std::deque<std::shared_ptr<DmaHeapMemory>> discarded;
    {
        std::lock_guard<std::mutex> lock(mtx);
        stopped = true;
        discarded.swap(freeBuffers);
    }
    cv.notify_all();
}

EncodedFrame::FrameType VideoEncoder::frameTypeFromV4l2Flags(std::uint32_t v4l2Flags) {
    if((v4l2Flags & V4L2_BUF_FLAG_KEYFRAME) != 0U) {
        return EncodedFrame::FrameType::I;
    }
    if((v4l2Flags & V4L2_BUF_FLAG_PFRAME) != 0U) {
        return EncodedFrame::FrameType::P;
    }
    if((v4l2Flags & V4L2_BUF_FLAG_BFRAME) != 0U) {
        return EncodedFrame::FrameType::B;
    }
    return EncodedFrame::FrameType::Unknown;
}

std::tuple<bool, std::string> VideoEncoder::copyFrame(std::shared_ptr<dai::ImgFrame> frame, std::shared_ptr<DmaHeapMemory>& outBuffer) {
    if(!frame || !frame->data) {
        return {false, "Empty input frame data"};
    }
    auto data = frame->data;
    const auto rawSpan = [&data]() -> span<const std::uint8_t> {
        if(const auto* offsetMem = dynamic_cast<const OffsetMemory*>(data.get()); offsetMem != nullptr) {
            return offsetMem->getOffsetData();
        }
        return data->getData();
    }();
    if(rawSpan.data() == nullptr || rawSpan.empty()) {
        return {false, "Empty input frame data"};
    }
    const std::size_t dataSize = rawSpan.size();
    try {
        outBuffer = jpegInputStagingPool.acquire(dataSize);
    } catch(const std::exception& ex) {
        return {false, fmt::format("Failed to allocate JPEG staging DMA buffer: {}", ex.what())};
    }
    if(!outBuffer) {
        return {false, "VideoEncoder is stopping"};
    }
    const DmaBufSyncGuard srcReadSync(getReadableDmaBufFd(data), DMA_BUF_SYNC_READ);
    if(!srcReadSync.ok()) {
        jpegInputStagingPool.release(std::move(outBuffer));
        return {false, "Failed to sync JPEG input DMA buffer for CPU read"};
    }
    const DmaBufSyncGuard dstWriteSync(outBuffer->fd(), DMA_BUF_SYNC_WRITE);
    if(!dstWriteSync.ok()) {
        jpegInputStagingPool.release(std::move(outBuffer));
        return {false, "Failed to sync JPEG staging DMA buffer for CPU write"};
    }
    std::memcpy(outBuffer->getData().data(), rawSpan.data(), dataSize);
    return {true, ""};
}

void VideoEncoder::sendBuffer(const ImgFrame& frameMeta, const uint8_t* buffer, std::size_t bufferSize, EncodedFrame::FrameType frameType) {
    DAI_LOG_TIME_START(sendBuffer);
    const bool sendBitstream = !bitstream.getConnections().empty();
    const bool sendOut = !out.getConnections().empty();
    std::shared_ptr<VectorMemory> payload;
    if(sendBitstream || sendOut) {
        payload = std::make_shared<VectorMemory>();
        if(bufferSize > 0) {
            DAI_LOG_TIME_START(sendBufferMEMCPY);
            payload->assign(buffer, buffer + bufferSize);
            DAI_LOG_TIME_END(sendBufferMEMCPY);
        }
    }
    sendEncodedMemory(frameMeta, std::move(payload), frameType);
    DAI_LOG_TIME_END(sendBuffer);
}

void VideoEncoder::sendEncodedMemory(const ImgFrame& frameMeta, std::shared_ptr<VectorMemory> payload, EncodedFrame::FrameType frameType) {
    const bool sendBitstream = !bitstream.getConnections().empty();
    const bool sendOut = !out.getConnections().empty();
    const std::size_t bufferSize = payload ? payload->size() : 0U;
    std::shared_ptr<VectorMemory> outPayload;
    if(sendBitstream && sendOut) {
        outPayload = std::make_shared<VectorMemory>();
        if(payload && !payload->empty()) {
            outPayload->assign(payload->begin(), payload->end());
        }
    } else if(sendOut) {
        outPayload = std::move(payload);
    }
    if(sendBitstream) {
        auto bitstream_frame = std::make_shared<dai::ImgFrame>();
        bitstream_frame->setMetadata(frameMeta);
        bitstream_frame->setSize(frameMeta.getWidth(), frameMeta.getHeight());
        bitstream_frame->setType(dai::ImgFrame::Type::BITSTREAM);
        bitstream_frame->data = std::move(payload);

        {
            auto blockEvent = this->outputBlockEvent();
            bitstream.send(bitstream_frame);
        }
    }
    if(sendOut) {
        auto bitstream_frame = std::make_shared<dai::EncodedFrame>();
        bitstream_frame->setBufferMetadataFrom(&frameMeta);

        bitstream_frame->cam = frameMeta.cam;
        bitstream_frame->instanceNum = frameMeta.instanceNum;
        bitstream_frame->transformation = frameMeta.transformation;

        bitstream_frame->setSize(frameMeta.getWidth(), frameMeta.getHeight());

        bitstream_frame->quality = properties.quality;
        bitstream_frame->bitrate = properties.bitrate;
        EncodedFrame::Profile profile = EncodedFrame::Profile::JPEG;
        switch(properties.profile) {
            case VideoEncoderProperties::Profile::H264_BASELINE:
            case VideoEncoderProperties::Profile::H264_HIGH:
            case VideoEncoderProperties::Profile::H264_MAIN:
                profile = EncodedFrame::Profile::AVC;
                break;
            case VideoEncoderProperties::Profile::H265_MAIN:
                profile = EncodedFrame::Profile::HEVC;
                break;
            case VideoEncoderProperties::Profile::MJPEG:
            case VideoEncoderProperties::Profile::JPEG_TURBO:
                profile = EncodedFrame::Profile::JPEG;
                break;
        }
        bitstream_frame->profile = profile;
        bitstream_frame->lossless = (properties.profile == VideoEncoderProperties::Profile::MJPEG) && properties.lossless;
        bitstream_frame->type = frameType;
        bitstream_frame->frameSize = static_cast<std::uint32_t>(bufferSize);
        bitstream_frame->data = std::move(outPayload);

        {
            auto blockEvent = this->outputBlockEvent();
            out.send(bitstream_frame);
        }
    }
    this->pipelineEventDispatcher->endTrackedEvent(PipelineEvent::Type::LOOP, "_mainLoop", frameMeta.getSequenceNum());
}

void VideoEncoder::notifyJpegData(JpegJob* job, uint32_t encodedSize) {
    DAI_LOG_TIME_START(notifyJpegData);
    std::unique_ptr<JpegJob> ownedJob(job);
    if(!ownedJob) {
        logger->error("JPEG completion received with null job.");
        return;
    }
    auto outputBuffer = std::move(ownedJob->outputBuffer);
    auto inputStaging = std::move(ownedJob->msg.inputStaging);
    if(!outputBuffer) {
        jpegInputStagingPool.release(std::move(inputStaging));
        logger->error("JPEG completion received with null output buffer.");
        return;
    }
    const auto& frame = ownedJob->msg.frame;
    const std::size_t maxSize = outputBuffer->getMaxSize();
    const std::size_t copySize = std::min<std::size_t>(encodedSize, maxSize);
    DEBUG_V("End compressing, encodedSize: %d", encodedSize);
    try {
        const DmaBufSyncGuard outReadSync(outputBuffer->fd(), DMA_BUF_SYNC_READ);
        if(!outReadSync.ok()) {
            logger->error("Failed to sync JPEG output DMA buffer for CPU read");
        } else {
            sendBuffer(frame, outputBuffer->getData().data(), copySize);
        }
    } catch(const std::exception& exception) {
        logger->error("Exception in VideoEncoder::sendBuffer(): {}", exception.what());
    } catch(const std::string& exception) {
        logger->error("Exception in VideoEncoder::sendBuffer(): {}", exception);
    } catch(...) {
        logger->error("Exception in VideoEncoder::sendBuffer(): Unknown type of exception");
    }
    jpegOutputPool.release(std::move(outputBuffer));
    jpegInputStagingPool.release(std::move(inputStaging));
    DAI_LOG_TIME_END(notifyJpegData);
}

void VideoEncoder::initialize(int width, int height) {
    DAI_CHECK_IN(width > 0 && height > 0);
    constexpr std::size_t ALIGN = 64U;
    const std::size_t alignedW = (static_cast<std::size_t>(width) + ALIGN - 1U) & ~(ALIGN - 1U);
    const std::size_t alignedH = (static_cast<std::size_t>(height) + ALIGN - 1U) & ~(ALIGN - 1U);
    jpegOutputBufferSize = std::max(alignedW * alignedH * 4U, static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3U / 2U + 512U * 1024U);

    (void)CameraSingleton::getInstance();
    DAI_CHECK_IN(jpegEncoder.initialize(width, height));
}

void VideoEncoder::run() {
    logger->info("{} running on {}.", this->getName(), runOnHost() ? "host" : "device");
    if(properties.bitrate && properties.maxBitrate && properties.rateCtrlMode == dai::VideoEncoderProperties::RateControlMode::VBR) {
        logger->warn("Both bitrate and maxBitrate are set, bitrate will be ignored.");
        properties.bitrate = properties.maxBitrate;
    }
    const bool useTurboJpeg = (properties.profile == VideoEncoderProperties::Profile::JPEG_TURBO);
    const bool useHwJpeg = (properties.profile == VideoEncoderProperties::Profile::MJPEG);
    const bool useV4l2 = (!useTurboJpeg && !useHwJpeg);
    std::shared_ptr<V4l2EncRvc4> activePipeline;
    std::shared_ptr<TurboJpegEncRvc4> activeTurboJpeg;
    if(useV4l2) {
        activePipeline = std::make_shared<V4l2EncRvc4>(
            properties, logger, [this](const V4l2EncRvc4::PendingMeta& meta, const std::uint8_t* data, std::size_t size, std::uint32_t v4l2Flags) {
                logger->debug("VideoEncoder latency is {}ms",
                              std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - meta.submitTs).count());
                sendBuffer(meta.frameMeta, data, size, frameTypeFromV4l2Flags(v4l2Flags));
            });
        {
            std::lock_guard<std::mutex> lock(encodePipelineMutex);
            encodePipeline = activePipeline;
        }
    } else if(useTurboJpeg) {
        if(properties.lossless) {
            logger->warn("VideoEncoder JPEG_TURBO does not support lossless mode; encoding lossy JPEG.");
        }
        activeTurboJpeg = std::make_shared<TurboJpegEncRvc4>(logger);
        {
            std::lock_guard<std::mutex> lock(encodePipelineMutex);
            turboJpegEncoder = activeTurboJpeg;
        }
    }

    struct PipelineCleanupGuard {
        VideoEncoder& owner;
        std::shared_ptr<V4l2EncRvc4>& pipeline;
        std::shared_ptr<TurboJpegEncRvc4>& turboJpeg;
        ~PipelineCleanupGuard() {
            if(owner.isRunning()) {
                try {
                    owner.stopPipeline();
                } catch(...) {
                }
            }
            if(pipeline != nullptr) {
                pipeline->stop();
            }
            if(turboJpeg != nullptr) {
                turboJpeg->stop();
            }
            {
                std::lock_guard<std::mutex> lock(owner.encodePipelineMutex);
                owner.encodePipeline.reset();
                owner.turboJpegEncoder.reset();
            }
            pipeline.reset();
            turboJpeg.reset();
        }
    } cleanupGuard{*this, activePipeline, activeTurboJpeg};

    bool first_frame = false;
    while(isRunning()) {
        auto startTs = std::chrono::steady_clock::now();
        std::shared_ptr<dai::ImgFrame> inputFrame;
        {
            auto blockEvent = this->inputBlockEvent();
            inputFrame = input.get<dai::ImgFrame>();
        }
        auto tGotInput = std::chrono::steady_clock::now();
        this->pipelineEventDispatcher->startTrackedEvent(PipelineEvent::Type::LOOP, "_mainLoop", inputFrame->getSequenceNum(), startTs);
        DAI_LOG_TIME_START(getFrame);
        DEBUG("VideoEncoder Got frame from queue\n");
        auto tProcessed = std::chrono::steady_clock::now();
        if(useV4l2) {
            bool ok = false;
            std::string errorMsg;
            std::tie(ok, errorMsg) = activePipeline->pushFrame(inputFrame);
            if(!ok) {
                if(!isRunning()) {
                    break;
                }
                throw std::runtime_error(fmt::format("Could not encode the frame, error occured: {}", errorMsg));
            }
        } else if(useTurboJpeg) {
            auto encodedData = std::make_shared<VectorMemory>();
            bool ok = false;
            std::string errorMsg;
            std::tie(ok, errorMsg) = activeTurboJpeg->encode(inputFrame, properties.quality, *encodedData);
            if(!ok) {
                if(!isRunning()) {
                    break;
                }
                throw std::runtime_error(fmt::format("Could not encode the frame, error occured: {}", errorMsg));
            }
            sendEncodedMemory(*inputFrame, std::move(encodedData));
        } else {
            if(!inputFrame || !inputFrame->data) {
                throw std::runtime_error("VideoEncoder received an empty frame");
            }
            auto passthroughMessage = PassthroughMessage();
            if(!first_frame) {
                first_frame = true;
                initialize(static_cast<int>(inputFrame->getWidth()), static_cast<int>(inputFrame->getHeight()));
            }
            DAI_CHECK_IN(jpegEncoder.isInitialized());
            auto job = std::make_unique<JpegJob>();
            uint8_t quality = properties.quality;
            DAI_CHECK_IN(jpegOutputBufferSize > 0U);
            auto outputBuffer = jpegOutputPool.acquire(jpegOutputBufferSize);
            if(!outputBuffer || !isRunning()) {
                jpegOutputPool.release(std::move(outputBuffer));
                break;
            }

            const native_handle_t* inputHandle = nullptr;
            int inputFd = -1;
            auto inData = std::dynamic_pointer_cast<HalBufferMemory>(inputFrame->data);
            if(inData && inData->privHnd != nullptr) {
                inputHandle = inData->privHnd;
            } else if(inputFrame->data->getOffset() == 0U) {
                inputFd = AcceleratorMemory::dmaBufFd(*inputFrame->data);
            }
            if(inputHandle != nullptr || inputFd >= 0) {
                passthroughMessage.input = inputFrame;  // the whole frame until postproc: a frame pool reuses the data once the frame is released
            } else {
                std::shared_ptr<DmaHeapMemory> stagingBuffer;
                bool ok = false;
                std::string errorMsg;
                std::tie(ok, errorMsg) = copyFrame(inputFrame, stagingBuffer);
                if(!ok) {
                    jpegOutputPool.release(std::move(outputBuffer));
                    if(!isRunning()) {
                        break;
                    }
                    throw std::runtime_error(fmt::format("Could not copy the frame, error occured: {}", errorMsg));
                }
                inputFd = stagingBuffer->fd();
                passthroughMessage.inputStaging = std::move(stagingBuffer);
            }
            const int outputFd = outputBuffer->fd();
            passthroughMessage.frame = ImgFrame().setMetadata(*inputFrame);
            DEBUG("Before encode()");
            job->outputBuffer = std::move(outputBuffer);
            job->msg = std::move(passthroughMessage);
            JpegJob* jobTag = job.release();  // From here the encoder owns the job and hands it back through notifyJpegData()
            DAI_LOG_TIME_START(getFrameJpegEncode);
            const bool encoded = (inputHandle != nullptr) ? jpegEncoder.encode(inputHandle, outputFd, inputFrame->getSequenceNum(), quality, jobTag)
                                                          : jpegEncoder.encode(inputFd, outputFd, inputFrame->getSequenceNum(), quality, jobTag);
            DAI_LOG_TIME_END(getFrameJpegEncode);
            DEBUG("After encode()");
            if(!encoded) {
                std::unique_ptr<JpegJob> failedJob(jobTag);
                jpegOutputPool.release(std::move(failedJob->outputBuffer));
                jpegInputStagingPool.release(std::move(failedJob->msg.inputStaging));
                DAI_CHECK_IN(false);
            }
        }
        DAI_LOG_TIME_END(getFrame);
        auto tAbsoluteEnd = std::chrono::steady_clock::now();
        dai::gate::logTiming(logger, this->getName(), startTs, tGotInput, tProcessed, tAbsoluteEnd);
    }
}
void VideoEncoder::requestKeyframe() {
    if(properties.profile == VideoEncoderProperties::Profile::MJPEG || properties.profile == VideoEncoderProperties::Profile::JPEG_TURBO) return;
    std::lock_guard<std::mutex> lock(encodePipelineMutex);
    if(!encodePipeline) {
        logger->debug("VideoEncoder keyframe request arrived before the encoder was ready");
        return;
    }
    encodePipeline->requestKeyframe();
}

void VideoEncoder::stop() {
    ThreadedNode::stop();
    jpegOutputPool.stop();
    jpegInputStagingPool.stop();
    std::shared_ptr<V4l2EncRvc4> pipeline;
    std::shared_ptr<TurboJpegEncRvc4> turboJpeg;
    {
        std::lock_guard<std::mutex> lock(encodePipelineMutex);
        pipeline = encodePipeline;
        turboJpeg = turboJpegEncoder;
    }
    if(pipeline != nullptr) {
        pipeline->requestStop();
    }
    if(turboJpeg != nullptr) {
        turboJpeg->requestStop();
    }
}

}  // namespace gate
}  // namespace dai
