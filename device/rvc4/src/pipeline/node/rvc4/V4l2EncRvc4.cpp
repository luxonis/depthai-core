#include "V4l2EncRvc4.hpp"

#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <spdlog/fmt/fmt.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <exception>
#include <limits>
#include <utility>

#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/utility/OffsetMemory.hpp"
#include "utilities/AcceleratorMemory.hpp"
#include "utilities/DmaBufSyncGuard.hpp"

#ifndef V4L2_CID_CODEC_BASE
    #define V4L2_CID_CODEC_BASE V4L2_CID_MPEG_BASE
#endif

#ifndef V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR
    #define V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR (V4L2_CID_CODEC_BASE + 644)
#endif

namespace dai {
namespace gate {

int V4l2EncRvc4::xioctl(int fd, unsigned long request, void* arg) {
    int rc = 0;
    do {
        rc = ioctl(fd, request, arg);
    } while(rc < 0 && errno == EINTR);
    return rc;
}

bool V4l2EncRvc4::setCtrl(int fd, std::uint32_t id, std::int32_t value) {
    v4l2_control ctrl{};
    ctrl.id = id;
    ctrl.value = value;
    return xioctl(fd, VIDIOC_S_CTRL, &ctrl) == 0;
}

bool V4l2EncRvc4::queryIsMsmEncoder(int fd, bool allowGenericM2m) {
    v4l2_capability cap{};
    if(xioctl(fd, VIDIOC_QUERYCAP, &cap) < 0) {
        return false;
    }
    const std::uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) != 0U ? cap.device_caps : cap.capabilities;
    const auto* cardRaw = reinterpret_cast<const char*>(cap.card);
    const std::string card(cardRaw, strnlen(cardRaw, sizeof(cap.card)));
    if(card.find("msm_vidc_encoder") != std::string::npos) {
        return true;
    }
    return allowGenericM2m && ((caps & V4L2_CAP_VIDEO_M2M_MPLANE) != 0U);
}

int V4l2EncRvc4::openEncoderDevice() {
    const int primaryFd = open("/dev/video33", O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if(primaryFd >= 0) {
        if(queryIsMsmEncoder(primaryFd, true)) {
            return primaryFd;
        }
        close(primaryFd);
    }

    for(int idx = 0; idx < 64; ++idx) {
        if(idx == 33) {
            continue;
        }
        const std::string path = fmt::format("/dev/video{}", idx);
        const int fd = open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if(fd < 0) {
            continue;
        }
        if(queryIsMsmEncoder(fd, false)) {
            return fd;
        }
        close(fd);
    }
    return -1;
}

std::uint32_t V4l2EncRvc4::computeAutoBitrate(int width, int height, std::uint32_t fps) {
    struct BitrateReference {
        double pixels;
        double bitrate;
    };

    constexpr std::array<BitrateReference, 4> references = {
        {{1280.0 * 720.0, 4.0e6}, {1920.0 * 1080.0, 8.5e6}, {2560.0 * 1440.0, 14.0e6}, {3840.0 * 2160.0, 20.0e6}}};

    const double pixels = static_cast<double>(width) * static_cast<double>(height);
    double bitrateAt30Fps = 0.0;

    if(pixels <= references.front().pixels) {
        bitrateAt30Fps = references.front().bitrate * pixels / references.front().pixels;
    } else if(pixels >= references.back().pixels) {
        bitrateAt30Fps = references.back().bitrate * pixels / references.back().pixels;
    } else {
        const auto upper = std::upper_bound(
            references.begin(), references.end(), pixels, [](double value, const BitrateReference& reference) { return value < reference.pixels; });
        const auto lower = upper - 1;
        const double ratio = (pixels - lower->pixels) / (upper->pixels - lower->pixels);
        bitrateAt30Fps = lower->bitrate + ratio * (upper->bitrate - lower->bitrate);
    }

    const double bitrate = bitrateAt30Fps * static_cast<double>(fps) / 30.0;
    return static_cast<std::uint32_t>(std::clamp(bitrate, static_cast<double>(MIN_BITRATE), static_cast<double>(MAX_BITRATE)));
}

V4l2EncRvc4::V4l2EncRvc4(dai::VideoEncoderProperties props, std::shared_ptr<spdlog::async_logger> logger, FrameCallback callback)
    : props(std::move(props)), logger(std::move(logger)), frameCallback(std::move(callback)), inputPts(this->props.frameRate) {
    if(!VideoEncoderPts::isValidFrameRate(this->props.frameRate) && this->logger) {
        this->logger->warn(
            "VideoEncoder: the frame rate {} is not a positive number; frames without a device timestamp are timed at {} FPS. Set a positive frame "
            "rate with setFrameRate().",
            this->props.frameRate,
            inputPts.getFrameRate());
    }
}

V4l2EncRvc4::~V4l2EncRvc4() {
    stop();
}

std::tuple<bool, std::string> V4l2EncRvc4::configureLocked(int width, int height, dai::ImgFrame::Type type) {
    if(stopping.load(std::memory_order_acquire)) {
        return {false, "VideoEncoder is stopping"};
    }
    if(configured.load(std::memory_order_acquire)) {
        return {true, ""};
    }
    if(width <= 0 || height <= 0) {
        return {false, fmt::format("Invalid VideoEncoder frame dimensions: {}x{}", width, height)};
    }
    if(type != dai::ImgFrame::Type::NV12) {
        if(logger) {
            logger->error("Unsupported input datatype - currently Video Encoder only supports NV12 color format.");
        }
        return {false, "Unsupported input datatype - VideoEncoder only supports NV12 color format"};
    }

    std::uint32_t capturePixFmt = 0;
    switch(props.profile) {
        case VideoEncoderProperties::Profile::H264_BASELINE:
        case VideoEncoderProperties::Profile::H264_MAIN:
        case VideoEncoderProperties::Profile::H264_HIGH:
            capturePixFmt = V4L2_PIX_FMT_H264;
            break;
        case VideoEncoderProperties::Profile::H265_MAIN:
            capturePixFmt = V4L2_PIX_FMT_HEVC;
            break;
        default:
            return {false, "Unsupported VideoEncoder profile for V4L2 encoder"};
    }

    v4l2Fd = openEncoderDevice();
    if(v4l2Fd < 0) {
        return {false, "Failed to open V4L2 msm_vidc_encoder device"};
    }

    const int eventFd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if(eventFd < 0) {
        const int savedErrno = errno;
        cleanupLocked();
        return {false, fmt::format("Failed to create wake eventfd: {}", std::strerror(savedErrno))};
    }
    {
        std::lock_guard<std::mutex> wakeLock(wakeMutex);
        wakeEventFd = eventFd;
    }

    v4l2_format capFmt{};
    capFmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    capFmt.fmt.pix_mp.width = static_cast<std::uint32_t>(width);
    capFmt.fmt.pix_mp.height = static_cast<std::uint32_t>(height);
    capFmt.fmt.pix_mp.pixelformat = capturePixFmt;
    capFmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
    capFmt.fmt.pix_mp.num_planes = 1;
    if(xioctl(v4l2Fd, VIDIOC_S_FMT, &capFmt) < 0) {
        const int savedErrno = errno;
        cleanupLocked();
        return {false, fmt::format("VIDIOC_S_FMT(CAPTURE_MPLANE) failed: {}", std::strerror(savedErrno))};
    }

    v4l2_format outFmt{};
    outFmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    outFmt.fmt.pix_mp.width = static_cast<std::uint32_t>(width);
    outFmt.fmt.pix_mp.height = static_cast<std::uint32_t>(height);
    outFmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
    outFmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
    outFmt.fmt.pix_mp.num_planes = 1;
    if(xioctl(v4l2Fd, VIDIOC_S_FMT, &outFmt) < 0) {
        const int savedErrno = errno;
        cleanupLocked();
        return {false, fmt::format("VIDIOC_S_FMT(OUTPUT_MPLANE) failed: {}", std::strerror(savedErrno))};
    }

    v4l2_format gotOutFmt{};
    gotOutFmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    if(xioctl(v4l2Fd, VIDIOC_G_FMT, &gotOutFmt) < 0) {
        const int savedErrno = errno;
        cleanupLocked();
        return {false, fmt::format("VIDIOC_G_FMT(OUTPUT_MPLANE) failed: {}", std::strerror(savedErrno))};
    }

    v4l2_format gotCapFmt{};
    gotCapFmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if(xioctl(v4l2Fd, VIDIOC_G_FMT, &gotCapFmt) < 0) {
        const int savedErrno = errno;
        cleanupLocked();
        return {false, fmt::format("VIDIOC_G_FMT(CAPTURE_MPLANE) failed: {}", std::strerror(savedErrno))};
    }

    const std::uint32_t actualWidth = gotOutFmt.fmt.pix_mp.width;
    const std::uint32_t actualHeight = gotOutFmt.fmt.pix_mp.height;
    const std::uint32_t actualOutFmt = gotOutFmt.fmt.pix_mp.pixelformat;
    const std::uint32_t actualCapFmt = gotCapFmt.fmt.pix_mp.pixelformat;
    if(actualWidth != static_cast<std::uint32_t>(width) || actualHeight != static_cast<std::uint32_t>(height) || actualOutFmt != V4L2_PIX_FMT_NV12
       || actualCapFmt != capturePixFmt) {
        cleanupLocked();
        return {false,
                fmt::format(
                    "V4L2 driver adjusted encoder format unexpectedly ({}x{} out=0x{:x} cap=0x{:x})", actualWidth, actualHeight, actualOutFmt, actualCapFmt)};
    }

    inputSizeImage = gotOutFmt.fmt.pix_mp.plane_fmt[0].sizeimage;
    captureSizeImage = gotCapFmt.fmt.pix_mp.plane_fmt[0].sizeimage;
    if(inputSizeImage == 0U || captureSizeImage == 0U) {
        cleanupLocked();
        return {false, fmt::format("V4L2 returned zero plane sizeimage (in={}, cap={})", inputSizeImage, captureSizeImage)};
    }

    configuredWidth = width;
    configuredHeight = height;
    const std::uint32_t driverStride = gotOutFmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    expectedStride = driverStride > 0U ? driverStride : ((static_cast<std::uint32_t>(width) + 127U) & ~127U);
    expectedScanlines = (static_cast<std::uint32_t>(height) + 31U) & ~31U;
    expectedPlaneStride = static_cast<std::size_t>(expectedStride) * static_cast<std::size_t>(expectedScanlines);

    const double clampedFps = std::clamp(inputPts.getFrameRate(), 1.0, static_cast<double>(std::numeric_limits<std::uint32_t>::max()));
    const std::uint32_t nominalFps = static_cast<std::uint32_t>(std::lround(clampedFps));
    v4l2_streamparm capParm{};
    capParm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    capParm.parm.capture.timeperframe.numerator = 1;
    capParm.parm.capture.timeperframe.denominator = nominalFps;
    if(xioctl(v4l2Fd, VIDIOC_S_PARM, &capParm) < 0 && logger) {
        logger->warn("VideoEncoder: VIDIOC_S_PARM(CAPTURE_MPLANE) fps={} failed: {}", nominalFps, std::strerror(errno));
    }

    const std::uint32_t numBFrames = static_cast<std::uint32_t>(std::max<std::int32_t>(0, props.numBFrames));
    configuredBFrames = numBFrames;
    const std::uint32_t mbPerFrame = ((static_cast<std::uint32_t>(width) + 15U) / 16U) * ((static_cast<std::uint32_t>(height) + 15U) / 16U);
    const std::uint32_t maxTargetMbps = (numBFrames > 0U) ? 1900000U : 4600000U;
    std::uint32_t appliedOpRate = std::max(nominalFps, std::min<std::uint32_t>(480U, maxTargetMbps / std::max<std::uint32_t>(1U, mbPerFrame)));
    auto setOperatingRate = [this](std::uint32_t rate) {
        v4l2_streamparm outParm{};
        outParm.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        outParm.parm.output.timeperframe.numerator = 1;
        outParm.parm.output.timeperframe.denominator = rate;
        return xioctl(v4l2Fd, VIDIOC_S_PARM, &outParm) == 0;
    };
    if(!setOperatingRate(appliedOpRate)) {
        appliedOpRate = std::max(nominalFps, appliedOpRate / 2U);
        if(!setOperatingRate(appliedOpRate)) {
            appliedOpRate = nominalFps;
            if(!setOperatingRate(appliedOpRate) && logger) {
                logger->debug("VideoEncoder: VIDIOC_S_PARM(OUTPUT_MPLANE) opRate={} failed: {}", appliedOpRate, std::strerror(errno));
            }
        }
    }

    auto setCtrlWarn = [this](std::uint32_t id, std::int32_t value, const char* name) {
        if(!setCtrl(v4l2Fd, id, value) && logger) {
            logger->warn("VideoEncoder: V4L2 control {}={} failed: {}", name, value, std::strerror(errno));
        }
    };

    switch(props.profile) {
        case VideoEncoderProperties::Profile::H264_BASELINE:
            setCtrlWarn(V4L2_CID_MPEG_VIDEO_H264_PROFILE, V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE, "H264_PROFILE");
            setCtrlWarn(V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE, V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CAVLC, "H264_ENTROPY_MODE");
            setCtrlWarn(V4L2_CID_MPEG_VIDEO_H264_8X8_TRANSFORM, 0, "H264_8X8_TRANSFORM");
            break;
        case VideoEncoderProperties::Profile::H264_MAIN:
            setCtrlWarn(V4L2_CID_MPEG_VIDEO_H264_PROFILE, V4L2_MPEG_VIDEO_H264_PROFILE_MAIN, "H264_PROFILE");
            setCtrlWarn(V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE, V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC, "H264_ENTROPY_MODE");
            setCtrlWarn(V4L2_CID_MPEG_VIDEO_H264_8X8_TRANSFORM, 0, "H264_8X8_TRANSFORM");
            break;
        case VideoEncoderProperties::Profile::H264_HIGH:
            setCtrlWarn(V4L2_CID_MPEG_VIDEO_H264_PROFILE, V4L2_MPEG_VIDEO_H264_PROFILE_HIGH, "H264_PROFILE");
            setCtrlWarn(V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE, V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC, "H264_ENTROPY_MODE");
            setCtrlWarn(V4L2_CID_MPEG_VIDEO_H264_8X8_TRANSFORM, 1, "H264_8X8_TRANSFORM");
            break;
        case VideoEncoderProperties::Profile::H265_MAIN:
            setCtrlWarn(V4L2_CID_MPEG_VIDEO_HEVC_PROFILE, V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN, "HEVC_PROFILE");
            break;
        default:
            break;
    }

    std::uint32_t bitrate = 0U;
    if(props.bitrate <= 0 && props.maxBitrate <= 0) {
        bitrate = computeAutoBitrate(width, height, nominalFps);
        if(logger) {
            logger->info("VideoEncoder: automatic bitrate set to {} bit/s for {}x{}@{}", bitrate, width, height, nominalFps);
        }
    } else if(props.rateCtrlMode == VideoEncoderProperties::RateControlMode::VBR && props.maxBitrate > 0) {
        bitrate = static_cast<std::uint32_t>(props.maxBitrate);
    } else if(props.bitrate > 0) {
        bitrate = static_cast<std::uint32_t>(props.bitrate);
    } else {
        bitrate = static_cast<std::uint32_t>(props.maxBitrate);
    }
    bitrate = std::clamp(bitrate, MIN_BITRATE, MAX_BITRATE);

    const std::int32_t bitrateMode =
        (props.rateCtrlMode == VideoEncoderProperties::RateControlMode::CBR) ? V4L2_MPEG_VIDEO_BITRATE_MODE_CBR : V4L2_MPEG_VIDEO_BITRATE_MODE_VBR;
    setCtrlWarn(V4L2_CID_MPEG_VIDEO_BITRATE_MODE, bitrateMode, "BITRATE_MODE");
    setCtrlWarn(V4L2_CID_MPEG_VIDEO_BITRATE, static_cast<std::int32_t>(bitrate), "BITRATE");

    if(props.rateCtrlMode == VideoEncoderProperties::RateControlMode::VBR) {
        const std::uint64_t peakCandidate =
            (props.maxBitrate > 0) ? static_cast<std::uint64_t>(props.maxBitrate) : (static_cast<std::uint64_t>(bitrate) * 3ULL / 2ULL);
        const std::uint32_t peakBitrate = static_cast<std::uint32_t>(std::min<std::uint64_t>(MAX_BITRATE, std::max<std::uint64_t>(bitrate, peakCandidate)));
        setCtrlWarn(V4L2_CID_MPEG_VIDEO_BITRATE_PEAK, static_cast<std::int32_t>(peakBitrate), "BITRATE_PEAK");
    }

    if(props.keyframeFrequency > 0) {
        setCtrlWarn(V4L2_CID_MPEG_VIDEO_GOP_SIZE, props.keyframeFrequency - 1, "GOP_SIZE");
    }
    setCtrlWarn(V4L2_CID_MPEG_VIDEO_B_FRAMES, static_cast<std::int32_t>(numBFrames), "B_FRAMES");
    setCtrlWarn(V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR, 1, "PREPEND_SPSPPS_TO_IDR");

    constexpr std::uint32_t V4L2_CID_VIDC_BASE = V4L2_CID_CODEC_BASE + 0x2000U;
    constexpr std::uint32_t V4L2_CID_VIDC_LOW_LATENCY = V4L2_CID_VIDC_BASE + 0x3U;
    constexpr std::uint32_t V4L2_CID_VIDC_PRIORITY = V4L2_CID_VIDC_BASE + 0x2AU;
    if(numBFrames == 0U && bitrate <= 70000000U) {
        (void)setCtrl(v4l2Fd, V4L2_CID_VIDC_LOW_LATENCY, 1);
    }
    (void)setCtrl(v4l2Fd, V4L2_CID_VIDC_PRIORITY, 0);

    v4l2_requestbuffers reqOut{};
    reqOut.count = std::max<std::uint32_t>(BUFFER_COUNT, numBFrames + 4U);
    reqOut.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    reqOut.memory = V4L2_MEMORY_DMABUF;
    if(xioctl(v4l2Fd, VIDIOC_REQBUFS, &reqOut) < 0 || reqOut.count == 0U) {
        const int savedErrno = errno;
        cleanupLocked();
        return {false, fmt::format("VIDIOC_REQBUFS(OUTPUT_MPLANE) failed: {}", std::strerror(savedErrno))};
    }
    outputBufsAllocated = true;
    inputSlots.resize(reqOut.count);

    v4l2_requestbuffers reqCap{};
    reqCap.count = std::max<std::uint32_t>(BUFFER_COUNT, numBFrames + 4U);
    reqCap.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    reqCap.memory = V4L2_MEMORY_DMABUF;
    if(xioctl(v4l2Fd, VIDIOC_REQBUFS, &reqCap) < 0 || reqCap.count == 0U) {
        const int savedErrno = errno;
        cleanupLocked();
        return {false, fmt::format("VIDIOC_REQBUFS(CAPTURE_MPLANE) failed: {}", std::strerror(savedErrno))};
    }
    captureBufsAllocated = true;
    captureSlots.resize(reqCap.count);

    try {
        for(std::uint32_t i = 0; i < reqCap.count; ++i) {
            captureSlots[i].buf = std::make_shared<DmaHeapMemory>(captureSizeImage);
            v4l2_buffer buf{};
            v4l2_plane plane{};
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            buf.memory = V4L2_MEMORY_DMABUF;
            buf.index = i;
            buf.length = 1;
            buf.m.planes = &plane;
            plane.m.fd = captureSlots[i].buf->fd();
            plane.length = captureSizeImage;
            plane.bytesused = 0;
            if(xioctl(v4l2Fd, VIDIOC_QBUF, &buf) < 0) {
                const int savedErrno = errno;
                cleanupLocked();
                return {false, fmt::format("VIDIOC_QBUF(CAPTURE_MPLANE, {}) failed: {}", i, std::strerror(savedErrno))};
            }
        }
    } catch(const std::exception& ex) {
        cleanupLocked();
        return {false, fmt::format("Failed to allocate V4L2 capture DMA buffers: {}", ex.what())};
    }

    v4l2_buf_type outType = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    v4l2_buf_type capType = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    while(true) {
        if(xioctl(v4l2Fd, VIDIOC_STREAMON, &outType) == 0) {
            outputStreaming = true;
            if(xioctl(v4l2Fd, VIDIOC_STREAMON, &capType) == 0) {
                captureStreaming = true;
                break;
            }
            const int capErrno = errno;
            (void)xioctl(v4l2Fd, VIDIOC_STREAMOFF, &outType);
            outputStreaming = false;
            if((capErrno != ENOMEM && capErrno != EINVAL) || appliedOpRate <= nominalFps) {
                cleanupLocked();
                return {false, fmt::format("VIDIOC_STREAMON(CAPTURE_MPLANE) failed: {}", std::strerror(capErrno))};
            }
        } else {
            const int outErrno = errno;
            if((outErrno != ENOMEM && outErrno != EINVAL) || appliedOpRate <= nominalFps) {
                cleanupLocked();
                return {false, fmt::format("VIDIOC_STREAMON(OUTPUT_MPLANE) failed: {}", std::strerror(outErrno))};
            }
        }
        const std::uint32_t nextRate =
            (static_cast<std::uint64_t>(appliedOpRate) > static_cast<std::uint64_t>(nominalFps) * 2ULL) ? (appliedOpRate / 2U) : nominalFps;
        if(nextRate == appliedOpRate) {
            cleanupLocked();
            return {false, "VIDIOC_STREAMON failed after operating-rate backoff"};
        }
        appliedOpRate = nextRate;
        (void)setOperatingRate(appliedOpRate);
    }

    try {
        pollThread = std::thread(&V4l2EncRvc4::pollLoop, this);
    } catch(const std::exception& ex) {
        cleanupLocked();
        return {false, fmt::format("Failed to start V4L2 poll thread: {}", ex.what())};
    }
    configured.store(true, std::memory_order_release);
    return {true, ""};
}

std::tuple<bool, std::string> V4l2EncRvc4::pushFrame(std::shared_ptr<dai::ImgFrame> frame) {
    if(!frame || !frame->data) {
        return {false, "VideoEncoder received an empty frame"};
    }
    if(error.load(std::memory_order_acquire)) {
        return {false, getErrorMsg()};
    }
    if(stopping.load(std::memory_order_acquire)) {
        return {false, "VideoEncoder is stopping"};
    }

    if(!configured.load(std::memory_order_acquire)) {
        std::lock_guard<std::mutex> lock(lifecycleMutex);
        if(stopping.load(std::memory_order_acquire)) {
            return {false, "VideoEncoder is stopping"};
        }
        if(!configured.load(std::memory_order_acquire)) {
            auto [ok, err] = configureLocked(static_cast<int>(frame->getWidth()), static_cast<int>(frame->getHeight()), frame->getType());
            if(!ok) {
                return {false, err};
            }
            if(logger) {
                logger->info("VideoEncoder submitting the first {}x{} frame", frame->getWidth(), frame->getHeight());
            }
        }
    }

    if(frame->getType() != dai::ImgFrame::Type::NV12) {
        return {false, "Unsupported input datatype - VideoEncoder only supports NV12 color format"};
    }
    if(static_cast<int>(frame->getWidth()) != configuredWidth || static_cast<int>(frame->getHeight()) != configuredHeight) {
        return {false,
                fmt::format("VideoEncoder frame size changed from {}x{} to {}x{}", configuredWidth, configuredHeight, frame->getWidth(), frame->getHeight())};
    }

    std::uint32_t slotIdx = 0;
    std::shared_ptr<DmaHeapMemory> stagingBuf;
    {
        std::unique_lock<std::mutex> lock(slotMutex);
        slotCv.wait(lock, [this, &slotIdx]() {
            if(stopping.load(std::memory_order_acquire) || error.load(std::memory_order_acquire)) {
                return true;
            }
            for(std::size_t i = 0; i < inputSlots.size(); ++i) {
                if(!inputSlots[i].inUse) {
                    slotIdx = static_cast<std::uint32_t>(i);
                    return true;
                }
            }
            return false;
        });
        if(stopping.load(std::memory_order_acquire)) {
            return {false, "VideoEncoder is stopping"};
        }
        if(error.load(std::memory_order_acquire)) {
            return {false, getErrorMsg()};
        }
        inputSlots[slotIdx].inUse = true;
        stagingBuf = inputSlots[slotIdx].stagingBuf;
    }

    auto releaseSlot = [this, slotIdx]() {
        std::shared_ptr<dai::ImgFrame> dropped;
        {
            std::lock_guard<std::mutex> lock(slotMutex);
            if(slotIdx < inputSlots.size()) {
                dropped = std::move(inputSlots[slotIdx].pinnedFrame);
                inputSlots[slotIdx].inUse = false;
            }
        }
        slotCv.notify_one();
    };

    int qbufFd = -1;
    const int dmaFd = AcceleratorMemory::dmaBufFd(*frame->data);
    const bool zeroCopy = (dmaFd >= 0) && (frame->data->getOffset() == 0U) && (static_cast<std::uint32_t>(frame->getStride()) == expectedStride)
                          && (static_cast<std::size_t>(frame->getPlaneStride()) == expectedPlaneStride) && (frame->data->getMaxSize() >= inputSizeImage);

    if(zeroCopy) {
        {
            std::lock_guard<std::mutex> lock(slotMutex);
            if(stopping.load(std::memory_order_acquire) || slotIdx >= inputSlots.size()) {
                return {false, "VideoEncoder is stopping"};
            }
            inputSlots[slotIdx].pinnedFrame = frame;
        }
        qbufFd = dmaFd;
    } else {
        if(!stagingBuf) {
            try {
                stagingBuf = std::make_shared<DmaHeapMemory>(inputSizeImage);
            } catch(const std::exception& ex) {
                releaseSlot();
                return {false, fmt::format("Failed to allocate V4L2 staging DMA buffer: {}", ex.what())};
            }
            std::lock_guard<std::mutex> lock(slotMutex);
            if(stopping.load(std::memory_order_acquire) || slotIdx >= inputSlots.size()) {
                return {false, "VideoEncoder is stopping"};
            }
            inputSlots[slotIdx].stagingBuf = stagingBuf;
        }

        const auto rawSpan = [&frame]() -> span<const std::uint8_t> {
            if(const auto* offsetMem = dynamic_cast<const OffsetMemory*>(frame->data.get()); offsetMem != nullptr) {
                return offsetMem->getOffsetData();
            }
            return frame->data->getData();
        }();
        const std::uint8_t* srcPtr = rawSpan.data();
        const std::size_t srcSize = rawSpan.size();
        std::uint8_t* dstPtr = stagingBuf->getData().data();

        const std::uint32_t width = static_cast<std::uint32_t>(configuredWidth);
        const std::uint32_t height = static_cast<std::uint32_t>(configuredHeight);
        const std::uint32_t uvHeight = height / 2U;
        const std::size_t srcStride = frame->getStride() > 0U ? static_cast<std::size_t>(frame->getStride()) : static_cast<std::size_t>(width);
        const std::size_t srcPlaneStride =
            frame->getPlaneStride() > 0U ? static_cast<std::size_t>(frame->getPlaneStride()) : (srcStride * static_cast<std::size_t>(height));

        const std::size_t requiredSrcY = height > 0U ? static_cast<std::size_t>(height - 1U) * srcStride + width : 0U;
        const std::size_t requiredDstY = height > 0U ? static_cast<std::size_t>(height - 1U) * expectedStride + width : 0U;
        const std::size_t requiredSrcUv = uvHeight > 0U ? srcPlaneStride + static_cast<std::size_t>(uvHeight - 1U) * srcStride + width : 0U;
        const std::size_t requiredDstUv = uvHeight > 0U ? expectedPlaneStride + static_cast<std::size_t>(uvHeight - 1U) * expectedStride + width : 0U;

        if(srcPtr == nullptr || srcSize < requiredSrcY || srcSize < requiredSrcUv || inputSizeImage < requiredDstY || inputSizeImage < requiredDstUv) {
            releaseSlot();
            return {false,
                    fmt::format("VideoEncoder NV12 buffer size mismatch: srcSize={}, inputSizeImage={}, stride={}, planeStride={}",
                                srcSize,
                                inputSizeImage,
                                srcStride,
                                srcPlaneStride)};
        }

        const DmaBufSyncGuard srcReadSync(getReadableDmaBufFd(frame->data), DMA_BUF_SYNC_READ);
        if(!srcReadSync.ok()) {
            releaseSlot();
            return {false, "Failed to sync V4L2 input DMA buffer for CPU read"};
        }
        const DmaBufSyncGuard dstWriteSync(stagingBuf->fd(), DMA_BUF_SYNC_WRITE);
        if(!dstWriteSync.ok()) {
            releaseSlot();
            return {false, "Failed to sync V4L2 staging DMA buffer for CPU write"};
        }
        const std::size_t contiguousYBytes = static_cast<std::size_t>(height) * expectedStride;
        if(srcStride == expectedStride && srcSize >= contiguousYBytes && inputSizeImage >= contiguousYBytes) {
            std::memcpy(dstPtr, srcPtr, contiguousYBytes);
        } else {
            for(std::uint32_t y = 0; y < height; ++y) {
                std::memcpy(dstPtr + static_cast<std::size_t>(y) * expectedStride, srcPtr + static_cast<std::size_t>(y) * srcStride, width);
            }
        }

        const std::uint8_t* srcUv = srcPtr + srcPlaneStride;
        std::uint8_t* dstUv = dstPtr + expectedPlaneStride;
        const std::size_t contiguousUvBytes = static_cast<std::size_t>(uvHeight) * expectedStride;
        if(srcStride == expectedStride && srcSize >= srcPlaneStride + contiguousUvBytes && inputSizeImage >= expectedPlaneStride + contiguousUvBytes) {
            std::memcpy(dstUv, srcUv, contiguousUvBytes);
        } else {
            for(std::uint32_t y = 0; y < uvHeight; ++y) {
                std::memcpy(dstUv + static_cast<std::size_t>(y) * expectedStride, srcUv + static_cast<std::size_t>(y) * srcStride, width);
            }
        }

        qbufFd = stagingBuf->fd();
    }

    const std::uint64_t ptsUs = inputPts.next(*frame) / 1000ULL;
    PendingMeta meta;
    meta.ptsUs = ptsUs;
    meta.frameMeta.setMetadata(*frame);
    meta.submitTs = std::chrono::steady_clock::now();

    {
        std::lock_guard<std::mutex> lock(lifecycleMutex);
        if(stopping.load(std::memory_order_acquire) || v4l2Fd < 0) {
            releaseSlot();
            return {false, "VideoEncoder is stopping"};
        }

        if(encoderStarted.load(std::memory_order_acquire) && keyframeRequested.exchange(false, std::memory_order_acq_rel)) {
            if(!setCtrl(v4l2Fd, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 1) && logger) {
                logger->warn("VideoEncoder: V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME failed: {}", std::strerror(errno));
            }
        }

        {
            std::lock_guard<std::mutex> metaLock(metaMutex);
            const std::size_t maxPending = inputSlots.size() + static_cast<std::size_t>(configuredBFrames) + 8U;
            while(pendingMeta.size() >= maxPending) {
                pendingMeta.pop_front();
            }
            pendingMeta.push_back(std::move(meta));
        }

        v4l2_buffer buf{};
        v4l2_plane plane{};
        buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        buf.memory = V4L2_MEMORY_DMABUF;
        buf.index = slotIdx;
        buf.length = 1;
        buf.m.planes = &plane;
        buf.timestamp.tv_sec = static_cast<time_t>(ptsUs / 1000000ULL);
        buf.timestamp.tv_usec = static_cast<suseconds_t>(ptsUs % 1000000ULL);
        plane.m.fd = qbufFd;
        plane.length = inputSizeImage;
        plane.bytesused = inputSizeImage;

        const std::uint32_t prevInFlight = inFlightInputs.fetch_add(1, std::memory_order_acq_rel);
        if(xioctl(v4l2Fd, VIDIOC_QBUF, &buf) < 0) {
            const int savedErrno = errno;
            inFlightInputs.fetch_sub(1, std::memory_order_acq_rel);
            {
                std::lock_guard<std::mutex> metaLock(metaMutex);
                if(!pendingMeta.empty() && pendingMeta.back().ptsUs == ptsUs) {
                    pendingMeta.pop_back();
                }
            }
            releaseSlot();
            return {false, fmt::format("VIDIOC_QBUF(OUTPUT_MPLANE) failed: {}", std::strerror(savedErrno))};
        }

        if(prevInFlight >= 1U) {
            signalWake();
        }
    }

    return {true, ""};
}

void V4l2EncRvc4::requestKeyframe() {
    keyframeRequested.store(true, std::memory_order_release);
    if(logger) {
        logger->debug("VideoEncoder queued an IDR request");
    }
}

void V4l2EncRvc4::requestStop() {
    stopping.store(true, std::memory_order_release);
    { std::lock_guard<std::mutex> lock(slotMutex); }
    slotCv.notify_all();
    signalWake();
}

void V4l2EncRvc4::stop() {
    requestStop();
    std::lock_guard<std::mutex> lock(lifecycleMutex);
    signalWake();
    if(pollThread.joinable()) {
        pollThread.join();
    }
    cleanupLocked();
}

void V4l2EncRvc4::cleanupLocked() noexcept {
    if(v4l2Fd >= 0) {
        if(outputStreaming) {
            v4l2_buf_type outType = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
            (void)xioctl(v4l2Fd, VIDIOC_STREAMOFF, &outType);
            outputStreaming = false;
        }
        if(captureStreaming) {
            v4l2_buf_type capType = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            (void)xioctl(v4l2Fd, VIDIOC_STREAMOFF, &capType);
            captureStreaming = false;
        }
        if(outputBufsAllocated) {
            v4l2_requestbuffers reqOut{};
            reqOut.count = 0;
            reqOut.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
            reqOut.memory = V4L2_MEMORY_DMABUF;
            (void)xioctl(v4l2Fd, VIDIOC_REQBUFS, &reqOut);
            outputBufsAllocated = false;
        }
        if(captureBufsAllocated) {
            v4l2_requestbuffers reqCap{};
            reqCap.count = 0;
            reqCap.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            reqCap.memory = V4L2_MEMORY_DMABUF;
            (void)xioctl(v4l2Fd, VIDIOC_REQBUFS, &reqCap);
            captureBufsAllocated = false;
        }
        close(v4l2Fd);
        v4l2Fd = -1;
    }

    {
        std::lock_guard<std::mutex> wakeLock(wakeMutex);
        if(wakeEventFd >= 0) {
            close(wakeEventFd);
            wakeEventFd = -1;
        }
    }

    {
        std::lock_guard<std::mutex> lock(slotMutex);
        inputSlots.clear();
    }
    captureSlots.clear();
    {
        std::lock_guard<std::mutex> lock(metaMutex);
        pendingMeta.clear();
    }

    inFlightInputs.store(0, std::memory_order_release);
    configured.store(false, std::memory_order_release);
}

void V4l2EncRvc4::pollLoop() {
    std::vector<std::uint8_t> pendingCodecConfig;
    std::vector<std::uint8_t> combinedBuf;

    while(!stopping.load(std::memory_order_acquire)) {
        pollfd fds[2]{};
        fds[0].fd = v4l2Fd;
        fds[0].events = static_cast<short>(POLLIN | POLLERR | (inFlightInputs.load(std::memory_order_acquire) >= 2U ? POLLOUT : 0));
        fds[1].fd = wakeEventFd;
        fds[1].events = POLLIN;

        const int ret = poll(fds, 2, -1);
        if(ret < 0) {
            if(errno == EINTR) {
                continue;
            }
            setError(fmt::format("VideoEncoder poll() failed: {}", std::strerror(errno)));
            break;
        }

        if((fds[1].revents & POLLIN) != 0) {
            std::uint64_t val = 0;
            while(read(wakeEventFd, &val, sizeof(val)) > 0) {
            }
        }

        if(stopping.load(std::memory_order_acquire)) {
            break;
        }

        const bool dequeuedOut = drainOutput();
        const bool dequeuedCap = drainCapture(pendingCodecConfig, combinedBuf);
        if(error.load(std::memory_order_acquire)) {
            break;
        }
        if((fds[0].revents & (POLLERR | POLLNVAL | POLLHUP)) != 0 && !dequeuedOut && !dequeuedCap) {
            setError(fmt::format("VideoEncoder V4L2 poll reported device error (revents=0x{:x})", fds[0].revents));
            break;
        }
    }
}

bool V4l2EncRvc4::drainOutput() {
    bool dequeuedAny = false;
    while(true) {
        v4l2_buffer buf{};
        v4l2_plane plane{};
        buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        buf.memory = V4L2_MEMORY_DMABUF;
        buf.length = 1;
        buf.m.planes = &plane;
        if(xioctl(v4l2Fd, VIDIOC_DQBUF, &buf) < 0) {
            if(errno == EAGAIN) {
                break;
            }
            if(!stopping.load(std::memory_order_acquire)) {
                setError(fmt::format("VIDIOC_DQBUF(OUTPUT_MPLANE) failed: {}", std::strerror(errno)));
            }
            break;
        }
        dequeuedAny = true;
        if(buf.index < inputSlots.size()) {
            std::shared_ptr<dai::ImgFrame> releasedFrame;
            {
                std::lock_guard<std::mutex> lock(slotMutex);
                releasedFrame = std::move(inputSlots[buf.index].pinnedFrame);
                inputSlots[buf.index].inUse = false;
            }
            inFlightInputs.fetch_sub(1, std::memory_order_acq_rel);
            slotCv.notify_one();
        }
    }
    return dequeuedAny;
}

bool V4l2EncRvc4::drainCapture(std::vector<std::uint8_t>& pendingCodecConfig, std::vector<std::uint8_t>& combinedBuf) {
    bool dequeuedAny = false;
    while(!stopping.load(std::memory_order_acquire)) {
        v4l2_buffer buf{};
        v4l2_plane plane{};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory = V4L2_MEMORY_DMABUF;
        buf.length = 1;
        buf.m.planes = &plane;
        if(xioctl(v4l2Fd, VIDIOC_DQBUF, &buf) < 0) {
            if(errno == EAGAIN) {
                break;
            }
            if(!stopping.load(std::memory_order_acquire)) {
                setError(fmt::format("VIDIOC_DQBUF(CAPTURE_MPLANE) failed: {}", std::strerror(errno)));
            }
            break;
        }
        dequeuedAny = true;

        const std::uint32_t idx = buf.index;
        if(idx < captureSlots.size() && plane.bytesused > plane.data_offset) {
            const auto& slotBuf = captureSlots[idx].buf;
            const std::size_t dataOffset = static_cast<std::size_t>(plane.data_offset);
            const std::size_t bytesUsed = static_cast<std::size_t>(plane.bytesused);
            const std::size_t maxSize = slotBuf->getMaxSize();
            if(bytesUsed <= maxSize) {
                const DmaBufSyncGuard captureReadSync(slotBuf->fd(), DMA_BUF_SYNC_READ);
                if(!captureReadSync.ok()) {
                    setError("Failed to sync V4L2 capture DMA buffer for CPU read");
                } else {
                    const std::uint8_t* ptr = slotBuf->getData().data() + dataOffset;
                    const std::size_t len = bytesUsed - dataOffset;
                    constexpr std::uint32_t V4L2_BUF_FLAG_CODEC_CONFIG = 0x01000000U;
                    constexpr std::uint32_t FRAME_TYPE_FLAGS = V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME | V4L2_BUF_FLAG_BFRAME;
                    const bool isCodecConfigOnly = ((buf.flags & V4L2_BUF_FLAG_CODEC_CONFIG) != 0U) && ((buf.flags & FRAME_TYPE_FLAGS) == 0U);
                    if(isCodecConfigOnly) {
                        pendingCodecConfig.insert(pendingCodecConfig.end(), ptr, ptr + len);
                    } else {
                        const std::uint64_t ptsUs =
                            (buf.timestamp.tv_sec >= 0 && buf.timestamp.tv_usec >= 0)
                                ? (static_cast<std::uint64_t>(buf.timestamp.tv_sec) * 1000000ULL + static_cast<std::uint64_t>(buf.timestamp.tv_usec))
                                : 0ULL;
                        PendingMeta meta = popPendingMeta(ptsUs);
                        encoderStarted.store(true, std::memory_order_release);

                        const std::uint8_t* emitPtr = ptr;
                        std::size_t emitLen = len;
                        if(!pendingCodecConfig.empty()) {
                            combinedBuf.clear();
                            combinedBuf.reserve(pendingCodecConfig.size() + len);
                            combinedBuf.insert(combinedBuf.end(), pendingCodecConfig.begin(), pendingCodecConfig.end());
                            combinedBuf.insert(combinedBuf.end(), ptr, ptr + len);
                            pendingCodecConfig.clear();
                            emitPtr = combinedBuf.data();
                            emitLen = combinedBuf.size();
                        }

                        if(frameCallback) {
                            try {
                                frameCallback(meta, emitPtr, emitLen, buf.flags);
                            } catch(const dai::MessageQueue::QueueException& exception) {
                                if(logger) {
                                    logger->debug("VideoEncoder output queue is closed, dropping encoded frame: {}", exception.what());
                                }
                            } catch(const std::exception& exception) {
                                if(logger) {
                                    logger->error("Exception in VideoEncoder encoded-frame callback: {}", exception.what());
                                }
                            } catch(...) {
                                if(logger) {
                                    logger->error("Unknown exception in VideoEncoder encoded-frame callback");
                                }
                            }
                        }
                    }
                }
            } else if(logger) {
                logger->error("VideoEncoder capture buffer overflow: bytesused={} > maxSize={}", bytesUsed, maxSize);
            }
        }

        if(!stopping.load(std::memory_order_acquire) && idx < captureSlots.size()) {
            v4l2_buffer qbuf{};
            v4l2_plane qplane{};
            qbuf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            qbuf.memory = V4L2_MEMORY_DMABUF;
            qbuf.index = idx;
            qbuf.length = 1;
            qbuf.m.planes = &qplane;
            qplane.m.fd = captureSlots[idx].buf->fd();
            qplane.length = captureSizeImage;
            qplane.bytesused = 0;
            if(xioctl(v4l2Fd, VIDIOC_QBUF, &qbuf) < 0 && !stopping.load(std::memory_order_acquire)) {
                setError(fmt::format("VIDIOC_QBUF(CAPTURE_MPLANE) failed: {}", std::strerror(errno)));
                break;
            }
        }
    }
    return dequeuedAny;
}

V4l2EncRvc4::PendingMeta V4l2EncRvc4::popPendingMeta(std::uint64_t ptsUs) {
    std::lock_guard<std::mutex> lock(metaMutex);
    if(pendingMeta.empty()) {
        if(logger) {
            logger->warn("VideoEncoder: no pending frame metadata for pts={}us", ptsUs);
        }
        return PendingMeta{};
    }
    for(auto it = pendingMeta.begin(); it != pendingMeta.end(); ++it) {
        if(it->ptsUs == ptsUs) {
            PendingMeta matched = std::move(*it);
            if(configuredBFrames == 0U) {
                pendingMeta.erase(pendingMeta.begin(), std::next(it));
            } else {
                pendingMeta.erase(it);
            }
            return matched;
        }
    }
    PendingMeta front = std::move(pendingMeta.front());
    pendingMeta.pop_front();
    return front;
}

void V4l2EncRvc4::signalWake() noexcept {
    std::lock_guard<std::mutex> wakeLock(wakeMutex);
    if(wakeEventFd >= 0) {
        const std::uint64_t one = 1;
        const ssize_t written = write(wakeEventFd, &one, sizeof(one));
        (void)written;
    }
}

void V4l2EncRvc4::setError(std::string msg) {
    if(logger) {
        logger->error("{}", msg);
    }
    {
        std::lock_guard<std::mutex> lock(errorMutex);
        if(errorMsg.empty()) {
            errorMsg = std::move(msg);
        }
    }
    error.store(true, std::memory_order_release);
    { std::lock_guard<std::mutex> lock(slotMutex); }
    slotCv.notify_all();
}

std::string V4l2EncRvc4::getErrorMsg() const {
    std::lock_guard<std::mutex> lock(errorMutex);
    return errorMsg;
}

}  // namespace gate
}  // namespace dai
