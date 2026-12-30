#include "TurboJpegEncRvc4.hpp"

#include <pthread.h>
#include <setjmp.h>
#include <spdlog/fmt/fmt.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <utility>

#if defined(__ARM_NEON) || defined(__aarch64__)
    #include <arm_neon.h>
#endif

#include <jerror.h>
#include <jpeglib.h>

#include <magic_enum/magic_enum.hpp>

#include "utilities/DmaBufSyncGuard.hpp"

namespace dai {
namespace gate {

namespace {

constexpr int ROWS_PER_STRIP = 32;
constexpr int MCU_ROWS_PER_STRIP = ROWS_PER_STRIP / 16;
constexpr int MAX_WORKER_THREADS = 6;
constexpr std::size_t INITIAL_STRIP_BUFFER_BYTES = 32768U;
constexpr int MAX_JPEG_DIMENSION = 65535;

struct JpegErrorMgr {
    jpeg_error_mgr pub{};
    jmp_buf setjmpBuffer{};
    char message[JMSG_LENGTH_MAX]{};
};

struct VectorDestinationMgr {
    jpeg_destination_mgr pub{};
    std::vector<std::uint8_t>* output{nullptr};
    std::size_t initialCapacity{INITIAL_STRIP_BUFFER_BYTES};
};

void jpegErrorExit(j_common_ptr cinfo) {
    auto* err = reinterpret_cast<JpegErrorMgr*>(cinfo->err);
    (*cinfo->err->format_message)(cinfo, err->message);
    longjmp(err->setjmpBuffer, 1);
}

void jpegIgnoreMessage(j_common_ptr) {}

void initVectorDestination(j_compress_ptr cinfo) noexcept {
    auto* dest = reinterpret_cast<VectorDestinationMgr*>(cinfo->dest);
    bool oom = false;
    try {
        if(dest->output->size() < dest->initialCapacity) {
            dest->output->resize(dest->initialCapacity);
        }
    } catch(...) {
        oom = true;
    }
    if(oom) {
        ERREXIT(cinfo, JERR_OUT_OF_MEMORY);
    }
    dest->pub.next_output_byte = dest->output->data();
    dest->pub.free_in_buffer = dest->output->size();
}

boolean emptyVectorOutputBuffer(j_compress_ptr cinfo) noexcept {
    auto* dest = reinterpret_cast<VectorDestinationMgr*>(cinfo->dest);
    const std::size_t oldSize = dest->output->size();
    const std::size_t growth = oldSize > 0U ? oldSize : dest->initialCapacity;
    bool oom = false;
    try {
        dest->output->resize(oldSize + growth);
    } catch(...) {
        oom = true;
    }
    if(oom) {
        ERREXIT(cinfo, JERR_OUT_OF_MEMORY);
    }
    dest->pub.next_output_byte = dest->output->data() + oldSize;
    dest->pub.free_in_buffer = growth;
    return TRUE;
}

void termVectorDestination(j_compress_ptr cinfo) {
    auto* dest = reinterpret_cast<VectorDestinationMgr*>(cinfo->dest);
    dest->output->resize(dest->output->size() - dest->pub.free_in_buffer);
}

void deinterleaveUvRow(const std::uint8_t* __restrict uv, std::uint8_t* __restrict uOut, std::uint8_t* __restrict vOut, int uvWidth, int uvPadWidth) {
    int x = 0;
#if defined(__ARM_NEON) || defined(__aarch64__)
    for(; x + 16 <= uvWidth; x += 16) {
        const uint8x16x2_t pair = vld2q_u8(uv + static_cast<std::size_t>(x) * 2U);
        vst1q_u8(uOut + x, pair.val[0]);
        vst1q_u8(vOut + x, pair.val[1]);
    }
#endif
    for(; x < uvWidth; ++x) {
        uOut[x] = uv[static_cast<std::size_t>(x) * 2U];
        vOut[x] = uv[static_cast<std::size_t>(x) * 2U + 1U];
    }
    if(uvWidth > 0 && uvWidth < uvPadWidth) {
        std::memset(uOut + uvWidth, uOut[uvWidth - 1], static_cast<std::size_t>(uvPadWidth - uvWidth));
        std::memset(vOut + uvWidth, vOut[uvWidth - 1], static_cast<std::size_t>(uvPadWidth - uvWidth));
    }
}

bool findScanBounds(const std::uint8_t* data, std::size_t len, std::size_t& ecsStart, std::size_t& ecsEnd) {
    if(len < 4U || data[0] != 0xFFU || data[1] != 0xD8U) {
        return false;
    }
    std::size_t i = 2U;
    while(i + 2U <= len) {
        if(data[i] != 0xFFU) {
            return false;
        }
        while(i < len && data[i] == 0xFFU) {
            ++i;
        }
        if(i >= len) {
            return false;
        }
        const std::uint8_t marker = data[i++];
        if(marker == 0xDAU) {
            if(i + 2U > len) {
                return false;
            }
            const std::uint16_t segLen = static_cast<std::uint16_t>((static_cast<std::uint16_t>(data[i]) << 8U) | data[i + 1U]);
            if(segLen < 2U) {
                return false;
            }
            ecsStart = i + segLen;
            if(ecsStart > len || len < 2U || data[len - 2U] != 0xFFU || data[len - 1U] != 0xD9U) {
                return false;
            }
            ecsEnd = len - 2U;
            return ecsStart <= ecsEnd;
        }
        if(marker == 0xD9U || marker == 0x01U || (marker >= 0xD0U && marker <= 0xD7U)) {
            continue;
        }
        if(i + 2U > len) {
            return false;
        }
        const std::uint16_t segLen = static_cast<std::uint16_t>((static_cast<std::uint16_t>(data[i]) << 8U) | data[i + 1U]);
        if(segLen < 2U || i + segLen > len) {
            return false;
        }
        i += segLen;
    }
    return false;
}

bool pinCurrentThreadToCpu(int cpuId) {
    if(cpuId < 0 || cpuId >= CPU_SETSIZE) {
        return false;
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpuId, &set);
    return pthread_setaffinity_np(pthread_self(), sizeof(set), &set) == 0;
}

}  // namespace

struct TurboJpegEncRvc4::WorkerState {
    jpeg_compress_struct cinfo{};
    JpegErrorMgr jerr{};
    VectorDestinationMgr dest{};
    std::vector<std::uint8_t> yBuf;
    std::vector<std::uint8_t> uBuf;
    std::vector<std::uint8_t> vBuf;
    int lastQuality{-1};
    bool compressInitialized{false};
    std::string errorMsg;

    WorkerState() {
        cinfo.err = jpeg_std_error(&jerr.pub);
        jerr.pub.error_exit = &jpegErrorExit;
        jerr.pub.output_message = &jpegIgnoreMessage;
        jerr.message[0] = '\0';
        if(setjmp(jerr.setjmpBuffer) != 0) {
            throw std::runtime_error(jerr.message[0] != '\0' ? jerr.message : "jpeg_create_compress failed");
        }
        jpeg_create_compress(&cinfo);
        compressInitialized = true;
        dest.pub.init_destination = &initVectorDestination;
        dest.pub.empty_output_buffer = &emptyVectorOutputBuffer;
        dest.pub.term_destination = &termVectorDestination;
        dest.initialCapacity = INITIAL_STRIP_BUFFER_BYTES;
        cinfo.dest = reinterpret_cast<jpeg_destination_mgr*>(&dest);
    }

    ~WorkerState() {
        if(compressInitialized) {
            jpeg_destroy_compress(&cinfo);
            compressInitialized = false;
        }
    }

    WorkerState(const WorkerState&) = delete;
    WorkerState& operator=(const WorkerState&) = delete;
};

TurboJpegEncRvc4::CoreSelection TurboJpegEncRvc4::selectCores() {
    cpu_set_t allowed{};
    CPU_ZERO(&allowed);
    const bool hasAffinity = (sched_getaffinity(0, sizeof(allowed), &allowed) == 0);

    struct CpuInfo {
        int id{0};
        std::uint64_t maxFreqKHz{0};
    };

    std::vector<CpuInfo> cpus;
    const int hwThreads = static_cast<int>(std::thread::hardware_concurrency());
    const int scanLimit = std::min(CPU_SETSIZE, std::max(hwThreads, 16));
    for(int cpu = 0; cpu < scanLimit; ++cpu) {
        if(hasAffinity && !CPU_ISSET(cpu, &allowed)) {
            continue;
        }
        std::uint64_t maxFreq = 0;
        std::ifstream freqFile(fmt::format("/sys/devices/system/cpu/cpu{}/cpufreq/cpuinfo_max_freq", cpu));
        if(freqFile.is_open()) {
            freqFile >> maxFreq;
        }
        if(hasAffinity || cpu < hwThreads) {
            cpus.push_back({cpu, maxFreq});
        }
    }

    CoreSelection selection;
    if(cpus.empty()) {
        return selection;
    }

    std::sort(cpus.begin(), cpus.end(), [](const CpuInfo& a, const CpuInfo& b) {
        if(a.maxFreqKHz != b.maxFreqKHz) {
            return a.maxFreqKHz > b.maxFreqKHz;
        }
        return a.id > b.id;
    });

    const std::uint64_t minFreq = cpus.back().maxFreqKHz;
    const std::uint64_t maxFreq = cpus.front().maxFreqKHz;
    std::size_t bigCount = 0;
    for(const auto& cpu : cpus) {
        selection.cores.push_back(cpu.id);
        if(maxFreq == minFreq || cpu.maxFreqKHz > minFreq) {
            ++bigCount;
        }
        if(static_cast<int>(selection.cores.size()) >= MAX_WORKER_THREADS) {
            break;
        }
    }
    selection.bigCoreCount = std::max<std::size_t>(1U, bigCount);
    return selection;
}

TurboJpegEncRvc4::TurboJpegEncRvc4(std::shared_ptr<spdlog::async_logger> logger) : logger(std::move(logger)) {
    const CoreSelection selection = selectCores();
    const std::vector<int>& cores = selection.cores;
    bigCoreCount = selection.bigCoreCount;
    const std::size_t threadCount = std::max<std::size_t>(1U, cores.size());
    for(std::size_t i = 0; i < threadCount; ++i) {
        workers.emplace_back();
    }

    if(!cores.empty()) {
        ownerThread = pthread_self();
        CPU_ZERO(&originalCallerAffinity);
        if(pthread_getaffinity_np(ownerThread, sizeof(originalCallerAffinity), &originalCallerAffinity) == 0) {
            savedCallerAffinity = true;
        }
        (void)pinCurrentThreadToCpu(cores[0]);
    }

    try {
        threads.reserve(threadCount - 1U);
        for(std::size_t i = 1U; i < threadCount; ++i) {
            const int cpu = (i < cores.size()) ? cores[i] : -1;
            threads.emplace_back([this, i, cpu]() {
                if(cpu >= 0) {
                    (void)pinCurrentThreadToCpu(cpu);
                }
                workerLoop(i);
            });
        }
    } catch(...) {
        stop();
        if(savedCallerAffinity && pthread_equal(pthread_self(), ownerThread) != 0) {
            (void)pthread_setaffinity_np(ownerThread, sizeof(originalCallerAffinity), &originalCallerAffinity);
            savedCallerAffinity = false;
        }
        throw;
    }

    if(this->logger) {
        this->logger->info("VideoEncoder JPEG_TURBO initialized with {} worker threads ({} big cores)", threadCount, bigCoreCount);
    }
}

TurboJpegEncRvc4::~TurboJpegEncRvc4() {
    stop();
    if(savedCallerAffinity && pthread_equal(pthread_self(), ownerThread) != 0) {
        (void)pthread_setaffinity_np(ownerThread, sizeof(originalCallerAffinity), &originalCallerAffinity);
        savedCallerAffinity = false;
    }
}

void TurboJpegEncRvc4::requestStop() {
    stopping.store(true, std::memory_order_release);
}

void TurboJpegEncRvc4::stop() {
    stopping.store(true, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(mutex);
        shutdownWorkers = true;
    }
    workCv.notify_all();
    doneCv.notify_all();
    for(auto& thread : threads) {
        if(thread.joinable()) {
            thread.join();
        }
    }
    threads.clear();
}

void TurboJpegEncRvc4::workerLoop(std::size_t workerIndex) {
    std::uint64_t seenGeneration = 0;
    while(true) {
        {
            std::unique_lock<std::mutex> lock(mutex);
            workCv.wait(lock, [this, seenGeneration]() { return shutdownWorkers || jobGeneration != seenGeneration; });
            if(shutdownWorkers) {
                if(jobGeneration != seenGeneration && remainingWorkers > 0U) {
                    --remainingWorkers;
                    if(remainingWorkers == 0U) {
                        doneCv.notify_one();
                    }
                }
                return;
            }
            seenGeneration = jobGeneration;
        }

        processStrips(workerIndex);

        bool lastFinished = false;
        {
            std::lock_guard<std::mutex> lock(mutex);
            if(remainingWorkers > 0U) {
                --remainingWorkers;
            }
            lastFinished = (remainingWorkers == 0U);
        }
        if(lastFinished) {
            doneCv.notify_one();
        }
    }
}

bool TurboJpegEncRvc4::encodeStrip(WorkerState& worker, const FrameJob& job, int stripIndex, StripBuffer& outStrip) {
    const int startRow = stripIndex * ROWS_PER_STRIP;
    const int stripRows = std::min(ROWS_PER_STRIP, job.height - startRow);
    const int yPadWidth = (job.width + 15) & ~15;
    const int uvWidth = (job.width + 1) / 2;
    const int uvPadWidth = (uvWidth + 15) & ~15;
    const std::size_t stride = job.stride;

    const bool directYRowAccess = (job.width == yPadWidth) && (stride >= static_cast<std::size_t>(yPadWidth))
                                  && (static_cast<std::size_t>(startRow + stripRows - 1) * stride + static_cast<std::size_t>(yPadWidth) <= job.yAvailableBytes);

    if(!directYRowAccess) {
        const std::size_t requiredYBuf = 16U * static_cast<std::size_t>(yPadWidth);
        if(worker.yBuf.size() < requiredYBuf) {
            worker.yBuf.resize(requiredYBuf);
        }
    }
    const std::size_t requiredUvBuf = 8U * static_cast<std::size_t>(uvPadWidth);
    if(worker.uBuf.size() < requiredUvBuf) {
        worker.uBuf.resize(requiredUvBuf);
        worker.vBuf.resize(requiredUvBuf);
    }

    outStrip.bytes.clear();
    outStrip.ecsOffset = 0;
    outStrip.ecsLength = 0;
    worker.dest.output = &outStrip.bytes;
    worker.jerr.message[0] = '\0';

    if(setjmp(worker.jerr.setjmpBuffer) != 0) {
        jpeg_abort_compress(&worker.cinfo);
        worker.errorMsg = worker.jerr.message[0] != '\0' ? worker.jerr.message : "libjpeg compression failed";
        return false;
    }

    auto& cinfo = worker.cinfo;
    if(worker.lastQuality != job.quality) {
        cinfo.input_components = 3;
        cinfo.in_color_space = JCS_YCbCr;
        jpeg_set_defaults(&cinfo);
        jpeg_set_quality(&cinfo, job.quality, TRUE);
        cinfo.raw_data_in = TRUE;
        cinfo.dct_method = JDCT_ISLOW;
        cinfo.comp_info[0].h_samp_factor = 2;
        cinfo.comp_info[0].v_samp_factor = 2;
        cinfo.comp_info[1].h_samp_factor = 1;
        cinfo.comp_info[1].v_samp_factor = 1;
        cinfo.comp_info[2].h_samp_factor = 1;
        cinfo.comp_info[2].v_samp_factor = 1;
        worker.lastQuality = job.quality;
    }

    cinfo.image_width = static_cast<JDIMENSION>(job.width);
    cinfo.image_height = static_cast<JDIMENSION>(stripRows);
    jpeg_start_compress(&cinfo, stripIndex == 0 ? TRUE : FALSE);

    JSAMPROW yRows[16];
    JSAMPROW uRows[8];
    JSAMPROW vRows[8];
    JSAMPARRAY planes[3] = {yRows, uRows, vRows};

    for(int r = 0; r < stripRows; r += 16) {
        for(int i = 0; i < 16; ++i) {
            const int localRow = std::min(r + i, stripRows - 1);
            const std::uint8_t* srcRow = job.yPlane + static_cast<std::size_t>(startRow + localRow) * stride;
            if(directYRowAccess) {
                yRows[i] = const_cast<JSAMPROW>(srcRow);
            } else {
                std::uint8_t* dstRow = worker.yBuf.data() + static_cast<std::size_t>(i) * static_cast<std::size_t>(yPadWidth);
                std::memcpy(dstRow, srcRow, static_cast<std::size_t>(job.width));
                if(job.width < yPadWidth) {
                    std::memset(dstRow + job.width, dstRow[job.width - 1], static_cast<std::size_t>(yPadWidth - job.width));
                }
                yRows[i] = dstRow;
            }
        }
        for(int i = 0; i < 8; ++i) {
            const std::size_t uvRow = std::min(static_cast<std::size_t>((startRow / 2) + (r / 2) + i), job.uvHeight - 1U);
            const std::uint8_t* srcUv = job.uvPlane + uvRow * stride;
            std::uint8_t* dstU = worker.uBuf.data() + static_cast<std::size_t>(i) * static_cast<std::size_t>(uvPadWidth);
            std::uint8_t* dstV = worker.vBuf.data() + static_cast<std::size_t>(i) * static_cast<std::size_t>(uvPadWidth);
            deinterleaveUvRow(srcUv, dstU, dstV, uvWidth, uvPadWidth);
            uRows[i] = dstU;
            vRows[i] = dstV;
        }
        jpeg_write_raw_data(&cinfo, planes, 16);
    }

    jpeg_finish_compress(&cinfo);

    std::size_t ecsEnd = 0;
    if(!findScanBounds(outStrip.bytes.data(), outStrip.bytes.size(), outStrip.ecsOffset, ecsEnd)) {
        worker.errorMsg = "Failed to locate JPEG scan payload in encoded strip";
        return false;
    }
    outStrip.ecsLength = ecsEnd - outStrip.ecsOffset;
    return true;
}

void TurboJpegEncRvc4::processStrips(std::size_t workerIndex) {
    WorkerState& worker = workers[workerIndex];
    worker.errorMsg.clear();

    const bool isLittleCore = (workerIndex >= bigCoreCount);
    const int stripLimit = isLittleCore ? std::max(0, currentJob.numStrips - static_cast<int>(bigCoreCount) * 2) : currentJob.numStrips;

    while(!stopping.load(std::memory_order_acquire)) {
        int stripIndex = nextStrip.load(std::memory_order_relaxed);
        while(true) {
            if(stripIndex >= stripLimit) {
                return;
            }
            if(nextStrip.compare_exchange_weak(stripIndex, stripIndex + 1, std::memory_order_relaxed, std::memory_order_relaxed)) {
                break;
            }
        }
        if(!encodeStrip(worker, currentJob, stripIndex, strips[static_cast<std::size_t>(stripIndex)])) {
            nextStrip.store(currentJob.numStrips, std::memory_order_relaxed);
            break;
        }
    }
}

bool TurboJpegEncRvc4::mergeStrips(const std::vector<StripBuffer>& strips, int numStrips, int width, int height, std::vector<std::uint8_t>& outJpeg) {
    if(numStrips <= 0) {
        return false;
    }
    if(numStrips == 1) {
        outJpeg = strips[0].bytes;
        return !outJpeg.empty();
    }

    const auto& hdrSrc = strips[0].bytes;
    std::size_t sosPos = 2U;
    bool foundSos = false;
    while(sosPos + 4U <= hdrSrc.size()) {
        if(hdrSrc[sosPos] != 0xFFU) {
            return false;
        }
        if(hdrSrc[sosPos + 1U] == 0xDAU) {
            foundSos = true;
            break;
        }
        const std::uint16_t segLen = static_cast<std::uint16_t>((static_cast<std::uint16_t>(hdrSrc[sosPos + 2U]) << 8U) | hdrSrc[sosPos + 3U]);
        if(segLen < 2U || sosPos + 2U + segLen > hdrSrc.size()) {
            return false;
        }
        sosPos += 2U + segLen;
    }
    if(!foundSos || strips[0].ecsOffset < sosPos || strips[0].ecsOffset > hdrSrc.size()) {
        return false;
    }

    std::size_t totalBytes = strips[0].ecsOffset + 6U + 2U;
    for(int s = 0; s < numStrips; ++s) {
        totalBytes += strips[static_cast<std::size_t>(s)].ecsLength + 2U;
    }
    outJpeg.clear();
    outJpeg.reserve(totalBytes);
    outJpeg.insert(outJpeg.end(), hdrSrc.begin(), hdrSrc.begin() + static_cast<std::ptrdiff_t>(sosPos));

    bool patchedSof0 = false;
    for(std::size_t i = 2U; i + 9U <= outJpeg.size();) {
        if(outJpeg[i] != 0xFFU) {
            return false;
        }
        if(outJpeg[i + 1U] == 0xC0U) {
            outJpeg[i + 5U] = static_cast<std::uint8_t>((static_cast<unsigned int>(height) >> 8U) & 0xFFU);
            outJpeg[i + 6U] = static_cast<std::uint8_t>(static_cast<unsigned int>(height) & 0xFFU);
            patchedSof0 = true;
            break;
        }
        const std::uint16_t segLen = static_cast<std::uint16_t>((static_cast<std::uint16_t>(outJpeg[i + 2U]) << 8U) | outJpeg[i + 3U]);
        if(segLen < 2U) {
            return false;
        }
        i += 2U + segLen;
    }
    if(!patchedSof0) {
        return false;
    }

    const int mcuCols = (width + 15) / 16;
    const std::uint16_t dri = static_cast<std::uint16_t>(MCU_ROWS_PER_STRIP * mcuCols);
    const std::array<std::uint8_t, 6> driMarker = {0xFFU, 0xDDU, 0x00U, 0x04U, static_cast<std::uint8_t>(dri >> 8U), static_cast<std::uint8_t>(dri & 0xFFU)};
    outJpeg.insert(outJpeg.end(), driMarker.begin(), driMarker.end());
    outJpeg.insert(outJpeg.end(), hdrSrc.begin() + static_cast<std::ptrdiff_t>(sosPos), hdrSrc.begin() + static_cast<std::ptrdiff_t>(strips[0].ecsOffset));

    for(int s = 0; s < numStrips; ++s) {
        if(s > 0) {
            outJpeg.push_back(0xFFU);
            outJpeg.push_back(static_cast<std::uint8_t>(0xD0U + static_cast<unsigned int>((s - 1) & 7)));
        }
        const auto& strip = strips[static_cast<std::size_t>(s)];
        outJpeg.insert(outJpeg.end(),
                       strip.bytes.begin() + static_cast<std::ptrdiff_t>(strip.ecsOffset),
                       strip.bytes.begin() + static_cast<std::ptrdiff_t>(strip.ecsOffset + strip.ecsLength));
    }
    outJpeg.push_back(0xFFU);
    outJpeg.push_back(0xD9U);
    return true;
}

std::tuple<bool, std::string> TurboJpegEncRvc4::encode(const std::shared_ptr<dai::ImgFrame>& frame, int quality, std::vector<std::uint8_t>& outJpeg) {
    if(stopping.load(std::memory_order_acquire)) {
        return {false, "VideoEncoder is stopping"};
    }
    if(!frame || !frame->data) {
        return {false, "VideoEncoder received an empty frame"};
    }
    if(frame->getType() != dai::ImgFrame::Type::NV12) {
        const auto typeName = magic_enum::enum_name(frame->getType());
        const std::string receivedType = typeName.empty() ? std::to_string(static_cast<int>(frame->getType())) : std::string(typeName);
        return {false,
                fmt::format("Unsupported input datatype {} - VideoEncoder JPEG_TURBO only supports NV12; request NV12 from Camera or convert with ImageManip",
                            receivedType)};
    }

    const int width = static_cast<int>(frame->getWidth());
    const int height = static_cast<int>(frame->getHeight());
    if(width < 2 || height < 2 || width > MAX_JPEG_DIMENSION || height > MAX_JPEG_DIMENSION) {
        return {false, fmt::format("Invalid VideoEncoder JPEG_TURBO frame dimensions: {}x{}", width, height)};
    }

    const std::size_t stride = frame->getStride() > 0U ? static_cast<std::size_t>(frame->getStride()) : static_cast<std::size_t>(width);
    const std::size_t planeStride =
        frame->getPlaneStride() > 0U ? static_cast<std::size_t>(frame->getPlaneStride()) : (stride * static_cast<std::size_t>(height));
    const std::size_t uvHeight = static_cast<std::size_t>(height) / 2U;
    const std::size_t uvRowBytes = static_cast<std::size_t>((width + 1) / 2) * 2U;
    if(stride < static_cast<std::size_t>(width) || stride < uvRowBytes || uvHeight == 0U) {
        return {false, fmt::format("Invalid VideoEncoder JPEG_TURBO stride={} for {}x{}", stride, width, height)};
    }

    const auto srcSpan = getReadableMemorySpan(*frame->data);
    const std::size_t requiredY = static_cast<std::size_t>(height - 1) * stride + static_cast<std::size_t>(width);
    const std::size_t requiredUv = planeStride + (uvHeight - 1U) * stride + uvRowBytes;
    if(srcSpan.data() == nullptr || srcSpan.size() < requiredY || srcSpan.size() < requiredUv) {
        return {false,
                fmt::format("VideoEncoder JPEG_TURBO NV12 buffer size mismatch: size={}, stride={}, planeStride={}, dims={}x{}",
                            srcSpan.size(),
                            stride,
                            planeStride,
                            width,
                            height)};
    }

    const DmaBufSyncGuard dmaReadSync(getReadableDmaBufFd(frame->data), DMA_BUF_SYNC_READ);
    if(!dmaReadSync.ok()) {
        return {false, "Failed to sync JPEG_TURBO input DMA buffer for CPU read"};
    }

    const int clampedQuality = std::clamp(quality, 1, 100);
    const int numStrips = (height + ROWS_PER_STRIP - 1) / ROWS_PER_STRIP;
    if(static_cast<int>(strips.size()) < numStrips) {
        strips.resize(static_cast<std::size_t>(numStrips));
    }

    for(auto& worker : workers) {
        worker.errorMsg.clear();
    }

    currentJob.yPlane = srcSpan.data();
    currentJob.uvPlane = srcSpan.data() + planeStride;
    currentJob.yAvailableBytes = srcSpan.size();
    currentJob.stride = stride;
    currentJob.uvHeight = uvHeight;
    currentJob.width = width;
    currentJob.height = height;
    currentJob.quality = clampedQuality;
    currentJob.numStrips = numStrips;
    nextStrip.store(0, std::memory_order_relaxed);

    const std::size_t helperCount = threads.size();
    if(helperCount > 0U && numStrips > 1) {
        {
            std::lock_guard<std::mutex> lock(mutex);
            remainingWorkers = helperCount;
            ++jobGeneration;
        }
        workCv.notify_all();
    }

    processStrips(0);

    if(helperCount > 0U && numStrips > 1) {
        std::unique_lock<std::mutex> lock(mutex);
        doneCv.wait(lock, [this]() { return remainingWorkers == 0U; });
    }

    if(stopping.load(std::memory_order_acquire)) {
        return {false, "VideoEncoder is stopping"};
    }

    for(const auto& worker : workers) {
        if(!worker.errorMsg.empty()) {
            return {false, worker.errorMsg};
        }
    }

    if(!mergeStrips(strips, numStrips, width, height, outJpeg)) {
        return {false, "Failed to assemble JPEG_TURBO bitstream"};
    }
    return {true, ""};
}

}  // namespace gate
}  // namespace dai
