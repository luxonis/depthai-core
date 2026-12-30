#include "SeekEagle.hpp"

#include <dirent.h>
#include <dlfcn.h>
#include <elf.h>
#include <fcntl.h>
#include <gpiod.h>
#include <limits.h>
#include <link.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <linux/media.h>
#include <linux/videodev2.h>
#include <spdlog/fmt/fmt.h>
#include <sys/eventfd.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <limits>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <type_traits>
#include <vector>

#include "camera/CameraSingleton.hpp"
#include "camera/HalUtil.hpp"
#include "depthai/utility/VectorMemory.hpp"
#include "eeprom.h"
#include "pipeline/PipelineBuilder.hpp"
#include "utilities/ClockOffset.hpp"
#include "utilities/DeviceTreeDiscovery.hpp"
#include "utilities/OSUtils.hpp"

namespace dai {
namespace gate {
namespace seek_eagle {

namespace {

constexpr const char* kPackageSubdir = "seek-eagle";
constexpr const char* kSdkLib = "libseekcamera.so.5.2";
constexpr const char* kStubLibs[] = {"libv4l2.so.0", "libv4l2subdev.so.0", "libmediactl.so.0"};
constexpr int kMaxEagles = 10;

constexpr const char* kDevDir = "/dev";
constexpr const char* kMediaNode = "/dev/media0";
constexpr const char* kVideoNode = "/dev/video0";
constexpr const char* kResetNode = "/dev/seekfpa-reset";
constexpr const char* kI2cLink = "/dev/seekfpa-i2c-bus";
constexpr unsigned kV4lMajor = 81;
constexpr unsigned kVideoMinor = 200;
constexpr unsigned kSensorI2cAddress = 0x10;  // the SDK finds its media device by the sensor entity "sefpa <bus>-0010"
constexpr uint32_t kPitchAlignment = 16;      // bytesperline alignment of the RP1 CFE capture node
constexpr int kFlashBuffers = 4;
constexpr auto kFlashWarmup = std::chrono::milliseconds(500);  // longest wait for a new flash session's first frame
constexpr int kFlashReadAttempts = 4;                          // SDK reads of a table over MIPI before it uses I2C
constexpr const char* kLenientRxParam = "/sys/module/camera/parameters/lux_lenient_rx_phys";
constexpr uint16_t kFlashAddrReg = 0x5001;        // 3 bytes: flash address the core streams from
constexpr uint16_t kFlashStartReg = 0x5017;       // 1 starts the read
constexpr uint16_t kQspiPassthroughReg = 0x4104;  // 0 ends the passthrough: the core streams imaging frames again
constexpr auto kStartMaxWait = std::chrono::minutes(30);
constexpr auto kShutdownWait = std::chrono::milliseconds(3000);
constexpr auto kCalibrationLogInterval = std::chrono::seconds(60);

constexpr unsigned long kResetIoctl = _IOW('s', 0x01, uint32_t);  // seekfpa SEFPA_IOCTL_SET_RESET_GPIO
constexpr const char* kSeekHome = "/persist";
constexpr const char* kDacSweepFile = "/tmp/dac-sweep.bin";

constexpr uint32_t kIoTypeVideo = 0x04;              // SEEKCAMERA_IO_TYPE_VIDEO
constexpr uint32_t kFormatThermographyFloat = 0x10;  // SEEKCAMERA_FRAME_FORMAT_THERMOGRAPHY_FLOAT
constexpr uint32_t kFormatColorYuy2 = 0x400;         // SEEKCAMERA_FRAME_FORMAT_COLOR_YUY2
constexpr uint32_t kFormatPreAgc = 0x08;             // SEEKCAMERA_FRAME_FORMAT_PRE_AGC
constexpr int kEventConnect = 0;                     // SEEKCAMERA_MANAGER_EVENT_CONNECT
constexpr int kEventDisconnect = 1;                  // SEEKCAMERA_MANAGER_EVENT_DISCONNECT
constexpr int kEventError = 2;                       // SEEKCAMERA_MANAGER_EVENT_ERROR
constexpr int kTemperatureUnitCelsius = 0;           // SEEKCAMERA_TEMPERATURE_UNIT_CELSIUS
constexpr int kColorPaletteWhiteHot = 0;             // SEEKCAMERA_COLOR_PALETTE_WHITE_HOT
constexpr int kShutterModeAuto = 0;                  // SEEKCAMERA_SHUTTER_MODE_AUTO
constexpr int kShutterModeManual = 1;                // SEEKCAMERA_SHUTTER_MODE_MANUAL
constexpr int kFilterGradientCorrection = 0;         // SEEKCAMERA_FILTER_GRADIENT_CORRECTION
constexpr int kFilterFlatSceneCorrection = 1;        // SEEKCAMERA_FILTER_FLAT_SCENE_CORRECTION
constexpr int kFilterSharpen = 2;                    // SEEKCAMERA_FILTER_SHARPEN_CORRECTION
constexpr int kFilterDisabled = 0, kFilterEnabled = 1;
constexpr int kFscId = 0;                            // SEEKCAMERA_FLAT_SCENE_CORRECTION_ID_0
constexpr int kFscStoreHostOnly = 1;                 // SEEKCAMERA_FLAT_SCENE_CORRECTION_STORE_MODE_HOST_ONLY
constexpr int kErrorFileDoesNotExist = -400;
constexpr uintptr_t kSdkReadFsc = 0x10e10;
constexpr uintptr_t kSdkEngineSet = 0x24eb4;
constexpr size_t kCameraIo = 32, kCameraEngine = 136, kCameraFscFrame = 5792;
constexpr uint32_t kEngineFscMap = 71000;
constexpr std::array<std::pair<uintptr_t, uint32_t>, 11> kSdkFscCode{{
    {0x10e10, 0xd284080c},
    {0x10ec0, 0x91346042},
    {0x24eb4, 0xb40002a0},
    {0x24ec0, 0x6b08013f},
    {0x17bc8, 0xf90b5260},
    {0x17bf4, 0xf9404660},
    {0x17bfc, 0x5282ab01},
    {0x17c04, 0x72a00021},
    {0x182c0, 0xf9401260},
    {0x4a01c, 0x7100083f},
    {0x4a028, 0x7100043f},
}};
constexpr uint32_t kFlashFscRegion = 9;
constexpr uint32_t kFlashFscAddr = 0x0f2000, kFlashFscLength = 158114;
constexpr uint32_t kFlashNextRegionAddr = 0x119000;
constexpr uint32_t kFlashPage = 256, kFlashSector = 4096;
constexpr uint32_t kFlashFscData = kFlashPage;
constexpr uint32_t kGeneralParamsCrcs = 0x54;
constexpr std::array<uint8_t, 8> kFlashFscMagic{'L', 'U', 'X', 'F', 'S', 'C', '0', '1'};
constexpr uint32_t kFormats = kFormatThermographyFloat | kFormatColorYuy2 | kFormatPreAgc;  // every output; setup() picks what is published

struct SdkSetting {
    const char* name;  // seekcamera_get_<name> and seekcamera_set_<name>
    char type;         // f float, i enum, u uint32_t, b bool
};
constexpr std::array<SdkSetting, 20> kSdkSettings{{{"color_palette", 'i'},
                                                   {"scene_emissivity", 'f'},
                                                   {"thermography_offset", 'f'},
                                                   {"shutter_mode", 'i'},
                                                   {"pipeline_mode", 'i'},
                                                   {"agc_mode", 'i'},
                                                   {"histeq_agc_plateau", 'f'},
                                                   {"histeq_agc_plateau_redistribution_mode", 'i'},
                                                   {"histeq_agc_gain_limit", 'f'},
                                                   {"histeq_agc_gain_limit_factor_mode", 'i'},
                                                   {"histeq_agc_gain_limit_factor_ymin", 'f'},
                                                   {"histeq_agc_gain_limit_factor_xmax", 'u'},
                                                   {"histeq_agc_alpha_time_seconds", 'f'},
                                                   {"histeq_agc_trim_left", 'f'},
                                                   {"histeq_agc_trim_right", 'f'},
                                                   {"histeq_agc_roi_left", 'u'},
                                                   {"histeq_agc_roi_top", 'u'},
                                                   {"histeq_agc_roi_width", 'u'},
                                                   {"histeq_agc_roi_height", 'u'},
                                                   {"histeq_agc_roi_enable", 'b'}}};
constexpr size_t kSettingPalette = 0;
constexpr std::array<int, 3> kSdkFilters{kFilterGradientCorrection, kFilterFlatSceneCorrection, kFilterSharpen};
using MemoryAccessCallback = void (*)(size_t progress, void* user);  // seekcamera_memory_access_callback_t

struct Sdk {
    void* handle{nullptr};  // the SDK copy; its setters are looked up by name (sdkSet)
    int (*managerCreate)(void** manager, uint32_t discoveryMode);
    int (*managerRegisterEventCallback)(void* manager, void (*cb)(void*, int, int, void*), void* user);
    int (*registerFrameAvailableCallback)(void* camera, void (*cb)(void*, void*, void*), void* user);
    int (*captureSessionStart)(void* camera, uint32_t formats);
    int (*frameGetFrameByFormat)(const void* cameraFrame, uint32_t format, void** frame);
    size_t (*frameGetWidth)(void* frame);
    size_t (*frameGetHeight)(void* frame);
    size_t (*frameGetLineStride)(void* frame);
    void* (*frameGetData)(void* frame);
    const char* (*errorGetStr)(int error);
    int (*readFlashRegion)(void* ctx, uint32_t addr, uint8_t* out, uint32_t len, void* setup, void* setupArg, uint32_t* windows,
                           uint32_t maxWindows, uint32_t* nWindows);
    int (*flashReadRegion)(void* fpa, uint32_t region, uint32_t fromSensor, uint8_t* buf, uint32_t offset, uint32_t size);
    int (*readFsc)(void* io, uint32_t id, void* frame){nullptr};
    int (*engineSet)(void* engine, uint32_t setting, const void* data, uint32_t size){nullptr};
    void* (*fpaOpen)(const char* device);
    int (*fpaClose)(void* fpa);
    int (*fpaGetCid)(void* fpa, uint8_t* cid);
    uint32_t (*calFlashAddr)(uint32_t region);
    uint32_t (*calFlashLength)(uint32_t region);
};

struct Meta {
    dai::Timestamp ts{};
    uint64_t seq{0};
    dai::ImgFrame::CameraSettings cam{};
    std::string output;
};

struct VideoBuffer {
    uint8_t* mem{nullptr};
    bool queued{false};
    bool done{false};
    uint32_t sequence{0};
    timeval ts{};
    Meta meta;
};

struct FakeDir {
    std::vector<std::pair<std::string, unsigned char>> entries;
    size_t pos{0};
    dirent ent{};
};

struct MediaEntity {
    media_entity_desc desc{};
};

struct State {
    std::mutex m;
    std::condition_variable cv;
    std::mutex publishMtx;  // held while a frame is published, so attach(nullptr) waits for it
    std::shared_ptr<spdlog::async_logger> logger;
    Sdk sdk{};
    void* manager{nullptr};
    bool loaded{false};
    bool failed{false};
    std::string failure;                // why the SDK could not be loaded
    std::string i2cDevice;              // the slot's I2C adapter, from the device tree
    std::vector<MediaEntity> entities;  // built once before the SDK is loaded, never changed afterwards
    std::string resetChipLabel;         // reset line of the slot: gpiochip label and line, from the device tree
    unsigned resetGpio{0};
    gpiod_chip* resetChip{nullptr};
    gpiod_line* resetLine{nullptr};
    pid_t fakePid{0};
    std::vector<int> mediaFds, resetFds, videoFds;
    std::vector<FakeDir*> dirs;
    std::vector<int> i2cFds;
    std::chrono::steady_clock::time_point lastI2c{};
    uint64_t i2cReadBytes{0};
    int socket{-1};  // depthai socket of the Eagle
    int cameraId{-1};
    int flashSensorMode{-1};     // the driver's sensor mode of the flash capture, as discovery found it
    bool startCancelled{false};  // cancelStart(): the node stopped while start() waits
    std::string startError;      // why the SDK could not start capturing after it connected; start() throws it
    int csiPhy{-1};  // CSIPHY of the Eagle's socket (its "csi" in the camera configuration)
    bool flashCloseRequested{false};
    uint32_t flashAddr{0}, flashReadAddr{UINT32_MAX};
    int64_t flashReadStart{INT64_MAX};
    uint32_t flashReadRows{0};
    uint64_t flashInAtOpen{UINT64_MAX};  // nFlashIn when the camx flash session was opened, UINT64_MAX while closed
    std::vector<uint8_t> flashPrev;  // the last camx frame of that read, as the SDK gets it
    std::vector<uint8_t> flashGood;  // a frame of that read the core sent twice in a row
    uint32_t width{328}, height{248}, bytesPerLine{672}, sizeImage{672 * 248};
    std::vector<VideoBuffer> bufs;
    size_t bufStride{0};
    std::deque<int> queued, done;
    bool flash{false};
    bool streaming{false};
    bool flashStreaming{false};
    int streamFd{-1};
    uint32_t sequence{0};
    Meta lastDequeued;
    uint64_t nWire{0}, nNoBuffer{0}, nOut{0}, nFlashIn{0}, nPublishErrors{0};
    CameraSensor::FrameCallback cb;
    bool publishTemperature{false}, publishColor{false}, publishRaw{false};
    bool resetPending{false};                              // a later setup(): the SDK settings go back to the ones read at connect, before its initial config
    std::array<uint32_t, kSdkSettings.size()> defaults{};  // the SDK settings at connect, as its getters wrote them
    std::array<bool, kSdkSettings.size()> defaultsRead{};
    std::array<int, kSdkFilters.size()> defaultFilters{};
    std::array<bool, kSdkFilters.size()> defaultFiltersRead{};
    bool defaultsTaken{false};         // the defaults are read at the first connect only
    std::atomic<bool> fscBusy{false};  // a flat scene correction is being stored or cleared
    dai::ThermalConfig initialConfig;
    std::optional<dai::ThermalConfig> pendingConfig;  // the configs since the last SDK frame, merged
    bool pendingTrigger{false};                       // ffcParams.triggerFFC since the last SDK frame; commands are not merged
    std::deque<dai::ThermalConfig::ThermalFSCAction> pendingFsc;  // fscParams.action commands, run one after the other
    std::set<std::string> warnedFields;  // ThermalConfig fields the Eagle does not support, warned about once
    void* camera{nullptr};
    uint32_t outWidth{kOutputWidth}, outHeight{kOutputHeight};
    bool linearAgc{false};
    dai::ThermalConfig::ThermalLinearAGCLockMode linearLockMode{dai::ThermalConfig::ThermalLinearAGCLockMode::AUTO};
    std::optional<float> linearMin, linearMax;
    std::array<std::array<uint8_t, 3>, 256> paletteYuv{};
    bool flipH{true}, flipV{false};  // the Seek SDK's frame flips, see setOrientation()
};

thread_local int tEagle = 0;
struct AsEagle {
    explicit AsEagle(int eagle) : prev(std::exchange(tEagle, eagle)) {}
    ~AsEagle() {
        tEagle = prev;
    }
    const int prev;
};
std::array<State, kMaxEagles>& states() {
    static auto* s = new std::array<State, kMaxEagles>;  // never destroyed: the SDK's threads use it until the process ends
    return *s;
}
State& st() {
    return states()[tEagle];
}
int eagleOf(CameraBoardSocket socket) {
    static std::mutex m;
    std::lock_guard<std::mutex> l(m);
    auto& s = states();
    for(int i = 0; i < kMaxEagles; i++) {
        if(s[i].socket < 0) s[i].socket = static_cast<int>(socket);
        if(s[i].socket == static_cast<int>(socket)) return i;
    }
    return -1;
}

#define SEEK_LOG(level, ...)                             \
    do {                                                 \
        if(st().logger) st().logger->level(__VA_ARGS__); \
    } while(0)

int fail(int err) {
    errno = err;
    return -1;
}
bool contains(const std::vector<int>& v, int fd) {
    return std::find(v.begin(), v.end(), fd) != v.end();
}
bool isPath(const char* path, const char* node) {
    return path != nullptr && std::strcmp(path, node) == 0;
}
int newNodeFd() {
    return eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK | EFD_SEMAPHORE);
}

void freeBuffers(State& s) {
    for(auto& b : s.bufs) munmap(b.mem, s.bufStride);
    s.bufs.clear();
    s.queued.clear();
    s.done.clear();
}
void stopStreaming(State& s) {
    if(s.flashStreaming) SEEK_LOG(info, "Seek Eagle: SDK flash capture stopped");
    s.streaming = false;
    s.flashStreaming = false;
    s.flashReadAddr = UINT32_MAX;
    s.flashReadStart = INT64_MAX;
    s.flashPrev.clear();
    s.flashGood.clear();
    for(auto& b : s.bufs) b.queued = b.done = false;
    s.queued.clear();
    s.done.clear();
    uint64_t v;
    if(s.streamFd >= 0)
        while(::read(s.streamFd, &v, sizeof v) > 0) {
        }
    s.streamFd = -1;
}
void fillFormat(uint32_t width, uint32_t height, uint32_t bytesPerLine, v4l2_format* f) {
    f->fmt.pix.width = width;
    f->fmt.pix.height = height;
    f->fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
    f->fmt.pix.field = V4L2_FIELD_NONE;
    f->fmt.pix.bytesperline = bytesPerLine;
    f->fmt.pix.sizeimage = bytesPerLine * height;
    f->fmt.pix.colorspace = V4L2_COLORSPACE_RAW;
}
int videoIoctl(State& s, int fd, unsigned long req, void* arg) {
    switch(req) {
        case VIDIOC_S_FMT:
        case VIDIOC_TRY_FMT: {
            auto* f = static_cast<v4l2_format*>(arg);
            if(f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE || f->fmt.pix.width == 0 || f->fmt.pix.height == 0) return fail(EINVAL);
            const uint32_t width = f->fmt.pix.width, height = f->fmt.pix.height;
            const uint32_t bytesPerLine = (width * 2 + kPitchAlignment - 1) & ~(kPitchAlignment - 1);
            if(req == VIDIOC_S_FMT) {
                if(!s.bufs.empty()) return fail(EBUSY);
                s.width = width;
                s.height = height;
                s.bytesPerLine = bytesPerLine;
                s.sizeImage = bytesPerLine * height;
                s.flash = width == kFlashPassthroughWidth;
                SEEK_LOG(info,
                         "Seek Eagle: SDK {} format {}x{}, pitch {} (SDK asked for {})",
                         s.flash ? "flash capture" : "capture",
                         width,
                         height,
                         bytesPerLine,
                         f->fmt.pix.bytesperline);
            }
            fillFormat(width, height, bytesPerLine, f);
            return 0;
        }
        case VIDIOC_G_FMT: {
            auto* f = static_cast<v4l2_format*>(arg);
            if(f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE) return fail(EINVAL);
            fillFormat(s.width, s.height, s.bytesPerLine, f);
            return 0;
        }
        case VIDIOC_REQBUFS: {
            auto* r = static_cast<v4l2_requestbuffers*>(arg);
            if(r->type != V4L2_BUF_TYPE_VIDEO_CAPTURE || r->memory != V4L2_MEMORY_MMAP || s.streaming) return fail(EINVAL);
            freeBuffers(s);
            const size_t page = static_cast<size_t>(getpagesize());
            s.bufStride = (s.sizeImage + page - 1) / page * page;
            r->count = std::min<uint32_t>(r->count, 32);
            for(uint32_t i = 0; i < r->count; i++) {
                void* mem = ::mmap(nullptr, s.bufStride, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
                if(mem == MAP_FAILED) {
                    freeBuffers(s);
                    return fail(ENOMEM);
                }
                s.bufs.push_back({static_cast<uint8_t*>(mem)});
            }
            return 0;
        }
        case VIDIOC_QUERYBUF:
        case VIDIOC_QBUF:
        case VIDIOC_DQBUF: {
            auto* b = static_cast<v4l2_buffer*>(arg);
            if(b->type != V4L2_BUF_TYPE_VIDEO_CAPTURE || b->memory != V4L2_MEMORY_MMAP) return fail(EINVAL);
            if(req == VIDIOC_DQBUF) {
                if(s.done.empty()) return fail(EAGAIN);
                const int idx = s.done.front();
                s.done.pop_front();
                uint64_t v;
                if(s.streamFd >= 0) (void)::read(s.streamFd, &v, sizeof v);
                auto& vb = s.bufs[idx];
                vb.done = false;
                b->index = idx;
                b->bytesused = s.sizeImage;
                b->flags = V4L2_BUF_FLAG_MAPPED | V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
                b->field = V4L2_FIELD_NONE;
                b->sequence = vb.sequence;
                b->timestamp = vb.ts;
                b->m.offset = idx * s.bufStride;
                b->length = s.sizeImage;
                s.lastDequeued = vb.meta;
                return 0;
            }
            if(b->index >= s.bufs.size()) return fail(EINVAL);
            auto& vb = s.bufs[b->index];
            if(req == VIDIOC_QBUF) {
                if(vb.queued || vb.done) return fail(EINVAL);
                vb.queued = true;
                s.queued.push_back(static_cast<int>(b->index));
                b->bytesused = 0;
            }
            b->m.offset = b->index * s.bufStride;
            b->length = s.sizeImage;
            b->flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | (vb.queued ? V4L2_BUF_FLAG_QUEUED | V4L2_BUF_FLAG_MAPPED : 0);
            return 0;
        }
        case VIDIOC_STREAMON:
            if(s.bufs.empty()) return fail(EINVAL);
            (s.flash ? s.flashStreaming : s.streaming) = true;
            s.streamFd = fd;
            s.cv.notify_all();
            SEEK_LOG(info,
                     "Seek Eagle: SDK {} started ({}x{}, pitch {}, {} buffers)",
                     s.flash ? "flash capture" : "capture",
                     s.width,
                     s.height,
                     s.bytesPerLine,
                     s.bufs.size());
            return 0;
        case VIDIOC_STREAMOFF:
            if(s.flashStreaming) s.flashCloseRequested = true;  // each flash capture gets a camx session of its own
            stopStreaming(s);
            return 0;
        default:
            SEEK_LOG(warn, "Seek Eagle: unexpected capture ioctl 0x{:x}", req);
            return fail(ENOTTY);
    }
}

void fillBuffer(State& s, const uint8_t* data, uint32_t width, uint32_t height, int stride, Meta meta) {
    const int idx = s.queued.front();
    s.queued.pop_front();
    auto& b = s.bufs[idx];
    const uint32_t rowBytes = std::min(width, s.bytesPerLine);
    for(uint32_t y = 0; y < s.height; y++) {
        uint8_t* row = b.mem + static_cast<size_t>(y) * s.bytesPerLine;
        if(y < height) {
            std::memcpy(row, data + static_cast<size_t>(y) * stride, rowBytes);
            std::memset(row + rowBytes, 0, s.bytesPerLine - rowBytes);
        } else {
            std::memset(row, 0, s.bytesPerLine);
        }
    }
    b.queued = false;
    b.done = true;
    b.sequence = s.sequence++;
    timespec now{};
    clock_gettime(CLOCK_MONOTONIC, &now);
    b.ts = {now.tv_sec, now.tv_nsec / 1000};
    b.meta = std::move(meta);
    s.done.push_back(idx);
    const uint64_t one = 1;
    (void)::write(s.streamFd, &one, sizeof one);
}

class FlashSession : public camera3_callback_ops_t {
   public:
    FlashSession() {
        process_capture_result = onResult;
        notify = onNotify;
        request_stream_buffers = onRequestBuffers;
        return_stream_buffers = onReturnBuffers;
        stream.stream_type = CAMERA3_STREAM_OUTPUT;
        stream.width = kFlashWireWidth;
        stream.height = kFlashCaptureHeight;
        stream.format = HAL_PIXEL_FORMAT_RAW_OPAQUE;
        stream.data_space = static_cast<android_dataspace>(0x0);
        stream.rotation = CAMERA3_STREAM_ROTATION_0;
        stream.usage = GRALLOC_USAGE_HW_VIDEO_ENCODER | GRALLOC_USAGE_SW_READ_OFTEN | GRALLOC_USAGE_SW_WRITE_OFTEN;
        stream.max_buffers = kFlashBuffers;
        stream.group_id = -1;
        stream.priv = nullptr;
    }

    bool open(int cameraId, int csiPhy, int sensorMode) {
        std::lock_guard<std::mutex> l(m);
        if(dev != nullptr) return true;
        if(failed) return false;
        std::lock_guard<std::mutex> build(CameraSensor::buildMtx);  // camx sessions are set up one at a time
        eagle = tEagle;
        phy = csiPhy;
        const auto t0 = std::chrono::steady_clock::now();
        if(sensorMode < 0) {
            giveUp(fmt::format("the camera driver has no {}x{} sensor mode", kFlashWireWidth, kFlashCaptureHeight));
            return false;
        }
        if(csiPhy < 0 || !setLenientRx(csiPhy, true)) {
            giveUp("the camera driver has no " + std::string(kLenientRxParam) + " or the Eagle's CSIPHY is unknown");
            return false;
        }
        auto* module = CameraSingleton::getInstance().cameraModule;
        hw_device_t* hw = nullptr;
        if(module == nullptr || module->common.methods->open(&module->common, std::to_string(cameraId).c_str(), &hw) != 0 || hw == nullptr) {
            giveUp("cannot open camera " + std::to_string(cameraId));
            return false;
        }
        dev = reinterpret_cast<camera3_device_t*>(hw);
        if(dev->ops->initialize(dev, this) != 0) {
            giveUp("initialize failed");
            return false;
        }
        android::hardware::camera::common::V1_0::helper::CameraMetadata params;
        HalUtil::setIspRouteParameters(params, 0, false);  // realtime IFE
        camera3_stream_t* streams[] = {&stream};
        camera3_stream_configuration_t config{};
        config.num_streams = 1;
        config.streams = streams;
        config.operation_mode = CAMERA3_STREAM_CONFIGURATION_NORMAL_MODE | HalUtil::forcedSensorMode(static_cast<size_t>(sensorMode));
        config.session_parameters = params.getAndLock();
        const int r = dev->ops->configure_streams(dev, &config);
        params.unlock(config.session_parameters);
        if(r != 0) {
            giveUp("configure_streams failed: " + std::to_string(r));
            return false;
        }
        settings = dev->ops->construct_default_request_settings(dev, CAMERA3_TEMPLATE_PREVIEW);
        if(settings == nullptr) {
            giveUp("no default request settings");
            return false;
        }
        if(!pool) pool = std::make_shared<CameraPool>(kFlashBuffers, std::nullopt);
        frames = errors = 0;
        {
            std::lock_guard<std::mutex> sl(st().m);
            st().flashInAtOpen = st().nFlashIn;
        }
        running = true;
        thread = std::thread(&FlashSession::loop, this);
        SEEK_LOG(info,
                 "Seek Eagle: flash capture session open (sensor mode {}, {}x{}, CSIPHY{}) in {} ms",
                 sensorMode,
                 kFlashWireWidth,
                 kFlashCaptureHeight,
                 csiPhy,
                 std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count());
        return true;
    }

    void close() {
        std::lock_guard<std::mutex> l(m);
        if(dev == nullptr) return;
        running = false;
        if(settings != nullptr) dev->ops->flush(dev);  // returns the requests in flight; the loop then sees !running
        if(thread.joinable()) thread.join();
        dev->common.close(&dev->common);
        dev = nullptr;
        settings = nullptr;
        setLenientRx(phy, false);
        {
            std::lock_guard<std::mutex> sl(st().m);
            st().flashInAtOpen = UINT64_MAX;
        }
        SEEK_LOG(info, "Seek Eagle: flash capture session closed ({} frames, {} errors)", frames.load(), errors.load());
    }

   private:
    static bool setLenientRx(int csiPhy, bool on) {
        static std::mutex pm;
        static uint32_t phys = 0;
        std::lock_guard<std::mutex> l(pm);
        phys = on ? phys | 1u << csiPhy : phys & ~(1u << csiPhy);
        std::ofstream f(kLenientRxParam);
        f << phys << "\n";
        f.flush();
        return static_cast<bool>(f);
    }
    void giveUp(const std::string& why) {  // caller holds m
        SEEK_LOG(error, "Seek Eagle: flash capture session: {}; the SDK reads the calibration over I2C", why);
        if(dev != nullptr) dev->common.close(&dev->common);
        dev = nullptr;
        settings = nullptr;
        if(phy >= 0) setLenientRx(phy, false);
        failed = true;
    }
    void loop() {
        AsEagle e(eagle);
        for(uint32_t frameNumber = 0; running; frameNumber++) {
            camera3_stream_buffer_t buf = pool->getFreeBuffer(&stream);
            if(!running) {
                pool->returnBuffer(&buf);
                break;
            }
            camera3_capture_request_t req{};
            req.frame_number = frameNumber;
            req.settings = settings;
            req.num_output_buffers = 1;
            req.output_buffers = &buf;
            if(dev->ops->process_capture_request(dev, &req) != 0) {
                pool->returnBuffer(&buf);
                SEEK_LOG(error, "Seek Eagle: flash capture request {} failed", frameNumber);
                break;
            }
        }
    }
    static void onResult(const camera3_callback_ops* ops, const camera3_capture_result_t* result);
    static void onNotify(const camera3_callback_ops* ops, const camera3_notify_msg_t* msg) {
        auto* self = const_cast<FlashSession*>(static_cast<const FlashSession*>(ops));
        AsEagle e(self->eagle);
        if(msg->type == CAMERA3_MSG_SHUTTER) {
            std::lock_guard<std::mutex> l(self->shutterMtx);
            self->shutters[msg->message.shutter.frame_number % self->shutters.size()] = {msg->message.shutter.frame_number,
                                                                                       static_cast<int64_t>(msg->message.shutter.timestamp)};
            return;
        }
        if(msg->type != CAMERA3_MSG_ERROR) return;
        self->errors++;
        if(msg->message.error.error_code == CAMERA3_MSG_ERROR_DEVICE) SEEK_LOG(error, "Seek Eagle: flash capture session: camx device error");
    }
    static camera3_buffer_request_status_t onRequestBuffers(
        const camera3_callback_ops*, uint32_t, const camera3_buffer_request_t*, uint32_t*, camera3_stream_buffer_ret_t*) {
        return CAMERA3_BUF_REQ_FAILED_UNKNOWN;
    }
    static void onReturnBuffers(const camera3_callback_ops*, uint32_t, const camera3_stream_buffer_t* const*) {}

    std::mutex m;
    camera3_device_t* dev{nullptr};
    camera3_stream_t stream{};
    std::shared_ptr<CameraPool> pool;  // kept for the process: CameraPool does not free its buffers
    const camera_metadata_t* settings{nullptr};
    std::thread thread;
    std::atomic<bool> running{false};
    std::atomic<uint64_t> frames{0}, errors{0};
    bool failed{false};
    int eagle{0};  // the Eagle the session belongs to
    int phy{-1};
    std::mutex shutterMtx;
    std::array<std::pair<uint32_t, int64_t>, 8> shutters{};  // frame number -> start of frame (QTimer ns)
};
FlashSession& flashSession() {
    static auto* f = new FlashSession[kMaxEagles];  // never destroyed, as states()
    return f[tEagle];
}

void submitFlashFrame(const uint8_t* data, int stride, int64_t sofNs) {
    auto& s = st();
    std::unique_lock<std::mutex> l(s.m);
    const uint64_t in = ++s.nFlashIn;
    s.cv.notify_all();
    if(!s.flash || sofNs <= s.flashReadStart) return;
    const uint32_t rows = std::min({s.height, kFlashCaptureHeight, s.flashReadRows ? s.flashReadRows : s.height});
    const size_t rowBytes = std::min(kFlashWireWidth, s.bytesPerLine);
    const auto row = [&](uint32_t y) { return data + static_cast<size_t>(y) * stride; };
    const bool hadPrev = s.flashPrev.size() == rows * rowBytes;
    uint32_t same = 0;  // leading rows equal to the last frame's
    while(hadPrev && same < rows && std::memcmp(s.flashPrev.data() + same * rowBytes, row(same), rowBytes) == 0) same++;
    const bool confirmed = hadPrev && same == rows;
    const bool newGood = confirmed && s.flashGood.empty();
    if(newGood) s.flashGood = s.flashPrev;
    if(!confirmed) {
        s.flashPrev.resize(rows * rowBytes);
        for(uint32_t y = 0; y < rows; y++) std::memcpy(s.flashPrev.data() + y * rowBytes, row(y), rowBytes);
    }
    if(!s.flashGood.empty() && s.flashStreaming && !s.queued.empty()) {
        fillBuffer(s, s.flashGood.data(), static_cast<uint32_t>(rowBytes), rows, static_cast<int>(rowBytes), {});
    }
    const uint32_t addr = s.flashReadAddr;
    const int64_t sinceStartMs = (sofNs - s.flashReadStart) / 1000000;
    l.unlock();
    if(newGood)
        SEEK_LOG(debug, "Seek Eagle: flash 0x{:06x}: frame {} ({} ms after the read start) equals the one before", addr, in, sinceStartMs);
    else if(hadPrev && !confirmed)
        SEEK_LOG(debug, "Seek Eagle: flash 0x{:06x}: frame {} differs from the one before from row {} on", addr, in, same);
}

void FlashSession::onResult(const camera3_callback_ops* ops, const camera3_capture_result_t* result) {
    auto* self = const_cast<FlashSession*>(static_cast<const FlashSession*>(ops));
    AsEagle e(self->eagle);
    for(uint32_t i = 0; i < result->num_output_buffers; i++) {
        const camera3_stream_buffer_t& b = result->output_buffers[i];
        if(b.status == CAMERA3_BUFFER_STATUS_OK) {
            const auto* hnd = static_cast<const CameraPool::private_handle_t*>(*b.buffer);
            const int stride = CameraPool::camxRawOpaqueStride(kFlashWireWidth);  // as CameraSensor reads the raw frames of the Eagle
            void* p =
                static_cast<size_t>(stride) * kFlashCaptureHeight <= hnd->size ? ::mmap(nullptr, hnd->size, PROT_READ, MAP_SHARED, hnd->fd, 0) : MAP_FAILED;
            if(p != MAP_FAILED) {
                int64_t sofNs = 0;
                {
                    std::lock_guard<std::mutex> tl(self->shutterMtx);
                    const auto& e = self->shutters[result->frame_number % self->shutters.size()];
                    if(e.first == result->frame_number) sofNs = e.second;
                }
                submitFlashFrame(static_cast<const uint8_t*>(p), stride, sofNs);
                ::munmap(p, hnd->size);
                self->frames++;
            } else {
                self->errors++;  // a buffer smaller than the rows at the camera's stride, or not mappable
            }
        } else {
            self->errors++;
        }
        self->pool->returnBuffer(&b);
    }
}

std::string i2cDeviceOf(uint32_t csi) {  // the I2C adapter of the port's CCI master
    const auto bus = DeviceTreeDiscovery::i2cBusForCsi(csi);
    return bus ? "/dev/i2c-" + std::to_string(*bus) : std::string();
}

std::vector<MediaEntity> makeMediaGraph(const std::string& i2cDevice) {
    unsigned bus = 0;
    std::sscanf(i2cDevice.c_str(), "/dev/i2c-%u", &bus);
    char sensor[32];
    std::snprintf(sensor, sizeof sensor, "sefpa %u-%04x", bus, kSensorI2cAddress);
    auto entity = [](uint32_t id, const char* name, uint32_t function, uint16_t pads, uint16_t links, uint32_t minor) {
        MediaEntity e;
        e.desc.id = id;
        std::strncpy(e.desc.name, name, sizeof e.desc.name - 1);
        e.desc.type = function;
        e.desc.pads = pads;
        e.desc.links = links;
        e.desc.dev.major = kV4lMajor;
        e.desc.dev.minor = minor;
        return e;
    };
    return {entity(1, "rp1-cfe-csi2_ch0", MEDIA_ENT_F_IO_V4L, 1, 1, kVideoMinor),
            entity(2, "csi2", MEDIA_ENT_F_VID_IF_BRIDGE, 5, 2, kVideoMinor + 1),
            entity(3, sensor, MEDIA_ENT_F_CAM_SENSOR, 1, 1, kVideoMinor + 2)};
}
MediaEntity* findEntity(const std::string& name) {
    for(auto& e : st().entities)
        if(name == e.desc.name) return &e;
    return nullptr;
}
int mediaIoctl(unsigned long req, void* arg) {
    if(req == MEDIA_IOC_ENUM_ENTITIES) {
        auto* d = static_cast<media_entity_desc*>(arg);
        const bool next = d->id & MEDIA_ENT_ID_FLAG_NEXT;
        const uint32_t id = d->id & ~MEDIA_ENT_ID_FLAG_NEXT;
        for(const auto& e : st().entities) {
            if(next ? e.desc.id > id : e.desc.id == id) {
                *d = e.desc;
                return 0;
            }
        }
        return fail(EINVAL);
    }
    if(req == MEDIA_IOC_SETUP_LINK) {
        const auto* l = static_cast<const media_link_desc*>(arg);
        SEEK_LOG(info, "Seek Eagle: SDK media link {}:{} -> {}:{} flags {}", l->source.entity, l->source.index, l->sink.entity, l->sink.index, l->flags);
        return 0;
    }
    SEEK_LOG(warn, "Seek Eagle: unexpected media ioctl 0x{:x}", req);
    return fail(ENOTTY);
}

int resetIoctl(unsigned long req, void* arg) {
    if(req != kResetIoctl || arg == nullptr) return fail(ENOTTY);
    const uint32_t value = *static_cast<uint32_t*>(arg);
    if(value > 1) return fail(EINVAL);
    auto& s = st();
    {
        std::lock_guard<std::mutex> l(s.m);
        if(s.resetLine == nullptr) {
            s.resetChip = s.resetChipLabel.empty() ? nullptr : gpiod_chip_open_by_label(s.resetChipLabel.c_str());
            gpiod_line* line = s.resetChip ? gpiod_chip_get_line(s.resetChip, s.resetGpio) : nullptr;
            if(line == nullptr || gpiod_line_request_output(line, "seek-eagle-reset", static_cast<int>(value)) < 0) {
                SEEK_LOG(warn, "Seek Eagle: cannot request reset GPIO line {} on {}: {}", s.resetGpio, s.resetChipLabel, strerror(errno));
                if(s.resetChip) gpiod_chip_close(s.resetChip);
                s.resetChip = nullptr;
                return fail(EIO);
            }
            s.resetLine = line;
        } else if(gpiod_line_set_value(s.resetLine, static_cast<int>(value)) < 0) {
            return fail(EIO);
        }
    }
    SEEK_LOG(info, "Seek Eagle: reset line (GPIO{}) -> {}", s.resetGpio, value);
    std::this_thread::sleep_for(std::chrono::milliseconds(value ? 50 : 1500));
    return 0;
}

int hookOpen(const char* path, int flags, mode_t mode) {
    auto& s = st();
    if(isPath(path, kMediaNode) || isPath(path, kResetNode)) {
        const int fd = newNodeFd();
        if(fd < 0) return fd;
        std::lock_guard<std::mutex> l(s.m);
        (isPath(path, kMediaNode) ? s.mediaFds : s.resetFds).push_back(fd);
        return fd;
    }
    const int fd = ::open(path, flags, mode);
    if(fd >= 0 && path != nullptr && s.i2cDevice == path) {
        std::lock_guard<std::mutex> l(s.m);
        s.i2cFds.push_back(fd);
    }
    return fd;
}
void noteI2c(State& s, int fd, size_t readBytes) {
    if(!contains(s.i2cFds, fd)) return;
    s.lastI2c = std::chrono::steady_clock::now();
    s.i2cReadBytes += readBytes;
}
bool noteI2cWrite(State& s, int fd, const uint8_t* d, size_t n) {
    if(n < 3 || !contains(s.i2cFds, fd)) return false;
    const uint16_t reg = static_cast<uint16_t>((d[0] << 8) | d[1]);
    bool endsPassthrough = false;
    for(size_t i = 2; i < n; i++) {
        const auto r = static_cast<uint16_t>(reg + i - 2);
        if(r >= kFlashAddrReg && r < kFlashAddrReg + 3) {
            const unsigned shift = 8 * (r - kFlashAddrReg);
            s.flashAddr = (s.flashAddr & ~(0xffu << shift)) | (uint32_t{d[i]} << shift);
        } else if(r == kFlashStartReg && d[i] == 1 && s.flashAddr != s.flashReadAddr) {
            s.flashReadAddr = s.flashAddr;
            s.flashReadStart = static_cast<int64_t>(qtimerTicksToNs(qtimerGetTicks()));
            s.flashPrev.clear();
            s.flashGood.clear();
        } else if(r == kQspiPassthroughReg && d[i] == 0) {
            endsPassthrough = true;
        }
    }
    return endsPassthrough;
}
ssize_t hookRead(int fd, void* buf, size_t count) {
    const ssize_t n = ::read(fd, buf, count);
    if(n > 0) {
        auto& s = st();
        std::lock_guard<std::mutex> l(s.m);
        noteI2c(s, fd, static_cast<size_t>(n));
    }
    return n;
}
ssize_t hookWrite(int fd, const void* buf, size_t count) {
    auto& s = st();
    std::unique_lock<std::mutex> l(s.m);
    const bool closeFlash = noteI2cWrite(s, fd, static_cast<const uint8_t*>(buf), count);
    l.unlock();
    if(closeFlash) flashSession().close();
    const ssize_t n = ::write(fd, buf, count);
    if(n > 0) {
        l.lock();
        noteI2c(s, fd, 0);
    }
    return n;
}
int hookClose(int fd) {
    auto& s = st();
    bool closeFlash = false;
    {
        std::lock_guard<std::mutex> l(s.m);
        for(auto* v : {&s.mediaFds, &s.resetFds, &s.videoFds, &s.i2cFds}) {
            auto it = std::find(v->begin(), v->end(), fd);
            if(it == v->end()) continue;
            v->erase(it);
            if(fd == s.streamFd) {
                closeFlash = s.flashStreaming;
                stopStreaming(s);
            }
            if(v == &s.videoFds && s.videoFds.empty()) freeBuffers(s);
            break;
        }
    }
    if(closeFlash) flashSession().close();
    return ::close(fd);
}
int hookIoctl(int fd, unsigned long req, void* arg) {
    auto& s = st();
    std::unique_lock<std::mutex> l(s.m);
    if(contains(s.mediaFds, fd)) return mediaIoctl(req, arg);
    if(contains(s.videoFds, fd)) {
        const int r = videoIoctl(s, fd, req, arg);
        const bool closeFlash = std::exchange(s.flashCloseRequested, false);
        l.unlock();
        if(closeFlash) flashSession().close();
        return r;
    }
    if(contains(s.resetFds, fd)) {
        l.unlock();
        return resetIoctl(req, arg);
    }
    size_t readBytes = 0;
    bool closeFlash = false;
    if(req == I2C_RDWR && arg != nullptr) {
        const auto* rdwr = static_cast<const i2c_rdwr_ioctl_data*>(arg);
        for(uint32_t i = 0; i < rdwr->nmsgs; i++) {
            if(rdwr->msgs[i].flags & I2C_M_RD)
                readBytes += rdwr->msgs[i].len;
            else
                closeFlash |= noteI2cWrite(s, fd, rdwr->msgs[i].buf, rdwr->msgs[i].len);
        }
    }
    l.unlock();
    if(closeFlash) flashSession().close();
    const int r = ::ioctl(fd, req, arg);
    if(r >= 0) {
        l.lock();
        noteI2c(s, fd, readBytes);
    }
    return r;
}
void* hookMmap(void* addr, size_t len, int prot, int flags, int fd, off_t off) {
    auto& s = st();
    {
        std::lock_guard<std::mutex> l(s.m);
        if(contains(s.videoFds, fd)) {
            const size_t idx = s.bufStride ? static_cast<size_t>(off) / s.bufStride : SIZE_MAX;
            if(idx >= s.bufs.size() || static_cast<size_t>(off) % s.bufStride != 0 || len > s.bufStride) {
                errno = EINVAL;
                return MAP_FAILED;
            }
            return s.bufs[idx].mem;
        }
    }
    return ::mmap(addr, len, prot, flags, fd, off);
}
int hookMunmap(void* addr, size_t len) {
    auto& s = st();
    {
        std::lock_guard<std::mutex> l(s.m);
        for(const auto& b : s.bufs)
            if(b.mem == addr) return 0;  // capture buffers belong to the emulated device
    }
    return ::munmap(addr, len);
}
DIR* hookOpendir(const char* path) {
    if(!isPath(path, kDevDir)) return ::opendir(path);
    auto* d = new FakeDir;
    d->entries = {{".", DT_DIR}, {"..", DT_DIR}, {"media0", DT_CHR}, {"video0", DT_CHR}, {"seekfpa-i2c-bus", DT_LNK}, {"seekfpa-reset", DT_CHR}};
    std::lock_guard<std::mutex> l(st().m);
    st().dirs.push_back(d);
    return reinterpret_cast<DIR*>(d);
}
FakeDir* fakeDir(DIR* dir) {
    std::lock_guard<std::mutex> l(st().m);
    auto& v = st().dirs;
    auto it = std::find(v.begin(), v.end(), reinterpret_cast<FakeDir*>(dir));
    return it == v.end() ? nullptr : *it;
}
dirent* hookReaddir(DIR* dir) {
    FakeDir* d = fakeDir(dir);
    if(d == nullptr) return ::readdir(dir);
    if(d->pos >= d->entries.size()) return nullptr;
    const auto& e = d->entries[d->pos++];
    std::memset(&d->ent, 0, sizeof d->ent);
    d->ent.d_ino = 1000 + d->pos;
    d->ent.d_type = e.second;
    std::strncpy(d->ent.d_name, e.first.c_str(), sizeof d->ent.d_name - 1);
    return &d->ent;
}
int hookClosedir(DIR* dir) {
    FakeDir* d = fakeDir(dir);
    if(d == nullptr) return ::closedir(dir);
    {
        std::lock_guard<std::mutex> l(st().m);
        auto& v = st().dirs;
        v.erase(std::find(v.begin(), v.end(), d));
    }
    delete d;
    return 0;
}
int hookXstat(int, const char* path, struct stat* sb) {
    if(isPath(path, kVideoNode)) {
        std::memset(sb, 0, sizeof *sb);
        sb->st_mode = S_IFCHR | 0660;
        sb->st_rdev = makedev(kV4lMajor, kVideoMinor);
        return 0;
    }
    return ::stat(path, sb);  // aarch64: the old __xstat ABI uses the same struct stat
}
int hookAccess(const char* path, int mode) {
    if(isPath(path, kVideoNode) || isPath(path, kMediaNode) || isPath(path, kResetNode)) return 0;
    return ::access(path, mode);
}
ssize_t hookReadlink(const char* path, char* buf, size_t size) {
    if(!isPath(path, kI2cLink)) return ::readlink(path, buf, size);
    const std::string& target = st().i2cDevice;
    const size_t n = std::min(size, target.size());
    std::memcpy(buf, target.data(), n);
    return static_cast<ssize_t>(n);
}
char* hookRealpath(const char* path, char* resolved) {
    const char* target = nullptr;
    if(isPath(path, kI2cLink))
        target = st().i2cDevice.c_str();
    else if(isPath(path, kMediaNode) || isPath(path, kVideoNode) || isPath(path, kResetNode))
        target = path;
    if(target == nullptr) return ::realpath(path, resolved);
    if(resolved == nullptr) return ::strdup(target);
    std::snprintf(resolved, PATH_MAX, "%s", target);
    return resolved;
}
char* hookGetenv(const char* name) {
    if(name != nullptr && std::strcmp(name, "HOME") == 0) return const_cast<char*>(kSeekHome);
    if(name != nullptr && std::strcmp(name, "SEEKTHERMAL_LOG_STDERR") == 0) return const_cast<char*>("1");
    return ::getenv(name);
}
FILE* hookFopen(const char* path, const char* mode) {
    if(tEagle == 0 || !isPath(path, kDacSweepFile)) return ::fopen(path, mode);
    return ::fopen((std::string(kDacSweepFile) + "." + std::to_string(tEagle)).c_str(), mode);
}
pid_t hookFork() {
    std::lock_guard<std::mutex> l(st().m);
    st().fakePid = 0x3fffff00;
    return st().fakePid;
}
int hookExecl(const char* path, const char*, ...) {
    SEEK_LOG(warn, "Seek Eagle: SDK tried to exec {}", path ? path : "(null)");
    return fail(ENOSYS);
}
pid_t hookWaitpid(pid_t pid, int* status, int options) {
    {
        std::lock_guard<std::mutex> l(st().m);
        if(pid == st().fakePid && pid != 0) {
            if(status) *status = 0;
            return pid;
        }
    }
    return ::waitpid(pid, status, options);
}
int hookFlock(int fd, int op) {
    {
        std::lock_guard<std::mutex> l(st().m);
        if(contains(st().videoFds, fd)) return 0;
    }
    return ::flock(fd, op);
}
int hookV4l2Open(const char* path) {
    if(!isPath(path, kVideoNode)) return fail(ENODEV);
    const int fd = newNodeFd();
    if(fd < 0) return fd;
    std::lock_guard<std::mutex> l(st().m);
    st().videoFds.push_back(fd);
    return fd;
}
int hookV4l2Close(int fd) {
    return hookClose(fd);
}
int hookV4l2Ioctl(int fd, unsigned long req, void* arg) {
    auto& s = st();
    std::unique_lock<std::mutex> l(s.m);
    if(!contains(s.videoFds, fd)) {
        l.unlock();
        return ::ioctl(fd, req, arg);
    }
    const int r = videoIoctl(s, fd, req, arg);
    const bool closeFlash = std::exchange(s.flashCloseRequested, false);
    l.unlock();
    if(closeFlash) flashSession().close();
    return r;
}
int hookV4l2Munmap(void* addr, size_t len) {
    return hookMunmap(addr, len);
}
char gMediaDevice;
void* hookMediaDeviceNew(const char* devnode) {
    return isPath(devnode, kMediaNode) ? &gMediaDevice : nullptr;
}
int hookMediaDeviceEnumerate(void* media) {
    return media == &gMediaDevice ? 0 : -ENODEV;
}
unsigned hookMediaGetEntitiesCount(void* media) {
    return media == &gMediaDevice ? static_cast<unsigned>(st().entities.size()) : 0;
}
void* hookMediaGetEntity(void* media, unsigned index) {
    auto& entities = st().entities;
    return media == &gMediaDevice && index < entities.size() ? &entities[index] : nullptr;
}
void* hookMediaGetEntityByName(void* media, const char* name) {
    return media == &gMediaDevice && name != nullptr ? findEntity(name) : nullptr;
}
const media_entity_desc* hookMediaEntityGetInfo(void* entity) {
    for(const auto& e : st().entities)
        if(&e == entity) return &e.desc;
    return nullptr;
}
int hookMediaParseSetupLink(void* media, const char* p, char** endp) {
    if(endp != nullptr) *endp = const_cast<char*>(p);
    const char* end = p != nullptr ? std::strchr(p, ']') : nullptr;
    if(media != &gMediaDevice || end == nullptr) return -EINVAL;
    const std::string link(p, end + 1);
    size_t pos = 0;
    for(int side = 0; side < 2; side++) {
        pos = link.find_first_of("'\"", pos);
        const size_t close = pos == std::string::npos ? pos : link.find(link[pos], pos + 1);
        if(close == std::string::npos || findEntity(link.substr(pos + 1, close - pos - 1)) == nullptr) {
            SEEK_LOG(warn, "Seek Eagle: SDK media link with an unknown entity: {}", link);
            return -ENOENT;
        }
        pos = close + 1;
    }
    if(endp != nullptr) *endp = const_cast<char*>(end + 1);
    SEEK_LOG(info, "Seek Eagle: SDK media link {}", link);
    return 0;
}
void hookMediaDeviceUnref(void*) {}
void hookMediaDebugSetHandler(void*, void*, void*) {}
int hookSubdevParseSetupFormats(void* media, int, const char* formats) {
    if(media != &gMediaDevice) return -ENODEV;
    unsigned width = 0, height = 0;
    const char* size = formats != nullptr ? std::strchr(formats, '/') : nullptr;
    const bool flash = size != nullptr && std::sscanf(size + 1, "%ux%u", &width, &height) == 2 && width == kFlashPassthroughWidth;
    SEEK_LOG(info, "Seek Eagle: SDK sub-device formats {}", formats ? formats : "");
    if(!flash) {
        flashSession().close();
        return 0;
    }
    return flashSession().open(st().cameraId, st().csiPhy, st().flashSensorMode) ? 0 : -EINVAL;
}

int hookReadFlashRegion(void* ctx, uint32_t addr, uint8_t* out, uint32_t len, void* setup, void* setupArg, uint32_t* windows, uint32_t maxWindows,
                        uint32_t* nWindows) {
    auto& s = st();
    {
        std::unique_lock<std::mutex> l(s.m);
        s.flashReadRows = (len + kFlashWireWidth - 1) / kFlashWireWidth;
        s.cv.wait_for(l, kFlashWarmup, [&s] { return s.flashInAtOpen == UINT64_MAX || s.nFlashIn > s.flashInAtOpen; });
    }
    const auto t0 = std::chrono::steady_clock::now();
    int r = 0, attempts = 0;
    while(true) {
        r = s.sdk.readFlashRegion(ctx, addr, out, len, setup, setupArg, windows, maxWindows, nWindows);
        if(r != 0 || nWindows == nullptr || *nWindows == 0 || ++attempts >= kFlashReadAttempts) break;
        std::lock_guard<std::mutex> l(s.m);
        if(s.flashInAtOpen == UINT64_MAX) break;  // no flash session
    }
    SEEK_LOG(info,
             "Seek Eagle: flash 0x{:06x}: {} bytes read in {} ms ({} repeats), {} of them left for I2C (status {})",
             addr,
             len,
             std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count(),
             attempts,
             nWindows ? std::min<uint64_t>(uint64_t{*nWindows} * kFlashPassthroughWidth, len) : 0,
             r);
    return r;
}

void loadStoredFsc() {
    auto& s = st();
    auto* camera = static_cast<uint8_t*>(s.camera);
    if(s.sdk.readFsc == nullptr || camera == nullptr) return;
    void* io = *reinterpret_cast<void**>(camera + kCameraIo);
    void* engine = *reinterpret_cast<void**>(camera + kCameraEngine);
    void* frame = *reinterpret_cast<void**>(camera + kCameraFscFrame);
    if(io == nullptr || engine == nullptr || frame == nullptr) return;
    const auto t0 = std::chrono::steady_clock::now();
    const int r = s.sdk.readFsc(io, kFscId, frame);
    if(r == kErrorFileDoesNotExist) return;
    struct {
        const void* data;
        uint32_t width, height, bytesPerPixel, channels;
    } map{s.sdk.frameGetData(frame), static_cast<uint32_t>(s.sdk.frameGetWidth(frame)), static_cast<uint32_t>(s.sdk.frameGetHeight(frame)), 2, 1};
    static_assert(sizeof(map) == 24, "the engine checks the size of its FSC map setting");
    const int e = r == 0 ? s.sdk.engineSet(engine, kEngineFscMap, &map, sizeof(map)) : -1;
    if(r != 0 || e != 0) {
        SEEK_LOG(warn, "Seek Eagle: stored flat scene correction not loaded (read {}, engine {})", r, e);
        return;
    }
    SEEK_LOG(info,
             "Seek Eagle: stored flat scene correction loaded ({}x{}) in {} ms",
             map.width,
             map.height,
             std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count());
}

int hookFlashReadRegion(void* fpa, uint32_t region, uint32_t fromSensor, uint8_t* buf, uint32_t offset, uint32_t size) {
    const int r = st().sdk.flashReadRegion(fpa, region, fromSensor, buf, offset, size);
    if(region == 8 && (fromSensor & 0xFFU) == 0) loadStoredFsc();
    return r;
}

uint32_t crc32(const void* data, size_t n) {
    const auto* d = static_cast<const uint8_t*>(data);
    uint32_t c = 0xFFFFFFFFU;
    for(size_t i = 0; i < n; i++) {
        c ^= d[i];
        for(int k = 0; k < 8; k++) c = (c >> 1U) ^ (0xEDB88320U & (0U - (c & 1U)));
    }
    return ~c;
}
std::optional<std::vector<uint8_t>> readBytes(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if(!in) return std::nullopt;
    return std::vector<uint8_t>(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}
bool writeBytes(const std::string& path, const void* data, size_t n) {
    const std::string tmp = path + ".tmp";
    const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if(fd < 0) return false;
    const bool ok = ::write(fd, data, n) == static_cast<ssize_t>(n) && ::fsync(fd) == 0;
    ::close(fd);
    return ok && ::rename(tmp.c_str(), path.c_str()) == 0;
}
bool allErased(const uint8_t* d, size_t n) {
    return std::all_of(d, d + n, [](uint8_t b) { return b == 0xFF; });
}
void noteFlashActivity() {
    auto& s = st();
    std::lock_guard<std::mutex> l(s.m);
    s.lastI2c = std::chrono::steady_clock::now();
}

class CoreFlash {
   public:
    using Reg = std::pair<uint16_t, uint8_t>;
    explicit CoreFlash(const std::string& device) : fd(::open(device.c_str(), O_RDWR | O_CLOEXEC)) {}
    ~CoreFlash() {
        end();
        if(fd >= 0) ::close(fd);
    }
    CoreFlash(const CoreFlash&) = delete;
    CoreFlash& operator=(const CoreFlash&) = delete;
    std::string begin() {
        if(fd < 0) return "cannot open the I2C device";
        for(size_t i = 0; i < kSaved.size(); i++) {
            if(!get(kSaved[i], &saved[i], 1)) return "no answer from the flash controller";
        }
        began = answered = true;
        std::array<uint8_t, 6> v{};
        bool ok = command(0x9F, 3);
        std::copy_n(window.begin(), 3, v.begin());
        constexpr std::array<uint8_t, 3> kStatus{0x05, 0x35, 0x15};
        for(size_t k = 0; ok && k < kStatus.size(); k++) {
            ok = command(kStatus[k], 1);
            v[3 + k] = window[0];
        }
        if(!ok || v[0] != 0xEF || v[1] != 0x60 || v[2] != 0x15 || (v[3] & 0xFDU) != 0 || v[4] != 0x02 || (v[5] & 0x04U) != 0) {
            return fmt::format("unexpected flash: ID {:02x}{:02x}{:02x}, status {:02x} {:02x} {:02x}", v[0], v[1], v[2], v[3], v[4], v[5]);
        }
        return {};
    }
    bool answers() const {
        return answered;
    }
    void end() {
        if(!began || dataPending) return;
        for(size_t i = 0; i < kSaved.size(); i++) (void)put(kSaved[i], {saved[i]});
        began = false;
    }
    bool read(uint32_t addr, uint8_t* out, size_t n) {
        if(!put(0x5000, {0x03}) || !put(0x5004, {0}) || !put(0x5015, {0}) || !put(0x5016, {2}) || !put(0x5019, {3}) || !put(0x501b, {0}) || !put(0x501d, {0})) {
            return false;
        }
        uint8_t len = 0;
        for(size_t off = 0; off < n; off += 16) {
            const auto l = static_cast<uint8_t>(std::min<size_t>(16, n - off));
            if(l != len && !put(0x501a, {l})) return false;
            len = l;
            if(!address(addr + static_cast<uint32_t>(off)) || !put(0x5017, {1}) || !done(50)) return false;
            std::memcpy(out + off, window.data(), l);
        }
        return true;
    }
    bool eraseSector(uint32_t addr) {
        return writeEnable() && put(0x5000, {0x20}) && put(0x5015, {2}) && put(0x501c, {1}) && put(0x5016, {4}) && put(0x5019, {3}) && address(addr)
               && put(0x501b, {0}) && put(0x501a, {0}) && put(0x5017, {1}) && done(100) && put(0x501c, {0}) && idle(1000);
    }
    bool program(uint32_t addr, const uint8_t* data, size_t n) {
        if(!puts({{0x5000, 0x06}, {0x5015, 0}, {0x5016, 0}, {0x5019, 0}, {0x501a, 0}, {0x501b, 0}, {0x5017, 1}}) || !done(50)
           || !puts({{0x5000, 0x32},
                     {0x5015, 2},
                     {0x501c, 1},
                     {0x5016, 4},
                     {0x5019, 3},
                     {0x5001, static_cast<uint8_t>(addr & 0xFFU)},
                     {0x5002, static_cast<uint8_t>((addr >> 8U) & 0xFFU)},
                     {0x5003, static_cast<uint8_t>(addr >> 16U)},
                     {0x501b, static_cast<uint8_t>(n >> 8U)},
                     {0x501a, static_cast<uint8_t>(n & 0xFFU)},
                     {0x5017, 1}})) {
            return false;
        }
        dataPending = true;
        std::vector<i2c_msg> msgs;
        for(size_t off = 0; off < n; off += 8) {
            msgs.push_back(
                i2c_msg{static_cast<__u16>(kSensorI2cAddress), 0, static_cast<__u16>(std::min<size_t>(8, n - off)), const_cast<uint8_t*>(data + off)});
        }
        i2c_rdwr_ioctl_data t{msgs.data(), static_cast<__u32>(msgs.size())};
        if(::ioctl(fd, I2C_RDWR, &t) < 0) return false;
        dataPending = false;
        if(!done(100)
           || !puts({{0x501c, 0}, {0x5004, 0}, {0x501d, 0}, {0x5000, 0x05}, {0x5015, 0}, {0x5016, 2}, {0x5019, 0}, {0x501a, 1}, {0x501b, 0}, {0x5017, 1}})
           || !done(50)) {
            return false;
        }
        return busyWait(100);
    }

   private:
    static constexpr std::array<uint16_t, 9> kSaved{0x5000, 0x5004, 0x5015, 0x5016, 0x5019, 0x501a, 0x501b, 0x501c, 0x501d};
    bool put(uint16_t reg, std::initializer_list<uint8_t> v) {
        if(dataPending || v.size() > 3) return false;
        std::array<uint8_t, 5> b{static_cast<uint8_t>(reg >> 8U), static_cast<uint8_t>(reg & 0xFFU)};
        std::copy(v.begin(), v.end(), b.begin() + 2);
        i2c_msg msg{static_cast<__u16>(kSensorI2cAddress), 0, static_cast<__u16>(2 + v.size()), b.data()};
        i2c_rdwr_ioctl_data t{&msg, 1};
        return ::ioctl(fd, I2C_RDWR, &t) >= 0;
    }
    bool puts(std::initializer_list<Reg> regs) {
        if(dataPending) return false;
        std::vector<std::array<uint8_t, 3>> bufs;
        bufs.reserve(regs.size());
        for(const auto& [reg, v] : regs) bufs.push_back({static_cast<uint8_t>(reg >> 8U), static_cast<uint8_t>(reg & 0xFFU), v});
        std::vector<i2c_msg> msgs;
        for(auto& b : bufs) msgs.push_back(i2c_msg{static_cast<__u16>(kSensorI2cAddress), 0, 3, b.data()});
        i2c_rdwr_ioctl_data t{msgs.data(), static_cast<__u32>(msgs.size())};
        return ::ioctl(fd, I2C_RDWR, &t) >= 0;
    }
    bool get(uint16_t reg, uint8_t* out, size_t n) {
        return !dataPending && i2c_eeprom_read(fd, kSensorI2cAddress, out, n, reg).empty();
    }
    bool address(uint32_t addr) {
        return put(0x5001, {static_cast<uint8_t>(addr & 0xFFU), static_cast<uint8_t>((addr >> 8U) & 0xFFU), static_cast<uint8_t>(addr >> 16U)});
    }
    bool done(int budgetMs) {
        const auto t0 = std::chrono::steady_clock::now();
        while(get(0x5005, window.data(), window.size())) {
            if((window[19] & 1U) != 0) return true;
            if(std::chrono::steady_clock::now() - t0 > std::chrono::milliseconds(budgetMs)) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return false;
    }
    bool command(uint8_t op, uint8_t n) {
        return put(0x5004, {0}) && put(0x501d, {0}) && put(0x5000, {op}) && put(0x5015, {0}) && put(0x5016, {2}) && put(0x5019, {0}) && put(0x501a, {n})
               && put(0x501b, {0}) && put(0x5017, {1}) && done(50);
    }
    bool writeEnable() {
        return put(0x5000, {0x06}) && put(0x5015, {0}) && put(0x5016, {0}) && put(0x5019, {0}) && put(0x501a, {0}) && put(0x501b, {0}) && put(0x5017, {1})
               && done(50);
    }
    bool busyWait(int budgetMs) {
        const auto t0 = std::chrono::steady_clock::now();
        while((window[0] & 1U) != 0) {
            if(std::chrono::steady_clock::now() - t0 > std::chrono::milliseconds(budgetMs)) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            if(!put(0x5017, {1}) || !done(50)) return false;
        }
        return true;
    }
    bool idle(int budgetMs) {
        return command(0x05, 1) && busyWait(budgetMs);
    }
    int fd;
    bool began{false};
    bool answered{false};
    bool dataPending{false};
    std::array<uint8_t, 20> window{};
    std::array<uint8_t, kSaved.size()> saved{};
};

struct FlashFscHeader {
    std::array<uint8_t, 8> magic;
    uint32_t length;
    uint32_t crc;
    uint32_t headerCrc;
    uint32_t complete;
};
static_assert(sizeof(FlashFscHeader) == 24, "the header in the flash");
static_assert(kFlashFscAddr % kFlashSector == 0 && kFlashNextRegionAddr % kFlashSector == 0 && kFlashFscAddr + kFlashFscLength <= kFlashNextRegionAddr,
              "the erase stays in region 9");
std::optional<FlashFscHeader> flashFscHeader(const uint8_t* raw) {
    FlashFscHeader h{};
    std::memcpy(&h, raw, sizeof h);
    if(h.magic != kFlashFscMagic || h.headerCrc != crc32(&h, offsetof(FlashFscHeader, headerCrc)) || h.length == 0
       || h.length > kFlashFscLength - kFlashFscData) {
        return std::nullopt;
    }
    return h;
}
std::string flashFscState(std::optional<uint32_t> crc) {
    return crc ? fmt::format("crc32 {:08x}\n", *crc) : std::string("blank\n");
}
void* reopenFpa(void* fpa, const char* device) {
    auto& s = st();
    if(fpa != nullptr) s.sdk.fpaClose(fpa);
    return s.sdk.fpaOpen(device);
}
bool readFlashFsc(void* fpa, uint32_t offset, void* out, uint32_t n) {
    return st().sdk.flashReadRegion(fpa, kFlashFscRegion, 1, static_cast<uint8_t*>(out), offset, n) == 0;
}

bool syncFlashFsc(void*& fpa, const char* device) {
    auto& s = st();
    std::array<uint8_t, 12> cid{};
    if(s.sdk.fpaGetCid(fpa, cid.data()) != 0) return false;
    const std::string dir =
        fmt::format("{}/.seekthermal/cache/{:02X}{:02X}{:02X}{:02X}{:02X}{:02X}", kSeekHome, cid[0], cid[2], cid[4], cid[6], cid[8], cid[10]);
    const std::string fscFile = dir + "/fsc0.bin", stateFile = dir + "/fsc0.flash";
    const auto file = readBytes(fscFile);
    const auto known = readBytes(stateFile);
    const std::string knownState = known ? std::string(known->begin(), known->end()) : std::string();
    const std::string want = flashFscState(file ? std::optional<uint32_t>(crc32(file->data(), file->size())) : std::nullopt);
    if(knownState == want || knownState == "failed " + want) return false;
    const auto t0 = std::chrono::steady_clock::now();
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    const auto save = [&stateFile](const std::string& state) { writeBytes(stateFile, state.data(), state.size()); };
    const auto reopen = [&]() {
        fpa = reopenFpa(fpa, device);
        return fpa != nullptr;
    };
    const auto skip = [](const std::string& why) {
        SEEK_LOG(warn, "Seek Eagle: the flat scene correction copy in the camera module's flash is not checked or changed: {}", why);
        return true;
    };
    const auto refuse = [&](const std::string& why) {
        save("failed " + want);
        return skip(why);
    };
    if(file && (file->empty() || file->size() > kFlashFscLength - kFlashFscData)) {
        refuse(fmt::format("fsc0.bin has {} bytes", file->size()));
        return false;
    }
    if(s.sdk.calFlashAddr(kFlashFscRegion) != kFlashFscAddr || s.sdk.calFlashLength(kFlashFscRegion) != kFlashFscLength
       || s.sdk.calFlashAddr(kFlashFscRegion + 1) != kFlashNextRegionAddr) {
        refuse("unexpected flash map");
        return false;
    }
    enum class Action { Write, Erase, Restore } action{};
    FlashFscHeader h{};
    bool ours = false;
    {
        CoreFlash f(s.i2cDevice);
        if(const auto why = f.begin(); !why.empty()) return f.answers() ? refuse(why) : skip(why);
        std::array<uint8_t, sizeof(FlashFscHeader)> raw{};
        if(!f.read(kFlashFscAddr, raw.data(), raw.size())) return skip("the flash does not answer");
        const auto header = flashFscHeader(raw.data());
        ours = header.has_value();
        if(ours) h = *header;
        const std::string held = flashFscState(ours && h.complete == 0 ? std::optional<uint32_t>(h.crc) : std::nullopt);
        if(held == want) {
            save(held);
            return true;
        }
        if(file) {
            if(!ours) {
                uint32_t crc9 = UINT32_MAX;
                if(!f.read(s.sdk.calFlashAddr(0) + kGeneralParamsCrcs + 4 * kFlashFscRegion, reinterpret_cast<uint8_t*>(&crc9), sizeof crc9)) {
                    return skip("the flash does not answer");
                }
                if(crc9 != 0) return refuse(fmt::format("its slot holds other data (general-params CRC {:#x})", crc9));
            }
            action = Action::Write;
        } else {
            action = knownState == held || knownState == "failed " + held ? Action::Erase : Action::Restore;
        }
    }
    std::vector<uint8_t> buf;
    if(action == Action::Restore) {
        buf.resize(h.length);
        const bool ok = readFlashFsc(fpa, kFlashFscData, buf.data(), h.length) && crc32(buf.data(), buf.size()) == h.crc;
        if(ok && writeBytes(fscFile, buf.data(), buf.size())) {
            save(flashFscState(h.crc));
            SEEK_LOG(info, "Seek Eagle: flat scene correction restored from the camera module's flash ({}, {} bytes)", fscFile, buf.size());
            return true;
        }
        return refuse(ok ? fmt::format("cannot write {}", fscFile) : std::string("the copy does not read back intact"));
    }
    if(action == Action::Write) {
        SEEK_LOG(info, "Seek Eagle: copying the stored flat scene correction ({} bytes) to the camera module's flash, about a minute", file->size());
    }
    if(action == Action::Write && !ours) {
        buf.resize(kFlashFscLength);
        if(!readFlashFsc(fpa, 0, buf.data(), kFlashFscLength) || !allErased(buf.data(), buf.size())) return refuse("its slot is not blank");
        if(!reopen()) return true;
    }
    {
        CoreFlash f(s.i2cDevice);
        if(const auto why = f.begin(); !why.empty()) return f.answers() ? refuse(why) : skip(why);
        bool ok = true;
        for(uint32_t a = kFlashNextRegionAddr; ok && a > kFlashFscAddr;) {
            a -= kFlashSector;
            ok = f.eraseSector(a);
            noteFlashActivity();
        }
        if(action == Action::Write) {
            FlashFscHeader n{kFlashFscMagic, static_cast<uint32_t>(file->size()), crc32(file->data(), file->size()), 0, UINT32_MAX};
            n.headerCrc = crc32(&n, offsetof(FlashFscHeader, headerCrc));
            ok = ok && f.program(kFlashFscAddr, reinterpret_cast<const uint8_t*>(&n), sizeof n);
            for(size_t off = 0; ok && off < file->size(); off += kFlashPage) {
                ok =
                    f.program(kFlashFscAddr + kFlashFscData + static_cast<uint32_t>(off), file->data() + off, std::min<size_t>(kFlashPage, file->size() - off));
                noteFlashActivity();
            }
            const std::array<uint8_t, 4> zero{};
            ok = ok && f.program(kFlashFscAddr + offsetof(FlashFscHeader, complete), zero.data(), zero.size());
        }
    }
    if(!reopen()) return true;
    buf.assign(action == Action::Write ? kFlashFscData + file->size() : kFlashFscLength, 0);
    bool ok = readFlashFsc(fpa, 0, buf.data(), static_cast<uint32_t>(buf.size()));
    if(action == Action::Write) {
        const auto back = ok ? flashFscHeader(buf.data()) : std::nullopt;
        ok = back && back->complete == 0 && back->length == file->size() && std::equal(file->begin(), file->end(), buf.begin() + kFlashFscData);
    } else {
        ok = ok && allErased(buf.data(), buf.size());
    }
    if(!ok) return refuse(action == Action::Write ? "the copy written does not read back" : "the erased copy does not read back blank");
    save(want);
    SEEK_LOG(info,
             "Seek Eagle: flat scene correction {} the camera module's flash in {:.1f} s",
             action == Action::Write ? fmt::format("copied ({} bytes) to", file->size()) : std::string("copy erased from"),
             std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return true;
}
void* hookFpaOpen(const char* device) {
    auto& s = st();
    void* fpa = s.sdk.fpaOpen(device);
    if(fpa != nullptr && s.sdk.readFsc != nullptr && syncFlashFsc(fpa, device)) {
        fpa = reopenFpa(fpa, device);
    }
    return fpa;
}
size_t patchImports(void* handle, const std::vector<std::pair<const char*, void*>>& hooks, std::vector<std::string>& patched) {
    link_map* lm = nullptr;
    if(dlinfo(handle, RTLD_DI_LINKMAP, &lm) != 0 || lm == nullptr) return 0;
    const ElfW(Addr) base = lm->l_addr;
    auto ptr = [base](ElfW(Addr) v) { return v < base ? v + base : v; };
    const ElfW(Rela)* jmprel = nullptr;
    size_t pltRelSize = 0;
    const ElfW(Sym)* symtab = nullptr;
    const char* strtab = nullptr;
    for(const ElfW(Dyn)* d = lm->l_ld; d->d_tag != DT_NULL; d++) {
        if(d->d_tag == DT_JMPREL) jmprel = reinterpret_cast<const ElfW(Rela)*>(ptr(d->d_un.d_ptr));
        if(d->d_tag == DT_PLTRELSZ) pltRelSize = d->d_un.d_val;
        if(d->d_tag == DT_SYMTAB) symtab = reinterpret_cast<const ElfW(Sym)*>(ptr(d->d_un.d_ptr));
        if(d->d_tag == DT_STRTAB) strtab = reinterpret_cast<const char*>(ptr(d->d_un.d_ptr));
    }
    if(jmprel == nullptr || symtab == nullptr || strtab == nullptr) return 0;
    const uintptr_t page = static_cast<uintptr_t>(getpagesize());
    for(size_t i = 0; i < pltRelSize / sizeof(ElfW(Rela)); i++) {
        const auto& r = jmprel[i];
        if(ELF64_R_TYPE(r.r_info) != R_AARCH64_JUMP_SLOT) continue;
        const char* name = strtab + symtab[ELF64_R_SYM(r.r_info)].st_name;
        for(const auto& h : hooks) {
            if(std::strcmp(name, h.first) != 0) continue;
            auto** slot = reinterpret_cast<void**>(base + r.r_offset);
            const uintptr_t pageStart = reinterpret_cast<uintptr_t>(slot) & ~(page - 1);
            if(mprotect(reinterpret_cast<void*>(pageStart), page, PROT_READ | PROT_WRITE) != 0) return 0;
            *slot = h.second;
            patched.emplace_back(name);
            break;
        }
    }
    return patched.size();
}

template <typename... A>
void sdkSet(void* camera, const char* name, A... args) {
    auto& s = st();
    auto* fn = reinterpret_cast<int (*)(void*, A...)>(dlsym(s.sdk.handle, name));
    if(fn == nullptr) {
        SEEK_LOG(error, "Seek Eagle: the Seek SDK has no {}", name);
        return;
    }
    const int r = fn(camera, args...);
    if(r != 0) SEEK_LOG(warn, "Seek Eagle: {} failed: {}", name, s.sdk.errorGetStr(r));
}

void loadPalette(void* camera, int palette) {
    auto& s = st();
    std::array<uint32_t, 256> bgra{};  // seekcamera_color_palette_data_t; the SDK takes exactly its size in bytes
    auto* get = reinterpret_cast<int (*)(void*, int, uint32_t*, size_t)>(dlsym(s.sdk.handle, "seekcamera_get_color_palette_data"));
    const int r = get != nullptr ? get(camera, palette, bgra.data(), sizeof(bgra)) : -1;
    if(r != 0) SEEK_LOG(warn, "Seek Eagle: no colors of palette {}, the linear AGC is gray", palette);
    for(size_t i = 0; i < bgra.size(); i++) {
        const float b = r == 0 ? (bgra[i] & 0xFFU) : i, g = r == 0 ? ((bgra[i] >> 8U) & 0xFFU) : i, red = r == 0 ? ((bgra[i] >> 16U) & 0xFFU) : i;
        s.paletteYuv[i] = {static_cast<uint8_t>(std::lround(16 + (65.481f * red + 128.553f * g + 24.966f * b) / 255)),
                           static_cast<uint8_t>(std::lround(128 + (-37.797f * red - 74.203f * g + 112.0f * b) / 255)),
                           static_cast<uint8_t>(std::lround(128 + (112.0f * red - 93.786f * g - 18.214f * b) / 255))};
    }
}

void runFsc(int eagle, void* camera, dai::ThermalConfig::ThermalFSCAction action) {
    AsEagle e(eagle);
    auto& s = st();
    const bool store = action == dai::ThermalConfig::ThermalFSCAction::STORE;
    const auto t0 = std::chrono::steady_clock::now();
    if(store) {
        sdkSet(camera, "seekcamera_set_flat_scene_correction_store_mode", kFscStoreHostOnly);
        sdkSet(camera, "seekcamera_store_flat_scene_correction", kFscId, MemoryAccessCallback{nullptr}, static_cast<void*>(nullptr));
    }
    sdkSet(camera, "seekcamera_capture_session_stop");
    if(!store) sdkSet(camera, "seekcamera_delete_flat_scene_correction", kFscId, MemoryAccessCallback{nullptr}, static_cast<void*>(nullptr));
    const int r = s.sdk.captureSessionStart(camera, kFormats);
    sdkSet(camera, "seekcamera_shutter_trigger");
    std::array<char, 512> path{};
    sdkSet(camera, "seekcamera_get_flat_scene_correction_path", kFscId, path.data(), path.size());
    SEEK_LOG(info,
             "Seek Eagle: flat scene correction {} ({}) in {} ms, capture session restart: {}{}",
             store ? "stored" : "cleared",
             path.data(),
             std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count(),
             s.sdk.errorGetStr(r),
             s.sdk.readFsc == nullptr ? ""
             : store                  ? "; its copy in the camera module's flash is written at the next connection, which takes about a minute longer"
                                      : "; its copy in the camera module's flash is erased at the next connection");
    s.fscBusy = false;
}

struct RoiPixels {
    float left, top, right, bottom;
    bool clipped;
};
std::optional<RoiPixels> roiPixels(const dai::Rect& roi, uint32_t width, uint32_t height) {  // std::nullopt: not finite, or no pixel in the output
    const auto r = roi.denormalize(static_cast<int>(width), static_cast<int>(height));
    if(!std::isfinite(r.x + r.y + r.width + r.height)) return std::nullopt;
    const auto w = static_cast<float>(width), h = static_cast<float>(height);
    RoiPixels p{std::clamp(r.x, 0.0f, w), std::clamp(r.y, 0.0f, h), std::clamp(r.x + r.width, 0.0f, w), std::clamp(r.y + r.height, 0.0f, h), false};
    if(p.right - p.left < 1.0f || p.bottom - p.top < 1.0f) return std::nullopt;
    p.clipped = p.left != r.x || p.top != r.y || p.right != r.x + r.width || p.bottom != r.y + r.height;
    return p;
}

void sanitize(dai::ThermalConfig& c) {  // drops the values outside their field's documented range, with a warning
    const auto inRange = [](auto& field, const char* name, double lo, double hi) {
        if(!field || (std::isfinite(static_cast<double>(*field)) && *field >= lo && *field <= hi)) return;
        SEEK_LOG(warn, "Seek Eagle: ThermalConfig {} {} is outside {}-{}, ignored", name, static_cast<double>(*field), lo, hi);
        field.reset();
    };
    const auto finite = [](std::optional<float>& field, const char* name) {
        if(!field || std::isfinite(*field)) return;
        SEEK_LOG(warn, "Seek Eagle: ThermalConfig {} is {}, ignored", name, *field);
        field.reset();
    };
    inRange(c.ambientParams.targetEmissivity, "ambientParams.targetEmissivity", 1, 128);
    finite(c.ambientParams.temperatureOffset, "ambientParams.temperatureOffset");
    inRange(c.imageParams.digitalDetailEnhanceLevel, "imageParams.digitalDetailEnhanceLevel", 0, 4);
    auto& agc = c.agcParams;
    finite(agc.linearMin, "agcParams.linearMin");
    finite(agc.linearMax, "agcParams.linearMax");
    auto& histEq = agc.histEq;
    inRange(histEq.plateau, "agcParams.histEq.plateau", 0, 1);
    inRange(histEq.gainLimit, "agcParams.histEq.gainLimit", 0, 256);
    inRange(histEq.gainLimitFactorYMin, "agcParams.histEq.gainLimitFactorYMin", 0, 1);
    inRange(histEq.gainLimitFactorXMax, "agcParams.histEq.gainLimitFactorXMax", 0, 65535);
    inRange(histEq.alphaTimeSeconds, "agcParams.histEq.alphaTimeSeconds", 0, 6);
    inRange(histEq.trimLeft, "agcParams.histEq.trimLeft", 0, 0.49);
    inRange(histEq.trimRight, "agcParams.histEq.trimRight", 0, 0.49);
    if(histEq.roi && !roiPixels(*histEq.roi, kOutputWidth, kOutputHeight)) {
        SEEK_LOG(warn, "Seek Eagle: ThermalConfig agcParams.histEq.roi is outside the {}x{} output, ignored", kOutputWidth, kOutputHeight);
        histEq.roi.reset();
    }
}

void setOrientation(void* camera, dai::ThermalConfig::ThermalImageOrientation orientation) {
    auto& s = st();
    s.flipH = orientation != dai::ThermalConfig::Mirror && orientation != dai::ThermalConfig::MirrorFlip;  // the SDK's frames are mirrored
    s.flipV = orientation == dai::ThermalConfig::Flip || orientation == dai::ThermalConfig::MirrorFlip;
    sdkSet(camera, "seekcamera_set_frame_flip_horizontal", s.flipH);  // the SDK flips its color frames only, onFrame() the others
    sdkSet(camera, "seekcamera_set_frame_flip_vertical", s.flipV);
}

void applyConfig(void* camera, const dai::ThermalConfig& c) {
    auto& s = st();
    const auto unsupported = [&s](bool set, const char* field) {
        if(set && s.warnedFields.insert(field).second) SEEK_LOG(warn, "Seek Eagle: ThermalConfig {} is not supported, ignored", field);
    };
    const auto& ambient = c.ambientParams;
    if(ambient.targetEmissivity) {
        sdkSet(camera, "seekcamera_set_scene_emissivity", std::min(*ambient.targetEmissivity / 128.0f, 0.99f));  // the Eagle refuses 1.0
    }
    if(ambient.temperatureOffset) sdkSet(camera, "seekcamera_set_thermography_offset", *ambient.temperatureOffset);
    unsupported(ambient.distance.has_value(), "ambientParams.distance");
    unsupported(ambient.reflectionTemperature.has_value(), "ambientParams.reflectionTemperature");
    unsupported(ambient.atmosphericTemperature.has_value(), "ambientParams.atmosphericTemperature");
    unsupported(ambient.atmosphericTransmittance.has_value(), "ambientParams.atmosphericTransmittance");
    unsupported(ambient.gainMode.has_value(), "ambientParams.gainMode");

    const auto& ffc = c.ffcParams;
    if(ffc.autoFFC) sdkSet(camera, "seekcamera_set_shutter_mode", *ffc.autoFFC ? kShutterModeAuto : kShutterModeManual);
    unsupported(ffc.minFFCInterval.has_value(), "ffcParams.minFFCInterval");
    unsupported(ffc.maxFFCInterval.has_value(), "ffcParams.maxFFCInterval");
    unsupported(ffc.autoFFCTempThreshold.has_value(), "ffcParams.autoFFCTempThreshold");
    unsupported(ffc.fallProtection.has_value(), "ffcParams.fallProtection");
    unsupported(ffc.minShutterInterval.has_value(), "ffcParams.minShutterInterval");
    unsupported(ffc.closeManualShutter.has_value(), "ffcParams.closeManualShutter");
    unsupported(ffc.antiFallProtectionThresholdHighGainMode.has_value(), "ffcParams.antiFallProtectionThresholdHighGainMode");
    unsupported(ffc.antiFallProtectionThresholdLowGainMode.has_value(), "ffcParams.antiFallProtectionThresholdLowGainMode");

    const auto& image = c.imageParams;
    if(image.colorPalette) {
        sdkSet(camera, "seekcamera_set_color_palette", static_cast<int>(*image.colorPalette));
        loadPalette(camera, static_cast<int>(*image.colorPalette));
    }
    if(image.orientation) setOrientation(camera, *image.orientation);
    if(image.digitalDetailEnhanceLevel)
        sdkSet(camera, "seekcamera_set_filter_state", kFilterSharpen, *image.digitalDetailEnhanceLevel > 0 ? kFilterEnabled : kFilterDisabled);
    if(image.gradientCorrection)
        sdkSet(camera, "seekcamera_set_filter_state", kFilterGradientCorrection, *image.gradientCorrection ? kFilterEnabled : kFilterDisabled);
    if(image.pipelineMode) sdkSet(camera, "seekcamera_set_pipeline_mode", static_cast<int>(*image.pipelineMode));
    unsupported(image.timeNoiseFilterLevel.has_value(), "imageParams.timeNoiseFilterLevel");
    unsupported(image.spatialNoiseFilterLevel.has_value(), "imageParams.spatialNoiseFilterLevel");
    unsupported(image.brightnessLevel.has_value(), "imageParams.brightnessLevel");
    unsupported(image.contrastLevel.has_value(), "imageParams.contrastLevel");

    const auto& agc = c.agcParams;
    if(agc.mode) {
        s.linearAgc = *agc.mode == dai::ThermalConfig::ThermalAGCMode::LINEAR;
        if(!s.linearAgc) sdkSet(camera, "seekcamera_set_agc_mode", static_cast<int>(*agc.mode));
    }
    if(agc.linearLockMode) s.linearLockMode = *agc.linearLockMode;
    const auto linearMin = agc.linearMin ? agc.linearMin : s.linearMin;
    const auto linearMax = agc.linearMax ? agc.linearMax : s.linearMax;
    if(linearMin && linearMax && *linearMin >= *linearMax) {
        SEEK_LOG(warn, "Seek Eagle: ThermalConfig agcParams.linearMin {} is not below linearMax {}, both ignored", *linearMin, *linearMax);
    } else {
        s.linearMin = linearMin;
        s.linearMax = linearMax;
    }
    const auto& histEq = agc.histEq;
    if(histEq.plateau) sdkSet(camera, "seekcamera_set_histeq_agc_plateau", *histEq.plateau);
    if(histEq.plateauRedistributionMode)
        sdkSet(camera, "seekcamera_set_histeq_agc_plateau_redistribution_mode", static_cast<int>(*histEq.plateauRedistributionMode));
    if(histEq.gainLimit) sdkSet(camera, "seekcamera_set_histeq_agc_gain_limit", *histEq.gainLimit);
    if(histEq.gainLimitFactorMode) sdkSet(camera, "seekcamera_set_histeq_agc_gain_limit_factor_mode", static_cast<int>(*histEq.gainLimitFactorMode));
    if(histEq.gainLimitFactorYMin) sdkSet(camera, "seekcamera_set_histeq_agc_gain_limit_factor_ymin", *histEq.gainLimitFactorYMin);
    if(histEq.gainLimitFactorXMax) sdkSet(camera, "seekcamera_set_histeq_agc_gain_limit_factor_xmax", *histEq.gainLimitFactorXMax);
    if(histEq.alphaTimeSeconds) sdkSet(camera, "seekcamera_set_histeq_agc_alpha_time_seconds", *histEq.alphaTimeSeconds);
    if(histEq.trimLeft) sdkSet(camera, "seekcamera_set_histeq_agc_trim_left", *histEq.trimLeft);
    if(histEq.trimRight) sdkSet(camera, "seekcamera_set_histeq_agc_trim_right", *histEq.trimRight);
    if(histEq.roi) {
        const auto r = roiPixels(*histEq.roi, s.outWidth, s.outHeight);
        if(!r) {
            SEEK_LOG(warn, "Seek Eagle: ThermalConfig agcParams.histEq.roi is outside the {}x{} output, ignored", s.outWidth, s.outHeight);
        } else {
            if(r->clipped) SEEK_LOG(warn, "Seek Eagle: ThermalConfig agcParams.histEq.roi clipped to the {}x{} output", s.outWidth, s.outHeight);
            sdkSet(camera, "seekcamera_set_histeq_agc_roi_left", static_cast<uint32_t>(r->left));
            sdkSet(camera, "seekcamera_set_histeq_agc_roi_top", static_cast<uint32_t>(r->top));
            sdkSet(camera, "seekcamera_set_histeq_agc_roi_width", static_cast<uint32_t>(r->right - r->left));
            sdkSet(camera, "seekcamera_set_histeq_agc_roi_height", static_cast<uint32_t>(r->bottom - r->top));
        }
    }
    if(histEq.roiEnable) sdkSet(camera, "seekcamera_set_histeq_agc_roi_enable", *histEq.roiEnable);

    const auto& fsc = c.fscParams;
    if(fsc.enable) sdkSet(camera, "seekcamera_set_filter_state", kFilterFlatSceneCorrection, *fsc.enable ? kFilterEnabled : kFilterDisabled);
}

void readDefaults(void* camera) {
    auto& s = st();
    if(std::exchange(s.defaultsTaken, true)) return;  // a reconnect could read the settings of the running pipeline
    for(size_t i = 0; i < kSdkSettings.size(); i++) {
        const std::string name = std::string("seekcamera_get_") + kSdkSettings[i].name;
        auto* get = reinterpret_cast<int (*)(void*, void*)>(dlsym(s.sdk.handle, name.c_str()));
        s.defaults[i] = 0;
        s.defaultsRead[i] = get != nullptr && get(camera, &s.defaults[i]) == 0;
        if(!s.defaultsRead[i]) SEEK_LOG(warn, "Seek Eagle: {} failed, a later setup keeps the value of the previous pipeline", name);
    }
    auto* getFilter = reinterpret_cast<int (*)(void*, int, int*)>(dlsym(s.sdk.handle, "seekcamera_get_filter_state"));
    for(size_t i = 0; i < kSdkFilters.size(); i++) {
        s.defaultFiltersRead[i] = getFilter != nullptr && getFilter(camera, kSdkFilters[i], &s.defaultFilters[i]) == 0;
    }
}

void restoreDefaults(void* camera) {
    auto& s = st();
    for(size_t i = 0; i < kSdkSettings.size(); i++) {
        if(!s.defaultsRead[i]) continue;
        const std::string name = std::string("seekcamera_set_") + kSdkSettings[i].name;
        const uint32_t value = s.defaults[i];
        if(kSdkSettings[i].type == 'f') {
            float f = 0;
            std::memcpy(&f, &value, sizeof(f));
            sdkSet(camera, name.c_str(), f);
        } else if(kSdkSettings[i].type == 'b') {
            sdkSet(camera, name.c_str(), value != 0);
        } else if(kSdkSettings[i].type == 'u') {
            sdkSet(camera, name.c_str(), value);
        } else {
            sdkSet(camera, name.c_str(), static_cast<int>(value));
        }
    }
    for(size_t i = 0; i < kSdkFilters.size(); i++) {
        if(s.defaultFiltersRead[i]) sdkSet(camera, "seekcamera_set_filter_state", kSdkFilters[i], s.defaultFilters[i]);
    }
    setOrientation(camera, dai::ThermalConfig::Normal);
    loadPalette(camera, s.defaultsRead[kSettingPalette] ? static_cast<int>(s.defaults[kSettingPalette]) : kColorPaletteWhiteHot);
    s.linearAgc = false;
    s.linearLockMode = dai::ThermalConfig::ThermalLinearAGCLockMode::AUTO;
    s.linearMin.reset();
    s.linearMax.reset();
    s.warnedFields.clear();
}

void overlay(nlohmann::json& to, const nlohmann::json& from) {
    for(auto it = from.begin(); it != from.end(); ++it) {
        if(it.value().is_object() && to[it.key()].is_object())
            overlay(to[it.key()], it.value());
        else if(!it.value().is_null())
            to[it.key()] = it.value();
    }
}
void queueConfig(State& s, dai::ThermalConfig config) {  // under s.m
    sanitize(config);
    if(std::exchange(config.ffcParams.triggerFFC, std::nullopt).value_or(false)) s.pendingTrigger = true;
    if(const auto action = std::exchange(config.fscParams.action, std::nullopt)) s.pendingFsc.push_back(*action);
    if(!s.pendingConfig) {
        s.pendingConfig = std::move(config);
        return;
    }
    nlohmann::json merged = *s.pendingConfig;
    overlay(merged, config);
    merged.get_to(*s.pendingConfig);
}
void onFrame(void* camera, void* cameraFrame, void* user) {
    AsEagle e(static_cast<int>(reinterpret_cast<intptr_t>(user)));
    auto& s = st();
    std::optional<dai::ThermalConfig> config;
    std::optional<dai::ThermalConfig::ThermalFSCAction> fsc;
    bool reset = false, trigger = false;
    Meta meta;
    {
        std::lock_guard<std::mutex> l(s.m);
        config = std::exchange(s.pendingConfig, std::nullopt);
        reset = std::exchange(s.resetPending, false);
        trigger = std::exchange(s.pendingTrigger, false);
        if(!s.pendingFsc.empty() && !s.fscBusy.exchange(true)) {  // the next one at a frame after this one ended
            fsc = s.pendingFsc.front();
            s.pendingFsc.pop_front();
        }
        meta = s.lastDequeued;
        s.nOut++;
    }
    if(reset) restoreDefaults(camera);
    if(config) applyConfig(camera, *config);
    if(trigger) sdkSet(camera, "seekcamera_shutter_trigger");
    if(fsc) std::thread(runFsc, tEagle, camera, *fsc).detach();
    std::lock_guard<std::mutex> p(s.publishMtx);
    if(!s.cb) return;
    const auto publish = [&](std::vector<uint8_t>&& out, size_t w, size_t h, const char* format, const char* output) {
        const int size = static_cast<int>(out.size());
        const size_t rowBytes = std::strcmp(format, "NV12") == 0 ? w : w * 2;
        std::string error;
        try {
            s.cb({std::make_shared<dai::VectorMemory>(std::move(out)),
                  static_cast<int>(w),
                  static_cast<int>(h),
                  size,
                  static_cast<int>(rowBytes),
                  static_cast<int>(h),
                  std::string(format),
                  meta.ts,
                  std::string(output),
                  meta.cam,
                  meta.seq,
                  !s.flipH,  // against Normal, the orientation the calibration is of
                  s.flipV});
            return;
        } catch(const std::exception& e) {
            error = e.what();
        } catch(...) {
            error = "unknown exception";
        }
        if(s.nPublishErrors++ == 0) SEEK_LOG(warn, "Seek Eagle: frame {} of the {} output not published: {}", meta.seq, output, error);
    };
    void* frame = nullptr;
    if(s.sdk.frameGetFrameByFormat(cameraFrame, kFormatThermographyFloat, &frame) != 0 || frame == nullptr) return;
    const size_t w = s.sdk.frameGetWidth(frame), h = s.sdk.frameGetHeight(frame);
    const size_t stride = std::max(s.sdk.frameGetLineStride(frame), w * sizeof(float));
    const auto* src = static_cast<const uint8_t*>(s.sdk.frameGetData(frame));
    if(src == nullptr || w == 0 || h == 0 || w % 2 != 0) return;
    s.outWidth = static_cast<uint32_t>(w);
    s.outHeight = static_cast<uint32_t>(h);
    const auto temperatureAt = [&](size_t x, size_t y) {  // x, y of the output frame
        return reinterpret_cast<const float*>(src + (s.flipV ? h - 1 - y : y) * stride)[s.flipH ? w - 1 - x : x];
    };
    if(s.publishTemperature) {
        std::vector<uint8_t> out(w * h * 2);
        auto* dst = reinterpret_cast<__fp16*>(out.data());
        for(size_t y = 0; y < h; y++)
            for(size_t x = 0; x < w; x++) dst[y * w + x] = static_cast<__fp16>(temperatureAt(x, y));
        publish(std::move(out), w, h, "GRAYF16", "temperature");
    }
    void* raw = nullptr;
    if(s.publishRaw && s.sdk.frameGetFrameByFormat(cameraFrame, kFormatPreAgc, &raw) == 0 && raw != nullptr && s.sdk.frameGetWidth(raw) == w
       && s.sdk.frameGetHeight(raw) == h && s.sdk.frameGetData(raw) != nullptr) {
        const auto* rsrc = static_cast<const uint8_t*>(s.sdk.frameGetData(raw));
        const size_t rstride = std::max(s.sdk.frameGetLineStride(raw), w * sizeof(uint16_t));
        std::vector<uint8_t> out(w * h * 2);
        auto* dst = reinterpret_cast<uint16_t*>(out.data());
        for(size_t y = 0; y < h; y++) {
            const auto* row = reinterpret_cast<const uint16_t*>(rsrc + (s.flipV ? h - 1 - y : y) * rstride);
            for(size_t x = 0; x < w; x++) dst[y * w + x] = row[s.flipH ? w - 1 - x : x];
        }
        publish(std::move(out), w, h, "RAW16", "raw");
    }
    if(!s.publishColor) return;
    std::vector<uint8_t> out(w * h * 2);
    if(s.linearAgc) {
        using LockMode = dai::ThermalConfig::ThermalLinearAGCLockMode;
        float lo = std::numeric_limits<float>::max(), hi = std::numeric_limits<float>::lowest();
        for(size_t y = 0; y < h; y++) {
            const auto* row = reinterpret_cast<const float*>(src + y * stride);
            const auto [mn, mx] = std::minmax_element(row, row + w);
            lo = std::min(lo, *mn);
            hi = std::max(hi, *mx);
        }
        if((s.linearLockMode == LockMode::MANUAL || s.linearLockMode == LockMode::MANUAL_MIN) && s.linearMin) lo = *s.linearMin;
        if((s.linearLockMode == LockMode::MANUAL || s.linearLockMode == LockMode::MANUAL_MAX) && s.linearMax) hi = *s.linearMax;
        const float scale = 255.0f / std::max(hi - lo, 0.01f);
        const auto level = [&](float t) { return static_cast<size_t>(std::clamp(std::lround((t - lo) * scale), 0L, 255L)); };
        for(size_t y = 0; y < h; y++) {
            for(size_t x = 0; x < w; x += 2) {
                const auto& a = s.paletteYuv[level(temperatureAt(x, y))];
                const auto& b = s.paletteYuv[level(temperatureAt(x + 1, y))];
                uint8_t* d = out.data() + (y * w + x) * 2;
                d[0] = a[0];
                d[1] = static_cast<uint8_t>((a[1] + b[1] + 1) / 2);
                d[2] = b[0];
                d[3] = static_cast<uint8_t>((a[2] + b[2] + 1) / 2);
            }
        }
    } else {
        void* color = nullptr;
        if(s.sdk.frameGetFrameByFormat(cameraFrame, kFormatColorYuy2, &color) != 0 || color == nullptr) return;
        const auto* csrc = static_cast<const uint8_t*>(s.sdk.frameGetData(color));
        const size_t cstride = std::max(s.sdk.frameGetLineStride(color), w * 2);
        if(csrc == nullptr || s.sdk.frameGetWidth(color) != w || s.sdk.frameGetHeight(color) != h) return;
        for(size_t y = 0; y < h; y++) std::memcpy(out.data() + y * w * 2, csrc + y * cstride, w * 2);
    }
    if(h % 2 != 0) return;
    std::vector<uint8_t> nv12(w * h * 3 / 2);
    uint8_t* uv = nv12.data() + w * h;
    for(size_t y = 0; y < h; y += 2) {
        const uint8_t* top = out.data() + y * w * 2;
        const uint8_t* bottom = top + w * 2;
        for(size_t x = 0; x < w; x += 2) {
            nv12[y * w + x] = top[x * 2];
            nv12[y * w + x + 1] = top[x * 2 + 2];
            nv12[(y + 1) * w + x] = bottom[x * 2];
            nv12[(y + 1) * w + x + 1] = bottom[x * 2 + 2];
            uv[y / 2 * w + x] = static_cast<uint8_t>((top[x * 2 + 1] + bottom[x * 2 + 1] + 1) / 2);
            uv[y / 2 * w + x + 1] = static_cast<uint8_t>((top[x * 2 + 3] + bottom[x * 2 + 3] + 1) / 2);
        }
    }
    publish(std::move(nv12), w, h, "NV12", "color");  // NV12, not the Seek SDK's YUY2: RVC4 ImageManip takes NV12
}
void onEvent(void* camera, int event, int status, void* user) {
    AsEagle e(static_cast<int>(reinterpret_cast<intptr_t>(user)));
    auto& s = st();
    auto* eventStr = reinterpret_cast<const char* (*)(int)>(dlsym(s.sdk.handle, "seekcamera_manager_get_event_str"));
    const char* name = eventStr != nullptr ? eventStr(event) : nullptr;
    const std::string eventName = name != nullptr ? std::string(name) : std::to_string(event);
    if(event == kEventDisconnect || event == kEventError) {
        SEEK_LOG(warn, "Seek Eagle: the Seek SDK reports {} ({}), the Thermal outputs get no frames", eventName, s.sdk.errorGetStr(status));
        return;
    }
    SEEK_LOG(info, "Seek Eagle: SDK event {} ({})", eventName, s.sdk.errorGetStr(status));
    if(event != kEventConnect) return;
    dai::ThermalConfig initialConfig;
    {
        std::lock_guard<std::mutex> l(s.m);
        s.camera = camera;
        initialConfig = s.initialConfig;
    }
    sanitize(initialConfig);
    if(initialConfig.ffcParams.autoFFC == false) {  // the SDK makes its first frame after a shutter cycle: manual shutter from the first frame on
        initialConfig.ffcParams.autoFFC.reset();
        dai::ThermalConfig manual;
        manual.ffcParams.autoFFC = false;
        std::lock_guard<std::mutex> l(s.m);
        if(s.pendingConfig) {  // the configs sent since the start win
            nlohmann::json merged = manual;
            overlay(merged, *s.pendingConfig);
            merged.get_to(manual);
        }
        s.pendingConfig = std::move(manual);
    }
    const auto startFailed = [&s](std::string why) {  // start() throws it; after the start (an SDK reconnect) it is only logged
        SEEK_LOG(error, "Seek Eagle: {}, the Thermal outputs get no frames", why);
        std::lock_guard<std::mutex> l(s.m);
        s.startError = std::move(why);
        s.cv.notify_all();
    };
    const int cb = s.sdk.registerFrameAvailableCallback(camera, onFrame, user);
    if(cb != 0) return startFailed(fmt::format("seekcamera_register_frame_available_callback failed: {}", s.sdk.errorGetStr(cb)));
    sdkSet(camera, "seekcamera_set_temperature_unit", kTemperatureUnitCelsius);
    sdkSet(camera, "seekcamera_set_color_palette", kColorPaletteWhiteHot);
    loadPalette(camera, kColorPaletteWhiteHot);
    setOrientation(camera, dai::ThermalConfig::Normal);
    readDefaults(camera);
    applyConfig(camera, initialConfig);
    const int r = s.sdk.captureSessionStart(camera, kFormats);
    if(r != 0) return startFailed(fmt::format("seekcamera_capture_session_start failed: {}", s.sdk.errorGetStr(r)));
    SEEK_LOG(info, "Seek Eagle: SDK capture session started (formats {:#x})", kFormats);
}

template <int I, auto Hook>
struct AsEagleHook;
template <int I, typename R, typename... A, R (*Hook)(A...)>
struct AsEagleHook<I, Hook> {
    static R call(A... a) {
        AsEagle e(I);
        return Hook(a...);
    }
};
template <int I, auto Hook>
void* bound() {
    return reinterpret_cast<void*>(&AsEagleHook<I, Hook>::call);
}
template <int I>
int openAs(const char* path, int flags, ...) {
    mode_t mode = 0;
    if(flags & (O_CREAT | O_TMPFILE)) {
        va_list ap;
        va_start(ap, flags);
        mode = va_arg(ap, mode_t);
        va_end(ap);
    }
    AsEagle e(I);
    return hookOpen(path, flags, mode);
}
template <int I, int (*Hook)(int, unsigned long, void*)>
int ioctlAs(int fd, unsigned long req, ...) {
    va_list ap;
    va_start(ap, req);
    void* arg = va_arg(ap, void*);
    va_end(ap);
    AsEagle e(I);
    return Hook(fd, req, arg);
}
template <int I>
int v4l2OpenAs(const char* path, int, ...) {
    AsEagle e(I);
    return hookV4l2Open(path);
}
template <int I>
std::vector<std::pair<const char*, void*>> hooksFor() {
    return {
        {"open", reinterpret_cast<void*>(&openAs<I>)},
        {"close", bound<I, hookClose>()},
        {"read", bound<I, hookRead>()},
        {"write", bound<I, hookWrite>()},
        {"ioctl", reinterpret_cast<void*>(&ioctlAs<I, hookIoctl>)},
        {"mmap", bound<I, hookMmap>()},
        {"munmap", bound<I, hookMunmap>()},
        {"opendir", bound<I, hookOpendir>()},
        {"readdir", bound<I, hookReaddir>()},
        {"closedir", bound<I, hookClosedir>()},
        {"__xstat", bound<I, hookXstat>()},
        {"access", bound<I, hookAccess>()},
        {"readlink", bound<I, hookReadlink>()},
        {"realpath", bound<I, hookRealpath>()},
        {"getenv", bound<I, hookGetenv>()},
        {"fopen", bound<I, hookFopen>()},
        {"fork", bound<I, hookFork>()},
        {"execl", reinterpret_cast<void*>(&hookExecl)},  // never runs (fork is faked), so it needs no Eagle
        {"waitpid", bound<I, hookWaitpid>()},
        {"flock", bound<I, hookFlock>()},
        {"v4l2_open", reinterpret_cast<void*>(&v4l2OpenAs<I>)},
        {"v4l2_close", bound<I, hookV4l2Close>()},
        {"v4l2_ioctl", reinterpret_cast<void*>(&ioctlAs<I, hookV4l2Ioctl>)},
        {"v4l2_munmap", bound<I, hookV4l2Munmap>()},
        {"media_device_new", bound<I, hookMediaDeviceNew>()},
        {"media_device_enumerate", bound<I, hookMediaDeviceEnumerate>()},
        {"media_get_entities_count", bound<I, hookMediaGetEntitiesCount>()},
        {"media_get_entity", bound<I, hookMediaGetEntity>()},
        {"media_get_entity_by_name", bound<I, hookMediaGetEntityByName>()},
        {"media_entity_get_info", bound<I, hookMediaEntityGetInfo>()},
        {"media_parse_setup_link", bound<I, hookMediaParseSetupLink>()},
        {"media_device_unref", bound<I, hookMediaDeviceUnref>()},
        {"media_debug_set_handler", bound<I, hookMediaDebugSetHandler>()},
        {"v4l2_subdev_parse_setup_formats", bound<I, hookSubdevParseSetupFormats>()},
        {"v4l2mod_read_flash_region", bound<I, hookReadFlashRegion>()},
        {"seekfpa_flash_read_region", bound<I, hookFlashReadRegion>()},
        {"seekfpa_open", bound<I, hookFpaOpen>()},
    };
}
template <int... I>
std::array<std::vector<std::pair<const char*, void*>>, kMaxEagles> hooksForAll(std::integer_sequence<int, I...>) {
    return {{hooksFor<I>()...}};
}
const std::vector<std::pair<const char*, void*>>& hooks(int eagle) {
    static const auto all = hooksForAll(std::make_integer_sequence<int, kMaxEagles>{});
    return all[eagle];
}

bool load() {
    auto& s = st();
    const auto failed = [&s](std::string why) {
        s.failure = std::move(why);
        return false;
    };
    std::error_code ec;
    const auto dir = std::filesystem::read_symlink("/proc/self/exe", ec).parent_path() / kPackageSubdir;
    const auto csi = DeviceTreeDiscovery::csiForSocket(static_cast<CameraBoardSocket>(s.socket));
    if(!csi) return failed(fmt::format("socket {} is not in the camera configuration", s.socket));
    s.csiPhy = static_cast<int>(*csi);
    const auto node = DeviceTreeDiscovery::sensorNode(*csi);
    if(node.empty()) return failed(fmt::format("no sensor node for CSI {} in the device tree", s.csiPhy));
    s.i2cDevice = i2cDeviceOf(*csi);
    if(s.i2cDevice.empty()) return failed(fmt::format("no I2C adapter for the CCI master of {}", node.string()));
    const auto reset = DeviceTreeDiscovery::resetGpio(node);
    if(!reset) return failed(fmt::format("no reset line for CSI {} in the device tree", s.csiPhy));
    std::tie(s.resetChipLabel, s.resetGpio) = *reset;
    s.entities = makeMediaGraph(s.i2cDevice);
    for(const char* stub : kStubLibs) {
        if(dlopen((dir / stub).c_str(), RTLD_NOW | RTLD_GLOBAL) == nullptr) {
            return failed(fmt::format("cannot load {}: {}", (dir / stub).string(), dlerror()));
        }
    }
    auto lib = dir / kSdkLib;
    if(tEagle > 0) {
        const auto copy = dir / (std::string(kSdkLib) + "." + std::to_string(tEagle));
        std::filesystem::copy_file(lib, copy, std::filesystem::copy_options::overwrite_existing, ec);
        if(ec) {
            return failed(fmt::format("cannot copy the Seek SDK to {}: {}", copy.string(), ec.message()));
        }
        lib = copy;
    }
    void* h = dlopen(lib.c_str(), RTLD_LAZY | RTLD_LOCAL);
    if(h == nullptr) {
        return failed(fmt::format("cannot load the Seek SDK {}: {}", lib.string(), dlerror()));
    }
    std::vector<std::string> patched;
    if(patchImports(h, hooks(tEagle), patched) != hooks(tEagle).size()) {
        return failed(fmt::format("patched {} of {} Seek SDK imports", patched.size(), hooks(tEagle).size()));
    }
    auto sym = [h](auto& fn, const char* name) {
        fn = reinterpret_cast<std::remove_reference_t<decltype(fn)>>(dlsym(h, name));
        return fn != nullptr;
    };
    auto& a = s.sdk;
    a.handle = h;
    if(!sym(a.managerCreate, "seekcamera_manager_create") || !sym(a.managerRegisterEventCallback, "seekcamera_manager_register_event_callback")
       || !sym(a.registerFrameAvailableCallback, "seekcamera_register_frame_available_callback")
       || !sym(a.captureSessionStart, "seekcamera_capture_session_start") || !sym(a.frameGetFrameByFormat, "seekcamera_frame_get_frame_by_format")
       || !sym(a.frameGetWidth, "seekframe_get_width") || !sym(a.frameGetHeight, "seekframe_get_height")
       || !sym(a.frameGetLineStride, "seekframe_get_line_stride") || !sym(a.frameGetData, "seekframe_get_data")
       || !sym(a.errorGetStr, "seekcamera_error_get_str") || !sym(a.readFlashRegion, "v4l2mod_read_flash_region")
       || !sym(a.flashReadRegion, "seekfpa_flash_read_region") || !sym(a.fpaOpen, "seekfpa_open") || !sym(a.fpaClose, "seekfpa_close")
       || !sym(a.fpaGetCid, "seekfpa_get_cid") || !sym(a.calFlashAddr, "seek_cal_get_sensor_flash_addr")
       || !sym(a.calFlashLength, "seek_cal_get_flash_table_length")) {
        return failed(fmt::format("Seek SDK symbols missing: {}", dlerror()));
    }
    link_map* lm = nullptr;
    const bool knownBuild = dlinfo(h, RTLD_DI_LINKMAP, &lm) == 0 && lm != nullptr && std::all_of(kSdkFscCode.begin(), kSdkFscCode.end(), [lm](const auto& c) {
                                uint32_t word = 0;
                                std::memcpy(&word, reinterpret_cast<const void*>(lm->l_addr + c.first), sizeof word);
                                return word == c.second;
                            });
    if(knownBuild) {
        a.readFsc = reinterpret_cast<decltype(a.readFsc)>(lm->l_addr + kSdkReadFsc);
        a.engineSet = reinterpret_cast<decltype(a.engineSet)>(lm->l_addr + kSdkEngineSet);
    } else {
        s.logger->warn("Seek Eagle: unknown Seek SDK build, a stored flat scene correction is not loaded at capture start");
    }
    s.logger->info("Seek Eagle: Seek SDK loaded from {}, {} imports patched, socket {}, CSI {}, I2C {}, reset {} line {}",
                   lib.string(),
                   patched.size(),
                   s.socket,
                   s.csiPhy,
                   s.i2cDevice,
                   s.resetChipLabel,
                   s.resetGpio);
    const int r = a.managerCreate(&s.manager, kIoTypeVideo);
    if(r != 0) {
        return failed(fmt::format("seekcamera_manager_create failed: {}", a.errorGetStr(r)));
    }
    a.managerRegisterEventCallback(s.manager, onEvent, reinterpret_cast<void*>(static_cast<intptr_t>(tEagle)));
    return true;
}

}  // namespace

namespace {
bool waitForImaging(std::shared_ptr<spdlog::async_logger> logger, int timeoutMs, int cameraId, int flashSensorMode) {
    auto& s = st();
    std::unique_lock<std::mutex> l(s.m);
    if(!s.logger) s.logger = std::move(logger);
    s.cameraId = cameraId;
    s.flashSensorMode = flashSensorMode;
    if(!s.loaded && !s.failed) {
        l.unlock();
        const bool ok = load();
        l.lock();
        (ok ? s.loaded : s.failed) = true;
    }
    if(s.failed) throw std::runtime_error("Seek Eagle: " + s.failure);
    using std::chrono::duration_cast;
    using std::chrono::seconds;
    const auto idle = std::chrono::milliseconds(timeoutMs);
    const auto t0 = std::chrono::steady_clock::now();
    auto nextLog = t0 + kCalibrationLogInterval;
    while(!s.streaming) {
        if(s.startCancelled) {
            s.logger->info("Seek Eagle: start cancelled, the node stopped");
            return false;
        }
        if(!s.startError.empty()) throw std::runtime_error("Seek Eagle: " + s.startError);
        const auto now = std::chrono::steady_clock::now();
        const auto lastActivity = std::max(s.lastI2c, t0);
        if(now - lastActivity >= idle || now - t0 >= kStartMaxWait) {
            throw std::runtime_error(fmt::format("Seek Eagle: the Seek SDK did not start capturing ({} s, {} KB read over I2C, none in the last {} s)",
                                                 duration_cast<seconds>(now - t0).count(),
                                                 s.i2cReadBytes / 1024,
                                                 duration_cast<seconds>(now - lastActivity).count()));
        }
        if(now >= nextLog) {
            s.logger->warn("Seek Eagle: the Seek SDK is calibrating the core ({} KB read over I2C in {} s); a core's first calibration takes about 15 minutes",
                           s.i2cReadBytes / 1024,
                           duration_cast<seconds>(now - t0).count());
            nextLog = now + kCalibrationLogInterval;
        }
        s.cv.wait_until(l, std::min({lastActivity + idle, t0 + kStartMaxWait, nextLog}));
    }
    return true;
}
}  // namespace

namespace {
constexpr const char* kCameraConfig = "/etc/luxonis_cameras.json";
constexpr const char* kCameraConfigDefault = "/etc/luxonis_cameras_default.json";
constexpr const char* kDeviceTreeModel = "/proc/device-tree/model";
constexpr const char* kRegulatorDebugfs = "/sys/kernel/debug/regulator";
constexpr uint16_t kModelIdReg = 0x0016;  // the core's model ID, readable while the module's controller does not run
constexpr uint16_t kEagleModelId = 0x5E72;
constexpr int kIoMicrovolts = 1800000;   // the port's I/O rail as the camera driver sets it
constexpr int kVinMicrovolts = 3312000;  // VIN of the module (3.3 V); its controller starts from about 2.2 V
constexpr auto kRailSettle = std::chrono::milliseconds(50);
constexpr auto kModelIdWait = std::chrono::milliseconds(250);

std::vector<int> eagleSlots() {
    const bool custom = std::filesystem::exists(kCameraConfig);
    std::ifstream f(custom ? kCameraConfig : kCameraConfigDefault);
    const auto file = nlohmann::json::parse(f);
    const auto defs = file.value("$defs", nlohmann::json::object());
    auto config = file;
    if(!custom) {
        const auto model = readDeviceTreeString(kDeviceTreeModel).value_or("");
        const auto& devices = file.contains("devices") ? file.at("devices") : file;
        std::string device;
        for(const auto& entry : devices.items()) {
            if(model.find(entry.key()) != std::string::npos && entry.key().size() > device.size()) device = entry.key();
        }
        if(device.empty()) return {};
        config = devices.at(device);
    }
    std::function<bool(const nlohmann::json&)> listsEagle = [&](const nlohmann::json& j) {
        if(j.is_array()) return std::any_of(j.begin(), j.end(), listsEagle);
        if(!j.is_object()) return false;
        if(j.contains("model")) return j.at("model") == "eaglei1e";
        const auto ref = j.value("$ref", std::string());
        const auto name = ref.substr(ref.rfind('/') + 1);
        return !ref.empty() && defs.contains(name) && listsEagle(defs.at(name));
    };
    std::vector<int> slots;
    for(const auto& socket : config.at("camera_sockets")) {
        if(listsEagle(socket.value("sensors", nlohmann::json()))) slots.push_back(socket.at("csi").get<int>());
    }
    return slots;
}

std::filesystem::path regulatorDir(const std::string& name) {
    std::error_code ec;
    for(const auto& e : std::filesystem::directory_iterator(kRegulatorDebugfs, ec)) {
        const auto dir = e.path().filename().string();
        if(dir == name || (dir.size() > name.size() && dir.compare(dir.size() - name.size() - 1, std::string::npos, "-" + name) == 0)) return e.path();
    }
    return {};
}

std::optional<uint32_t> supplyMax(const std::filesystem::path& node, const std::string& supply) {
    std::ifstream f(node / "regulator-names", std::ios::binary);
    std::string name;
    for(unsigned i = 0; std::getline(f, name, '\0'); ++i) {
        if(name == supply) return DeviceTreeDiscovery::readCell(node / "rgltr-max-voltage", i);
    }
    return std::nullopt;
}

std::filesystem::path findSupplyRegulator(const std::filesystem::path& node, const std::string& supply) {
    const auto cci = node.parent_path().filename().string();
    const auto at = cci.find('@');
    if(at == std::string::npos) return {};
    const auto consumer = cci.substr(at + 1) + "." + cci.substr(0, at) + ":" + node.filename().string() + "-" + supply;
    std::error_code ec;
    for(const auto& e : std::filesystem::directory_iterator(kRegulatorDebugfs, ec)) {
        if(std::filesystem::exists(e.path() / consumer, ec)) return e.path();
    }
    return {};
}

struct Rail {
    std::filesystem::path dir;
    std::string name;
    bool switchedOn{false}, requested{false};
    bool on() const {
        int v = 0;
        std::ifstream(dir / "enable") >> v;
        return v != 0;
    }
    bool held() const {
        std::ifstream f(dir / "consumers");
        std::string consumer, enabled, rest;
        while(f >> consumer >> enabled && std::getline(f, rest)) {
            if(consumer == name) return enabled == "Y";
        }
        return false;
    }
    int microvolts() const {
        int v = 0;
        std::ifstream(dir / "voltage") >> v;
        return v;
    }
    bool write(const char* file, const std::string& value) const {
        std::ofstream f(dir / file);
        f << value << std::flush;
        return f.good();
    }
    bool switchOn() {
        if(!held()) switchedOn = write("enable", "1");
        return held();
    }
    bool up(int microvolts) {
        requested = true;
        return write("voltage", std::to_string(microvolts) + " " + std::to_string(microvolts)) && switchOn();
    }
    void back() {
        if(switchedOn) write("enable", "0");
        if(requested) write("voltage", std::to_string(kIoMicrovolts) + " " + std::to_string(kVinMicrovolts));
        switchedOn = requested = false;
    }
};

template <typename... Args>
void supplyLog(spdlog::level::level_enum level, fmt::format_string<Args...> format, Args&&... args) {
    const auto message = fmt::format(format, std::forward<Args>(args)...);
    if(const auto logger = PipelineBuilder::getInstance().getSystemLogger()) {  // the host gets it too; this runs before any node exists
        logger->log(level, "Seek Eagle: {}", message);
    } else {
        std::printf("Seek Eagle: %s\n", message.c_str());
        std::fflush(stdout);
    }
}

bool prepareSlot(int csi) {
    const auto node = DeviceTreeDiscovery::sensorNode(static_cast<uint32_t>(csi));
    if(node.empty() || supplyMax(node, "cam_vio").value_or(0) < kVinMicrovolts || supplyMax(node, "cam_vaf").value_or(0) < kVinMicrovolts) {
        return false;
    }
    const auto io = findSupplyRegulator(node, "cam_vio");
    const auto af = findSupplyRegulator(node, "cam_vaf");
    const auto resetGpio = DeviceTreeDiscovery::resetGpio(node);
    if(io.empty() || af.empty() || !resetGpio) {
        supplyLog(spdlog::level::warn, "CSI {}: no cam_vio or cam_vaf regulator in {} or no reset line", csi, kRegulatorDebugfs);
        return true;
    }
    const auto railName = [](const std::filesystem::path& dir) { return dir.filename().string().substr(dir.filename().string().rfind('-') + 1); };
    const auto ioName = railName(io);  // e.g. pm8010i_l4
    const auto pmic = ioName.substr(0, ioName.find('_'));
    Rail vin{io, ioName}, pwrEn{af, railName(af)}, chipEn{regulatorDir(pmic + "-chip-en"), pmic + "-chip-en"};
    if(chipEn.dir.empty()) {
        supplyLog(spdlog::level::warn, "CSI {}: no {} in {}", csi, chipEn.name, kRegulatorDebugfs);
        return true;
    }
    if(vin.on() && vin.microvolts() >= kVinMicrovolts) {
        const bool kept = chipEn.switchOn() && vin.up(kVinMicrovolts) && pwrEn.up(kVinMicrovolts);
        supplyLog(kept ? spdlog::level::info : spdlog::level::warn,
                  "CSI {}: VIN ({}) already at {} mV{}",
                  csi,
                  ioName,
                  vin.microvolts() / 1000,
                  kept ? "" : ", but it could not be held");
        return true;
    }
    const auto i2cDevice = i2cDeviceOf(static_cast<uint32_t>(csi));
    const auto& [resetChip, resetLine] = *resetGpio;
    gpiod_chip* chip = gpiod_chip_open_by_label(resetChip.c_str());
    gpiod_line* reset = chip != nullptr ? gpiod_chip_get_line(chip, resetLine) : nullptr;
    const int i2c = open(i2cDevice.c_str(), O_RDWR);
    std::optional<uint16_t> id;
    std::string reads;
    bool raised = false;
    if(reset == nullptr || i2c < 0 || gpiod_line_request_output(reset, "seek-eagle-supplies", 0) < 0) {
        supplyLog(spdlog::level::warn, "CSI {}: cannot open {} or the reset line {} on {}: {}", csi, i2cDevice, resetLine, resetChip, strerror(errno));
        reset = nullptr;
    } else if(!(chipEn.switchOn() && vin.up(kIoMicrovolts) && pwrEn.up(kIoMicrovolts))) {
        supplyLog(spdlog::level::warn, "CSI {}: cannot switch {} on and {} and {} to {} mV", csi, chipEn.name, vin.name, pwrEn.name, kIoMicrovolts / 1000);
    } else {
        std::this_thread::sleep_for(kRailSettle);
        gpiod_line_set_value(reset, 1);
        const auto t0 = std::chrono::steady_clock::now();
        int n = 0;
        do {
            uint8_t bytes[2] = {};
            const auto error = i2c_eeprom_read(i2c, kSensorI2cAddress, bytes, sizeof bytes, kModelIdReg);
            const auto value = error.empty() ? std::optional<uint16_t>(bytes[0] << 8 | bytes[1]) : std::nullopt;
            const auto ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            if(n++ == 0 || value != id) reads += fmt::format(" {:.1f} ms: {}", ms, value ? fmt::format("{:#06x}", *value) : error);
            id = value;
            if(id == kEagleModelId) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        } while(std::chrono::steady_clock::now() - t0 < kModelIdWait);
        reads += fmt::format(" ({} reads on {})", n, i2cDevice);
        if(id == kEagleModelId) {
            raised = vin.up(kVinMicrovolts);
            std::this_thread::sleep_for(kRailSettle);
            raised = raised && pwrEn.up(kVinMicrovolts);
        }
    }
    if(raised) {
        supplyLog(spdlog::level::info,
                  "CSI {}: model ID 0x{:04x} at 1.8 V, VIN ({}) and PWR_EN ({}) raised to {} mV; reads after the reset release:{}",
                  csi,
                  *id,
                  ioName,
                  pwrEn.name,
                  kVinMicrovolts / 1000,
                  reads);
    } else {
        if(reset != nullptr) gpiod_line_set_value(reset, 0);
        pwrEn.back();
        vin.back();
        chipEn.back();
        supplyLog(id == kEagleModelId ? spdlog::level::warn : spdlog::level::info,  // no Eagle: another sensor of the socket's list
                  "CSI {}: {}, supplies left as they were; reads after the reset release:{}",
                  csi,
                  id == kEagleModelId ? "Eagle core found but its supplies did not go to 3.3 V" : "no Eagle core",
                  reads);
    }
    if(reset != nullptr) gpiod_line_release(reset);
    if(chip != nullptr) gpiod_chip_close(chip);
    if(i2c >= 0) close(i2c);
    return true;
}
}  // namespace

bool start(std::shared_ptr<spdlog::async_logger> logger, int timeoutMs, int cameraId, int flashSensorMode, CameraBoardSocket socket) {
#ifdef DEPTHAI_DEVICE_SEEK_SDK_STUB
    throw std::runtime_error("Seek Eagle support is not built into this firmware (DEPTHAI_DEVICE_SEEK_SDK=OFF)");
#endif
    const int eagle = eagleOf(socket);
    if(eagle < 0) throw std::runtime_error(fmt::format("Seek Eagle: at most {} Eagles per device", kMaxEagles));
    AsEagle e(eagle);
    struct CloseFlash {
        ~CloseFlash() {
            flashSession().close();  // normally closed already, when the SDK ended the passthrough
        }
    } closeFlash;
    return waitForImaging(std::move(logger), timeoutMs, cameraId, flashSensorMode);
}

void cancelStart(CameraBoardSocket socket) {
    const int eagle = eagleOf(socket);
    if(eagle < 0) return;
    AsEagle e(eagle);
    auto& s = st();
    std::lock_guard<std::mutex> l(s.m);
    s.startCancelled = true;
    s.cv.notify_all();
}

void attach(CameraBoardSocket socket, CameraSensor::FrameCallback cb) {
    const int eagle = eagleOf(socket);
    if(eagle < 0) return;
    AsEagle e(eagle);
    auto& s = st();
    std::lock_guard<std::mutex> p(s.publishMtx);
    s.cb = std::move(cb);
    if(s.cb) {
        s.nPublishErrors = 0;
    } else if(s.logger) {
        std::lock_guard<std::mutex> l(s.m);
        s.logger->info("Seek Eagle: {} wire frames in, {} without a free SDK buffer, {} SDK frames out, {} frames not published",
                       s.nWire,
                       s.nNoBuffer,
                       s.nOut,
                       s.nPublishErrors);
    }
}

void submitWireFrame(CameraBoardSocket socket,
                     const uint8_t* data,
                     uint32_t width,
                     uint32_t height,
                     int stride,
                     const dai::Timestamp& ts,
                     uint64_t seq,
                     const dai::ImgFrame::CameraSettings& cam,
                     const std::string& output) {
    const int eagle = eagleOf(socket);
    if(eagle < 0) return;
    AsEagle e(eagle);
    auto& s = st();
    std::lock_guard<std::mutex> l(s.m);
    s.nWire++;
    if(!s.streaming || s.queued.empty()) {
        s.nNoBuffer++;
        return;
    }
    fillBuffer(s, data, width, height, stride, {ts, seq, cam, output});
}

void setup(CameraBoardSocket socket, bool temperature, bool color, bool raw, const dai::ThermalConfig& initialConfig) {
    const int eagle = eagleOf(socket);
    if(eagle < 0) return;
    AsEagle e(eagle);
    auto& s = st();
    std::lock_guard<std::mutex> l(s.m);
    s.startCancelled = false;
    s.startError.clear();
    s.publishTemperature = temperature;
    s.publishColor = color;
    s.publishRaw = raw;
    s.initialConfig = initialConfig;  // applied at every SDK connect, also when the SDK reconnects during this pipeline
    if(s.camera == nullptr) return;
    s.resetPending = true;
    s.pendingConfig.reset();
    s.pendingTrigger = false;
    s.pendingFsc.clear();
    queueConfig(s, initialConfig);
}

void configure(CameraBoardSocket socket, const dai::ThermalConfig& config) {
    const int eagle = eagleOf(socket);
    if(eagle < 0) return;
    AsEagle e(eagle);
    std::lock_guard<std::mutex> l(st().m);
    queueConfig(st(), config);
}

unsigned long clearLenientRx() {
    unsigned long phys = 0;
    std::ifstream(kLenientRxParam) >> phys;
    if(phys != 0) std::ofstream(kLenientRxParam) << 0 << "\n";
    return phys;
}

void prepareSupplies() {
    std::vector<int> slots;
    try {
        slots = eagleSlots();
    } catch(const std::exception& e) {
        supplyLog(spdlog::level::warn, "cannot read the camera configuration: {}", e.what());
    }
    std::string fixed;
    for(const int csi : slots) {
        if(!prepareSlot(csi)) fixed += fmt::format(" {}", csi);
    }
    if(!fixed.empty()) supplyLog(spdlog::level::info, "CSI{}: the device tree does not let VIO and VAF reach 3.3 V, supplies left alone", fixed);
}

void shutdown() {
    for(int eagle = 0; eagle < kMaxEagles; eagle++) {
        AsEagle e(eagle);
        auto& s = st();
        void* manager = nullptr;
        {
            std::lock_guard<std::mutex> l(s.m);
            if(!s.loaded) continue;
            manager = std::exchange(s.manager, nullptr);
            s.startCancelled = true;
            s.cv.notify_all();
        }
        auto* destroy = reinterpret_cast<int (*)(void**)>(dlsym(s.sdk.handle, "seekcamera_manager_destroy"));
        if(manager == nullptr || destroy == nullptr) continue;
        const auto fscDeadline = std::chrono::steady_clock::now() + kShutdownWait;  // its thread uses the camera
        while(s.fscBusy && std::chrono::steady_clock::now() < fscDeadline) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        auto result = std::make_shared<std::promise<int>>();
        auto done = result->get_future();
        std::thread([destroy, manager, result]() mutable { result->set_value(destroy(&manager)); }).detach();  // the SDK's threads end in it
        if(done.wait_for(kShutdownWait) != std::future_status::ready) {  // a stuck SDK must not keep the firmware from exiting
            SEEK_LOG(warn, "Seek Eagle: the Seek SDK did not stop within {} ms", kShutdownWait.count());
            continue;
        }
        const int r = done.get();
        if(r != 0) SEEK_LOG(warn, "Seek Eagle: seekcamera_manager_destroy failed: {}", s.sdk.errorGetStr(r));
        std::lock_guard<std::mutex> l(s.m);
        s.camera = nullptr;
    }
}

}  // namespace seek_eagle
}  // namespace gate
}  // namespace dai
