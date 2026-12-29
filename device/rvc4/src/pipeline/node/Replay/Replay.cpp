#include "Replay.hpp"

#include <gst/video/gstvideometa.h>
#include <gst/video/video-info.h>
#include <gstreamer-1.0/gst/app/gstappsink.h>
#include <gstreamer-1.0/gst/gst.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/utility/Compression.hpp"
#include "imgproc/Color.hpp"
#include "imgproc/Resize.hpp"
#include "opencv/ReplayInternal.hpp"
#include "utilities/AcceleratorMemory.hpp"
#include "utilities/GstBufferMemory.hpp"
#include "utilities/RecordingStoreDevice.hpp"
#include "utility/RecordReplayImpl.hpp"
#include "utility/ReplayArchive.hpp"
#include "utility/ReplayCacheStore.hpp"
#include "utility/ReplayPlayback.hpp"

namespace dai {
namespace gate {
namespace {

constexpr int kGstTryPullMilliseconds = 200;
constexpr int kDecodeStallPullLimit = 25;

class RecordingReadLease {
   public:
    RecordingReadLease() = default;
    RecordingReadLease(const RecordingReadLease&) = delete;
    RecordingReadLease& operator=(const RecordingReadLease&) = delete;
    void acquire(const std::filesystem::path& path) {
        name = store->acquireReader(path);
    }
    ~RecordingReadLease() {
        store->releaseReader(name);
    }

   private:
    std::shared_ptr<RecordingStoreDevice> store = recordingStore();
    std::string name;
};

class ScratchDirLease {
   public:
    ScratchDirLease() = default;
    ScratchDirLease(const ScratchDirLease&) = delete;
    ScratchDirLease& operator=(const ScratchDirLease&) = delete;
    void hold(const std::string& directoryName) {
        replay::acquireCacheScratch(directoryName);
        held = directoryName;
    }
    ~ScratchDirLease() {
        if(!held.empty()) replay::releaseCacheScratch(held);
    }

   private:
    std::string held;
};

void holdScratch(std::vector<std::unique_ptr<ScratchDirLease>>& leases, const std::string& name) {
    auto lease = std::make_unique<ScratchDirLease>();
    lease->hold(name);
    leases.push_back(std::move(lease));
}

std::string unpackScratchName(const std::filesystem::path& archive, const std::string& hash) {
    return "unpack_" + (hash.empty() ? archive.filename().string() : hash);
}

struct Chain {
    const char* demux;
    const char* parser;
    const char* decoder;
    bool fullRange;
    bool hardware = false;
};

std::string lowerCopy(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    return text;
}

std::string fileNameOf(const std::filesystem::path& path) {
    return lowerCopy(path.filename().string());
}

void ensureGst() {
    static std::once_flag once;
    std::call_once(once, [] { gst_init(nullptr, nullptr); });
}

void linkPadToSink(GstElement*, GstPad* pad, gpointer user) {
    GstPad* sink = gst_element_get_static_pad(static_cast<GstElement*>(user), "sink");
    if(sink != nullptr && !gst_pad_is_linked(sink)) gst_pad_link(pad, sink);
    if(sink != nullptr) gst_object_unref(sink);
}

bool capsAreLinearNv12(GstCaps* caps) {
    if(caps == nullptr || gst_caps_get_size(caps) == 0 || gst_caps_is_any(caps)) return false;
    GstCapsFeatures* features = gst_caps_get_features(caps, 0);
    if(features != nullptr && !gst_caps_features_is_any(features)) {
        const guint count = gst_caps_features_get_size(features);
        for(guint index = 0; index < count; index++) {
            const char* name = gst_caps_features_get_nth(features, index);
            if(name != nullptr && std::strncmp(name, "memory:", 7) == 0 && std::strcmp(name, GST_CAPS_FEATURE_MEMORY_SYSTEM_MEMORY) != 0) return false;
        }
    }
    GstStructure* structure = gst_caps_get_structure(caps, 0);
    if(structure == nullptr) return false;
    const char* format = gst_structure_get_string(structure, "format");
    if(format == nullptr || std::strcmp(format, "NV12") != 0) return false;
    const char* compression = gst_structure_get_string(structure, "compression");
    if(compression != nullptr && compression[0] != '\0') {
        const auto text = lowerCopy(compression);
        if(text != "none" && text != "linear" && text != "uncompressed") return false;
    }
    return true;
}

class GstPlayer {
   public:
    ~GstPlayer() {
        close();
    }

    bool open(const std::filesystem::path& path, const Chain& chain) {
        close();
        ensureGst();
        fullRange = chain.fullRange;
        location = path;
        current = chain;
        std::lock_guard<std::mutex> lock(mutex);
        if(!startLocked()) return false;
        GstBus* bus = gst_element_get_bus(pipeline);
        GstMessage* message = gst_bus_timed_pop_filtered(bus, 5 * GST_SECOND, static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_ASYNC_DONE));
        const bool timedOut = message == nullptr;
        bool failed = message != nullptr && GST_MESSAGE_TYPE(message) == GST_MESSAGE_ERROR;
        if(message != nullptr) gst_message_unref(message);
        GstSample* sample = nullptr;
        if(!failed && timedOut) {
            sample = gst_app_sink_try_pull_sample(GST_APP_SINK(appsink), 0);
            failed = sample == nullptr;
        } else if(!failed) {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            while(sample == nullptr && std::chrono::steady_clock::now() < deadline) {
                GstMessage* errorMessage = gst_bus_pop_filtered(bus, GST_MESSAGE_ERROR);
                if(errorMessage != nullptr) {
                    gst_message_unref(errorMessage);
                    failed = true;
                    break;
                }
                sample = gst_app_sink_try_pull_sample(GST_APP_SINK(appsink), kGstTryPullMilliseconds * GST_MSECOND);
                if(sample == nullptr && gst_app_sink_is_eos(GST_APP_SINK(appsink))) break;
            }
        }
        gst_object_unref(bus);
        const bool linear = !failed && sample != nullptr && readGeometry(sample);
        if(sample != nullptr) gst_sample_unref(sample);
        stopLocked();
        return linear && startLocked();
    }

    GstSample* pull(bool& eos) {
        std::lock_guard<std::mutex> lock(mutex);
        eos = false;
        if(appsink == nullptr) {
            eos = true;
            return nullptr;
        }
        if(gst_app_sink_is_eos(GST_APP_SINK(appsink))) {
            eos = true;
            return nullptr;
        }
        GstSample* sample = gst_app_sink_try_pull_sample(GST_APP_SINK(appsink), kGstTryPullMilliseconds * GST_MSECOND);
        if(sample == nullptr && gst_app_sink_is_eos(GST_APP_SINK(appsink))) eos = true;
        return sample;
    }

    void restart() {
        std::lock_guard<std::mutex> lock(mutex);
        if(pipeline == nullptr) return;
        stopLocked();
        if(!startLocked()) throw std::runtime_error("ReplayVideo decoder restart failed: " + location.string());
    }

    void close() {
        std::lock_guard<std::mutex> lock(mutex);
        stopLocked();
    }

    int width = 0;
    int height = 0;
    int stride = 0;
    int yOffset = 0;
    int uvOffset = 0;
    double fps = 0;
    bool fullRange = false;

    bool readGeometry(GstSample* sample) {
        GstCaps* caps = gst_sample_get_caps(sample);
        if(!capsAreLinearNv12(caps)) return false;
        GstStructure* structure = gst_caps_get_structure(caps, 0);
        if(!gst_structure_get_int(structure, "width", &width) || !gst_structure_get_int(structure, "height", &height)) return false;
        int numerator = 0;
        int denominator = 1;
        if(gst_structure_get_fraction(structure, "framerate", &numerator, &denominator) && denominator > 0 && numerator > 0) {
            fps = static_cast<double>(numerator) / static_cast<double>(denominator);
        }
        GstVideoInfo info{};
        if(!gst_video_info_from_caps(&info, caps) || GST_VIDEO_INFO_FORMAT(&info) != GST_VIDEO_FORMAT_NV12) return false;
        stride = GST_VIDEO_INFO_PLANE_STRIDE(&info, 0);
        const auto yPlane = GST_VIDEO_INFO_PLANE_OFFSET(&info, 0);
        const auto offset = GST_VIDEO_INFO_PLANE_OFFSET(&info, 1);
        if(yPlane > static_cast<std::size_t>(std::numeric_limits<int>::max()) || offset > static_cast<std::size_t>(std::numeric_limits<int>::max()))
            return false;
        yOffset = static_cast<int>(yPlane);
        uvOffset = static_cast<int>(offset);
        GstBuffer* buffer = gst_sample_get_buffer(sample);
        if(buffer == nullptr) return false;
        if(GstVideoMeta* meta = gst_buffer_get_video_meta(buffer)) {
            if(meta->n_planes < 2 || meta->offset[0] > static_cast<std::size_t>(std::numeric_limits<int>::max())
               || meta->offset[1] > static_cast<std::size_t>(std::numeric_limits<int>::max()))
                return false;
            stride = meta->stride[0];
            yOffset = static_cast<int>(meta->offset[0]);
            uvOffset = static_cast<int>(meta->offset[1]);
        }
        const auto alignedHeight = (static_cast<long long>(height) + 31LL) & ~31LL;
        const auto linearLimit = static_cast<long long>(stride) * alignedHeight + 4095LL;
        return width > 0 && height > 0 && stride > 0 && yOffset >= 0 && uvOffset >= yOffset
               && static_cast<std::size_t>(stride) >= ((static_cast<std::size_t>(width) + 1) / 2) * 2
               && static_cast<std::size_t>(uvOffset - yOffset) >= static_cast<std::size_t>(stride) * static_cast<std::size_t>(height)
               && static_cast<long long>(uvOffset - yOffset) <= linearLimit;
    }

    int estimatedCount() const {
        if(pipeline == nullptr || !(fps > 0.0)) return 0;
        gint64 duration = 0;
        if(!gst_element_query_duration(pipeline, GST_FORMAT_TIME, &duration) || duration <= 0) return 0;
        return static_cast<int>(std::llround(static_cast<double>(duration) / static_cast<double>(GST_SECOND) * fps));
    }

   private:
    bool startLocked() {
        pipeline = gst_pipeline_new("depthai-replay");
        if(pipeline == nullptr) return false;
        GstElement* source = gst_element_factory_make("filesrc", "source");
        GstElement* demux = current.demux == nullptr ? nullptr : gst_element_factory_make(current.demux, "demux");
        GstElement* parser = current.parser == nullptr ? nullptr : gst_element_factory_make(current.parser, "parser");
        GstElement* decoder = gst_element_factory_make(current.decoder, "decoder");
        GstElement* convert = current.hardware ? nullptr : gst_element_factory_make("videoconvert", "convert");
        GstElement* filter = gst_element_factory_make("capsfilter", "filter");
        appsink = gst_element_factory_make("appsink", "sink");
        for(auto* element : {source, demux, parser, decoder, convert, filter, appsink}) {
            if(element != nullptr) gst_bin_add(GST_BIN(pipeline), element);
        }
        if(source == nullptr || decoder == nullptr || filter == nullptr || appsink == nullptr || (current.demux != nullptr && demux == nullptr)
           || (current.parser != nullptr && parser == nullptr) || (!current.hardware && convert == nullptr)) {
            stopLocked();
            return false;
        }
        g_object_set(source, "location", location.string().c_str(), nullptr);
        GstCaps* caps = gst_caps_from_string("video/x-raw,format=NV12");
        if(caps != nullptr && gst_caps_get_size(caps) > 0) {
            gst_caps_set_features(caps, 0, gst_caps_features_new(GST_CAPS_FEATURE_MEMORY_SYSTEM_MEMORY, nullptr));
        }
        g_object_set(filter, "caps", caps, nullptr);
        if(caps != nullptr) gst_caps_unref(caps);
        g_object_set(appsink, "emit-signals", FALSE, "sync", FALSE, "max-buffers", 1, "drop", FALSE, nullptr);
        GstElement* decodeHead = parser != nullptr ? parser : decoder;
        if(demux != nullptr) {
            if(!gst_element_link(source, demux)) {
                stopLocked();
                return false;
            }
            g_signal_connect(demux, "pad-added", G_CALLBACK(linkPadToSink), decodeHead);
        } else if(!gst_element_link(source, decodeHead)) {
            stopLocked();
            return false;
        }
        if(parser != nullptr && !gst_element_link(parser, decoder)) {
            stopLocked();
            return false;
        }
        GstElement* previous = decoder;
        for(GstElement* next : {convert, filter, appsink}) {
            if(next == nullptr) continue;
            if(!gst_element_link(previous, next)) {
                stopLocked();
                return false;
            }
            previous = next;
        }
        if(gst_element_set_state(pipeline, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
            stopLocked();
            return false;
        }
        return true;
    }

    void stopLocked() {
        if(pipeline != nullptr) {
            gst_element_set_state(pipeline, GST_STATE_NULL);
            gst_object_unref(pipeline);
        }
        pipeline = nullptr;
        appsink = nullptr;
    }

    std::filesystem::path location;
    Chain current{};
    GstElement* pipeline = nullptr;
    GstElement* appsink = nullptr;
    std::mutex mutex;
};

GstSample* pullSample(GstPlayer& player, bool& eos, const std::function<bool()>& alive) {
    eos = false;
    int stalls = 0;
    while(alive()) {
        GstSample* sample = player.pull(eos);
        if(sample != nullptr || eos) return sample;
        if(++stalls >= kDecodeStallPullLimit) throw std::runtime_error("ReplayVideo frame decode failed");
    }
    return nullptr;
}

std::uint8_t clampByte(int value) {
    if(value < 0) return 0;
    if(value > 255) return 255;
    return static_cast<std::uint8_t>(value);
}

std::shared_ptr<AcceleratorMemory> memoryFrom(std::size_t size) {
    return AcceleratorMemory::create(size);
}

imgproc::ImageView u8View(const std::uint8_t* data, int width, int height, int stride, int channels) {
    const auto bytes = static_cast<std::size_t>(stride) * static_cast<std::size_t>(height - 1) + static_cast<std::size_t>(width) * channels;
    return imgproc::ImageView::wrap(const_cast<std::uint8_t*>(data), bytes, width, height, stride, imgproc::Elem::U8, channels);
}

std::shared_ptr<ImgFrame> nativeFromNv12(const std::uint8_t* nv12,
                                         int stride,
                                         int uvOffset,
                                         int srcW,
                                         int srcH,
                                         ImgFrame::Type outType,
                                         int outW,
                                         int outH,
                                         bool fullRange,
                                         const std::shared_ptr<Memory>& zeroCopy) {
    auto frame = std::make_shared<ImgFrame>();
    const bool sameSize = outW == srcW && outH == srcH;
    if(outType == ImgFrame::Type::NV12 && sameSize && zeroCopy != nullptr) {
        frame->data = zeroCopy;
        frame->setSize(static_cast<unsigned>(outW), static_cast<unsigned>(outH));
        frame->setType(ImgFrame::Type::NV12);
        const int rowStride = stride > 0 ? stride : outW;
        frame->fb.stride = static_cast<unsigned>(rowStride);
        frame->fb.p1Offset = 0;
        frame->fb.p2Offset = static_cast<unsigned>(uvOffset > 0 ? uvOffset : rowStride * outH);
        frame->fb.p3Offset = frame->fb.p2Offset;
        frame->sourceFb = frame->fb;
        frame->transformation = ImgTransformation(static_cast<size_t>(outW), static_cast<size_t>(outH));
        return frame;
    }
    if(nv12 == nullptr) throw std::runtime_error("ReplayVideo frame decode failed");

    const bool shrink = static_cast<std::int64_t>(outW) * outH < static_cast<std::int64_t>(srcW) * srcH;
    std::vector<std::uint8_t> y(static_cast<std::size_t>(outW) * outH);
    std::vector<std::uint8_t> uv(static_cast<std::size_t>(outW / 2) * (outH / 2) * 2);
    if(sameSize) {
        for(int row = 0; row < srcH; row++) std::memcpy(y.data() + static_cast<std::size_t>(row) * outW, nv12 + static_cast<std::size_t>(row) * stride, outW);
        const std::uint8_t* srcUv = nv12 + uvOffset;
        for(int row = 0; row < srcH / 2; row++) {
            std::memcpy(uv.data() + static_cast<std::size_t>(row) * outW, srcUv + static_cast<std::size_t>(row) * stride, outW);
        }
    } else {
        const auto interpolation = shrink ? imgproc::Interp::Area : imgproc::Interp::Linear;
        imgproc::resize(u8View(nv12, srcW, srcH, stride, 1), u8View(y.data(), outW, outH, outW, 1), interpolation);
        const int chromaW = srcW / 2 + srcW % 2;
        const int chromaH = srcH / 2 + srcH % 2;
        imgproc::resize(u8View(nv12 + uvOffset, chromaW, chromaH, stride, 2), u8View(uv.data(), outW / 2, outH / 2, outW / 2 * 2, 2), interpolation);
    }

    frame->setSize(static_cast<unsigned>(outW), static_cast<unsigned>(outH));
    frame->transformation = ImgTransformation(static_cast<size_t>(outW), static_cast<size_t>(outH));
    if(outType == ImgFrame::Type::GRAY8) {
        frame->data = memoryFrom(y.size());
        std::memcpy(frame->data->getData().data(), y.data(), y.size());
        frame->setType(ImgFrame::Type::GRAY8);
        frame->fb.stride = outW;
    } else if(outType == ImgFrame::Type::NV12 || outType == ImgFrame::Type::YUV420p) {
        const auto bytes = y.size() + y.size() / 2;
        frame->data = memoryFrom(bytes);
        auto* dst = frame->data->getData().data();
        std::memcpy(dst, y.data(), y.size());
        if(outType == ImgFrame::Type::NV12) {
            std::memcpy(dst + y.size(), uv.data(), uv.size());
            frame->setType(ImgFrame::Type::NV12);
            frame->fb.p2Offset = static_cast<int>(y.size());
            frame->fb.p3Offset = frame->fb.p2Offset;
        } else {
            for(std::size_t i = 0; i < uv.size() / 2; i++) {
                dst[y.size() + i] = uv[i * 2];
                dst[y.size() + uv.size() / 2 + i] = uv[i * 2 + 1];
            }
            frame->setType(ImgFrame::Type::YUV420p);
            frame->fb.p2Offset = static_cast<int>(y.size());
            frame->fb.p3Offset = static_cast<int>(y.size() + uv.size() / 2);
        }
        frame->fb.stride = outW;
    } else if(!fullRange) {
        const auto bytes = static_cast<std::size_t>(outW) * outH * 3;
        frame->data = memoryFrom(bytes);
        const auto order = outType == ImgFrame::Type::BGR888i ? imgproc::ChannelOrder::BGR : imgproc::ChannelOrder::RGB;
        imgproc::yuv420spToBgr(u8View(y.data(), outW, outH, outW, 1),
                               u8View(uv.data(), outW / 2, outH / 2, outW / 2 * 2, 2),
                               {u8View(frame->data->getData().data(), outW, outH, outW * 3, 3)},
                               imgproc::ChromaOrder::UV,
                               order);
        frame->setType(outType);
        frame->fb.stride = outW * 3;
    } else {
        const auto bytes = static_cast<std::size_t>(outW) * outH * 3;
        frame->data = memoryFrom(bytes);
        auto* dst = frame->data->getData().data();
        constexpr int kFullRangeCrToRed = 359;
        constexpr int kFullRangeCbToGreen = 88;
        constexpr int kFullRangeCrToGreen = 183;
        constexpr int kFullRangeCbToBlue = 454;
        for(int row = 0; row < outH; row++) {
            for(int col = 0; col < outW; col++) {
                const int luma = y[static_cast<std::size_t>(row) * outW + col];
                const int chromaIndex = (row / 2) * (outW / 2) + (col / 2);
                const int cb = uv[static_cast<std::size_t>(chromaIndex) * 2];
                const int cr = uv[static_cast<std::size_t>(chromaIndex) * 2 + 1];
                const int red = luma + ((cr - 128) * kFullRangeCrToRed >> 8);
                const int green = luma - ((cb - 128) * kFullRangeCbToGreen >> 8) - ((cr - 128) * kFullRangeCrToGreen >> 8);
                const int blue = luma + ((cb - 128) * kFullRangeCbToBlue >> 8);
                const auto offset = (static_cast<std::size_t>(row) * outW + col) * 3;
                if(outType == ImgFrame::Type::BGR888i) {
                    dst[offset] = clampByte(blue);
                    dst[offset + 1] = clampByte(green);
                    dst[offset + 2] = clampByte(red);
                } else {
                    dst[offset] = clampByte(red);
                    dst[offset + 1] = clampByte(green);
                    dst[offset + 2] = clampByte(blue);
                }
            }
        }
        frame->setType(outType);
        frame->fb.stride = outW * 3;
    }
    frame->fb.p1Offset = 0;
    frame->sourceFb = frame->fb;
    return frame;
}

std::shared_ptr<ImgFrame> frameFromNv12(const std::uint8_t* nv12,
                                        int stride,
                                        int uvOffset,
                                        int srcW,
                                        int srcH,
                                        ImgFrame::Type outType,
                                        int outW,
                                        int outH,
                                        bool fullRange,
                                        const std::shared_ptr<Memory>& zeroCopy) {
    const bool native = outType == ImgFrame::Type::NV12 || outType == ImgFrame::Type::YUV420p || outType == ImgFrame::Type::GRAY8
                        || outType == ImgFrame::Type::RGB888i || outType == ImgFrame::Type::BGR888i;
    if(native) return nativeFromNv12(nv12, stride, uvOffset, srcW, srcH, outType, outW, outH, fullRange, zeroCopy);
    const auto bgr = nativeFromNv12(nv12, stride, uvOffset, srcW, srcH, ImgFrame::Type::BGR888i, outW, outH, fullRange, nullptr);
    return replay::convertPixels(bgr, outType, outW, outH);
}

using SamplePtr = std::unique_ptr<GstSample, decltype(&gst_sample_unref)>;

class SampleMapping {
   public:
    explicit SampleMapping(GstSample* sample) : buffer(gst_sample_get_buffer(sample)) {
        if(buffer == nullptr || !gst_buffer_map(buffer, &map, GST_MAP_READ)) throw std::runtime_error("ReplayVideo frame decode failed");
    }
    ~SampleMapping() {
        gst_buffer_unmap(buffer, &map);
    }
    SampleMapping(const SampleMapping&) = delete;
    SampleMapping& operator=(const SampleMapping&) = delete;

    GstMapInfo map{};

   private:
    GstBuffer* buffer = nullptr;
};

std::shared_ptr<ImgFrame> frameFromSample(GstPlayer& player, GstSample* sample, ImgFrame::Type type, int width, int height) {
    if(!player.readGeometry(sample)) throw std::runtime_error("ReplayVideo frame decode failed");
    auto* buffer = gst_sample_get_buffer(sample);
    const auto required =
        static_cast<std::size_t>(player.uvOffset) + static_cast<std::size_t>(player.stride) * ((static_cast<std::size_t>(player.height) + 1) / 2);
    if(player.yOffset < 0 || player.uvOffset < player.yOffset || gst_buffer_get_size(buffer) < required) {
        throw std::runtime_error("ReplayVideo decoded frame is too small");
    }
    if(type == ImgFrame::Type::NV12 && width == player.width && height == player.height && player.yOffset == 0) {
        return frameFromNv12(nullptr,
                             player.stride,
                             player.uvOffset,
                             player.width,
                             player.height,
                             type,
                             width,
                             height,
                             player.fullRange,
                             std::make_shared<GstBufferMemory>(buffer));
    }
    const SampleMapping mapping(sample);
    if(mapping.map.size < required || static_cast<std::size_t>(player.yOffset) > mapping.map.size) {
        throw std::runtime_error("ReplayVideo decoded frame is too small");
    }
    return frameFromNv12(mapping.map.data + player.yOffset,
                         player.stride,
                         player.uvOffset - player.yOffset,
                         player.width,
                         player.height,
                         type,
                         width,
                         height,
                         player.fullRange,
                         nullptr);
}

std::uint64_t nv12StoredBytes(int width, int height) {
    if(width <= 0 || height <= 0) return 0;
    const auto stride = static_cast<std::uint64_t>(width + width % 2);
    const auto rows = static_cast<std::uint64_t>(height) + static_cast<std::uint64_t>(height / 2 + height % 2);
    return stride * rows;
}

void saveNv12Sample(GstPlayer& player, GstSample* sample, const std::filesystem::path& path, const std::string& key, std::uint64_t& stored) {
    if(!player.readGeometry(sample)) throw std::runtime_error("ReplayVideo frame decode failed");
    const SampleMapping mapping(sample);
    const auto required =
        static_cast<std::size_t>(player.uvOffset) + static_cast<std::size_t>(player.stride) * ((static_cast<std::size_t>(player.height) + 1) / 2);
    if(player.yOffset < 0 || player.uvOffset < player.yOffset || mapping.map.size < required || static_cast<std::size_t>(player.yOffset) > mapping.map.size) {
        throw std::runtime_error("ReplayVideo decoded frame is too small");
    }
    stored += nv12StoredBytes(player.width, player.height);
    replay::reserveCacheBytes(key, stored);
    std::ofstream output;
    output.exceptions(std::ios::failbit | std::ios::badbit);
    output.open(path, std::ios::binary | std::ios::trunc);
    const auto* y = mapping.map.data + player.yOffset;
    for(int row = 0; row < player.height; ++row) {
        output.write(reinterpret_cast<const char*>(y + static_cast<std::size_t>(row) * player.stride), player.width);
        if(player.width % 2 != 0) output.put(0);
    }
    const auto* uv = mapping.map.data + player.uvOffset;
    for(int row = 0; row < player.height / 2 + player.height % 2; ++row) {
        output.write(reinterpret_cast<const char*>(uv + static_cast<std::size_t>(row) * player.stride), player.width + player.width % 2);
    }
    output.close();
}

replay::ListedSource listClosedFrames(const std::filesystem::path& directory) {
    auto listed = replay::listFrameDirectory(directory);
    if(listed.dai) replay::rejectOpenDaiRecording(directory, listed.stream);
    return listed;
}

std::vector<std::filesystem::path> listFrameFiles(const std::filesystem::path& directory) {
    const auto listed = listClosedFrames(directory);
    std::vector<std::filesystem::path> paths;
    paths.reserve(listed.frames.size());
    for(const auto& frame : listed.frames) paths.push_back(frame.path);
    return paths;
}

bool nameEnds(const std::string& name, const char* suffix) {
    const auto length = std::strlen(suffix);
    return name.size() >= length && name.compare(name.size() - length, length, suffix) == 0;
}

bool headerHas(const char* header, std::streamsize got, const char* token) {
    const auto length = std::strlen(token);
    if(got < static_cast<std::streamsize>(length)) return false;
    for(std::streamsize index = 0; index + static_cast<std::streamsize>(length) <= got; index++) {
        if(std::memcmp(header + index, token, length) == 0) return true;
    }
    return false;
}

void requireReadablePayload(const std::filesystem::path& path, const std::string& name) {
    if(std::filesystem::is_directory(path)) return;
    std::error_code error;
    const auto size = std::filesystem::file_size(path, error);
    if(error || size == 0) throw std::runtime_error("ReplayVideo source is unreadable: " + path.string());
    std::ifstream input(path, std::ios::binary);
    char header[64] = {};
    input.read(header, sizeof(header));
    const auto got = input.gcount();
    if(got <= 0) throw std::runtime_error("ReplayVideo source is unreadable: " + path.string());
    const bool mp4 = nameEnds(name, ".mp4") || nameEnds(name, ".mov");
    const bool avi = nameEnds(name, ".avi");
    const bool jpeg = nameEnds(name, ".jpg") || nameEnds(name, ".jpeg");
    const bool png = nameEnds(name, ".png");
    if(mp4 && !headerHas(header, got, "ftyp")) throw std::runtime_error("ReplayVideo source is unreadable: " + path.string());
    if(avi && (!headerHas(header, got, "RIFF") || !headerHas(header, got, "AVI"))) {
        throw std::runtime_error("ReplayVideo source is unreadable: " + path.string());
    }
    if(jpeg && (got < 2 || static_cast<unsigned char>(header[0]) != 0xff || static_cast<unsigned char>(header[1]) != 0xd8)) {
        throw std::runtime_error("ReplayVideo source is unreadable: " + path.string());
    }
    static const unsigned char pngSig[8] = {0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a};
    if(png && (got < 8 || std::memcmp(header, pngSig, 8) != 0)) throw std::runtime_error("ReplayVideo source is unreadable: " + path.string());
}

constexpr char kExtractMarkerText[] = "complete";

using ArchiveClockRep = std::filesystem::file_time_type::duration::rep;

struct ArchiveIdentity {
    std::string path;
    std::uintmax_t size = 0;
    ArchiveClockRep ticks = 0;
};

std::filesystem::path canonicalArchivePath(const std::filesystem::path& archive) {
    std::error_code error;
    auto canonical = std::filesystem::weakly_canonical(archive, error);
    if(!error) return canonical;
    error.clear();
    canonical = std::filesystem::absolute(archive, error);
    if(!error) return canonical;
    return archive;
}

ArchiveIdentity archiveIdentityOf(const std::filesystem::path& archive) {
    ArchiveIdentity identity;
    identity.path = canonicalArchivePath(archive).string();
    identity.size = std::filesystem::file_size(archive);
    identity.ticks = std::filesystem::last_write_time(archive).time_since_epoch().count();
    return identity;
}

std::string archiveIdentityText(const ArchiveIdentity& identity) {
    return identity.path + '\n' + std::to_string(identity.size) + '\n' + std::to_string(identity.ticks) + '\n';
}

bool archiveMarkerMatches(const std::filesystem::path& marker, const ArchiveIdentity& identity) {
    std::ifstream input(marker);
    if(!input) return false;
    std::string path;
    std::string sizeLine;
    std::string timeLine;
    if(!std::getline(input, path) || !std::getline(input, sizeLine) || !std::getline(input, timeLine)) return false;
    std::string extra;
    if(std::getline(input, extra)) return false;
    return path == identity.path && sizeLine == std::to_string(identity.size) && timeLine == std::to_string(identity.ticks);
}

std::filesystem::path extractArchive(const std::filesystem::path& archive, const std::string& hash) {
    const auto name = unpackScratchName(archive, hash);
    const auto root = replay::replayCacheDirectory() / name;
    const auto marker = root / ".extracted-v2";
    std::string markerText;
    if(hash.empty()) {
        const auto identity = archiveIdentityOf(archive);
        if(archiveMarkerMatches(marker, identity)) return root;
        markerText = archiveIdentityText(identity);
    } else {
        if(std::filesystem::exists(marker)) return root;
        markerText = kExtractMarkerText;
    }
    if(replay::cacheScratchHolders(name) > 1) throw std::runtime_error("Replay cache scratch is in use: " + name);
    std::filesystem::remove_all(root);
    try {
        const auto payload = replay::archivePayloadBytes(archive);
        const auto markerBytes = static_cast<std::uint64_t>(markerText.size());
        if(payload > std::numeric_limits<std::uint64_t>::max() - markerBytes) throw std::runtime_error("ReplayVideo archive is too large");
        replay::ensureCacheSpace(payload + markerBytes);
        const auto listing = replay::extractReplayArchive(archive, root);
        if(listing.entryBytes == 0) throw std::runtime_error("ReplayVideo archive has no source");
        const auto temporary = root / ".extracted-v2.tmp";
        std::ofstream output;
        output.exceptions(std::ios::failbit | std::ios::badbit);
        output.open(temporary);
        output << markerText;
        output.close();
        std::filesystem::rename(temporary, marker);
    } catch(...) {
        std::error_code error;
        if(replay::cacheScratchHolders(name) <= 1) std::filesystem::remove_all(root, error);
        throw;
    }
    return root;
}

}  // namespace

struct ReplayVideo::State {
    std::unique_ptr<RecordingReadLease> recording;
    std::filesystem::path media;
    std::string hash;
    std::string archiveEntry;
    int srcW = 0;
    int srcH = 0;
    int outW = 0;
    int outH = 0;
    int predecodedStride = 0;
    int predecodedUvOffset = 0;
    int count = 0;
    ImgFrame::Type outType = ImgFrame::Type::YUV420p;
    bool passthrough = false;
    bool fullRange = false;
    bool loop = true;
    bool stopAtEnd = true;
    bool fpsSet = false;
    float fps = 0.f;
    bool recorded = false;
    bool dai = false;
    bool compressedImages = false;
    std::string decodedKey;
    std::atomic<bool> stopping{false};
    replay::RecordedRange range;
    std::shared_ptr<replay::LoopClock> clock;
    replay::StopVote vote;
    std::vector<std::shared_ptr<ImgFrame>> metadata;
    std::vector<std::filesystem::path> frames;
    std::unique_ptr<GstPlayer> player;
    std::vector<std::unique_ptr<ScratchDirLease>> scratchLeases;
};

ReplayVideo::ReplayVideo() : ReplayVideo(std::make_unique<Properties>()) {}

ReplayVideo::ReplayVideo(std::unique_ptr<Properties> props) : ::dai::node::ReplayVideo(std::move(props)) {}

namespace {

struct CacheUser {
    std::uint64_t nodeId = 0;
    std::uint64_t token = 0;
    bool persistent = false;
};

struct RunHold {
    std::vector<std::string> keys;
    CacheUser user;
    RunHold(std::vector<std::string> held, const CacheUser& holder) : keys(std::move(held)), user(holder) {
        try {
            for(const auto& key : keys) replay::holdCacheEntry(key, user.nodeId, user.token, user.persistent);
        } catch(...) {
            release();
            throw;
        }
    }
    ~RunHold() {
        release();
    }
    RunHold(const RunHold&) = delete;
    RunHold& operator=(const RunHold&) = delete;

   private:
    void release() {
        try {
            replay::releaseCacheEntries(keys, user.nodeId, user.token);
        } catch(const std::exception&) {
        }
    }
};

std::vector<std::string> runKeys(const std::string& hash, const std::string& metadataPath, const std::string& decodedKey = {}) {
    std::vector<std::string> keys;
    for(const auto& key : {hash, replay::cacheKeyAtPath(metadataPath), decodedKey}) {
        if(!key.empty() && std::find(keys.begin(), keys.end(), key) == keys.end()) keys.push_back(key);
    }
    return keys;
}

CacheUser cacheUser(const Node& node, const std::shared_ptr<replay::LoopClock>& clock, bool persistent) {
    return CacheUser{static_cast<std::uint64_t>(node.id < 0 ? 0 : node.id), clock ? clock->token() : 0, persistent};
}

void releaseDecodedHold(const std::string& key, const CacheUser& user) {
    if(key.empty()) return;
    try {
        replay::releaseCacheEntries({key}, user.nodeId, user.token);
    } catch(const std::exception&) {
    }
}

}  // namespace

ReplayVideo::~ReplayVideo() {
    if(state) releaseDecodedHold(state->decodedKey, cacheUser(*this, state->clock, properties.persistentUpload));
}

struct ReplayMetadataOnly::State {
    std::unique_ptr<RecordingReadLease> recording;
    std::filesystem::path media;
    std::string hash;
    int count = 0;
    std::int32_t datatype = 0;
    bool loop = true;
    bool stopAtEnd = true;
    bool fpsSet = false;
    float fps = 0.f;
    replay::RecordedRange range;
    std::shared_ptr<replay::LoopClock> clock;
    replay::StopVote vote;
    std::vector<std::unique_ptr<ScratchDirLease>> scratchLeases;
};

ReplayMetadataOnly::ReplayMetadataOnly() : ReplayMetadataOnly(std::make_unique<Properties>()) {}

ReplayMetadataOnly::ReplayMetadataOnly(std::unique_ptr<Properties> props) : ::dai::node::ReplayMetadataOnly(std::move(props)) {}

ReplayMetadataOnly::~ReplayMetadataOnly() {}

namespace {

constexpr int kMinHardwareFrames = 16;

int containerFrameCount(const std::filesystem::path& path) {
    ensureGst();
    GstElement* pipeline = gst_pipeline_new("depthai-replay-count");
    if(pipeline == nullptr) return 0;
    GstElement* source = gst_element_factory_make("filesrc", nullptr);
    GstElement* demux = gst_element_factory_make("qtdemux", nullptr);
    GstElement* sink = gst_element_factory_make("fakesink", nullptr);
    for(auto* element : {source, demux, sink}) {
        if(element != nullptr) gst_bin_add(GST_BIN(pipeline), element);
    }
    int frames = 0;
    if(source != nullptr && demux != nullptr && sink != nullptr && gst_element_link(source, demux)) {
        g_object_set(source, "location", path.string().c_str(), nullptr);
        g_signal_connect(demux, "pad-added", G_CALLBACK(linkPadToSink), sink);
        gst_element_set_state(pipeline, GST_STATE_PAUSED);
        GstBus* bus = gst_element_get_bus(pipeline);
        GstMessage* message = gst_bus_timed_pop_filtered(bus, 5 * GST_SECOND, static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_ASYNC_DONE));
        if(message != nullptr && GST_MESSAGE_TYPE(message) == GST_MESSAGE_ASYNC_DONE) {
            GstPad* pad = gst_element_get_static_pad(sink, "sink");
            GstCaps* caps = pad != nullptr ? gst_pad_get_current_caps(pad) : nullptr;
            int numerator = 0;
            int denominator = 0;
            if(caps != nullptr && gst_caps_get_size(caps) > 0) {
                gst_structure_get_fraction(gst_caps_get_structure(caps, 0), "framerate", &numerator, &denominator);
            }
            gint64 duration = 0;
            if(numerator > 0 && denominator > 0 && gst_element_query_duration(pipeline, GST_FORMAT_TIME, &duration) && duration > 0) {
                frames = static_cast<int>(std::llround(static_cast<double>(duration) / static_cast<double>(GST_SECOND) * numerator / denominator));
            }
            if(caps != nullptr) gst_caps_unref(caps);
            if(pad != nullptr) gst_object_unref(pad);
        }
        if(message != nullptr) gst_message_unref(message);
        gst_object_unref(bus);
    }
    gst_element_set_state(pipeline, GST_STATE_NULL);
    gst_object_unref(pipeline);
    return frames;
}

bool parsedCapsHaveFormat(const std::filesystem::path& path, const Chain& chain) {
    ensureGst();
    GstElement* pipeline = gst_pipeline_new("depthai-replay-caps");
    if(pipeline == nullptr) return false;
    GstElement* source = gst_element_factory_make("filesrc", nullptr);
    GstElement* demux = gst_element_factory_make(chain.demux, nullptr);
    GstElement* parser = gst_element_factory_make(chain.parser, nullptr);
    GstElement* sink = gst_element_factory_make("fakesink", nullptr);
    for(auto* element : {source, demux, parser, sink}) {
        if(element != nullptr) gst_bin_add(GST_BIN(pipeline), element);
    }
    bool hasFormat = false;
    if(source != nullptr && demux != nullptr && parser != nullptr && sink != nullptr && gst_element_link(source, demux) && gst_element_link(parser, sink)) {
        g_object_set(source, "location", path.string().c_str(), nullptr);
        g_signal_connect(demux, "pad-added", G_CALLBACK(linkPadToSink), parser);
        gst_element_set_state(pipeline, GST_STATE_PAUSED);
        GstBus* bus = gst_element_get_bus(pipeline);
        GstMessage* message = gst_bus_timed_pop_filtered(bus, 5 * GST_SECOND, static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_ASYNC_DONE));
        if(message != nullptr && GST_MESSAGE_TYPE(message) == GST_MESSAGE_ASYNC_DONE) {
            GstPad* pad = gst_element_get_static_pad(sink, "sink");
            GstCaps* caps = pad != nullptr ? gst_pad_get_current_caps(pad) : nullptr;
            if(caps != nullptr && gst_caps_get_size(caps) > 0) {
                const GstStructure* structure = gst_caps_get_structure(caps, 0);
                hasFormat = gst_structure_has_field(structure, "chroma-format") && gst_structure_has_field(structure, "bit-depth-luma");
            }
            if(caps != nullptr) gst_caps_unref(caps);
            if(pad != nullptr) gst_object_unref(pad);
        }
        if(message != nullptr) gst_message_unref(message);
        gst_object_unref(bus);
    }
    gst_element_set_state(pipeline, GST_STATE_NULL);
    gst_object_unref(pipeline);
    return hasFormat;
}

std::unique_ptr<GstPlayer> openFirst(const std::filesystem::path& path,
                                     const std::vector<Chain>& chains,
                                     const std::shared_ptr<spdlog::async_logger>& logger = nullptr) {
    const bool hasHardware = std::any_of(chains.begin(), chains.end(), [](const Chain& chain) { return chain.hardware; });
    const int frames = hasHardware ? containerFrameCount(path) : 0;
    const bool skipHardware = hasHardware && frames < kMinHardwareFrames;
    if(logger && skipHardware) {
        logger->info(
            "ReplayVideo does not use the hardware decoder for {}: {} frames, it needs {} or more", path.filename().string(), frames, kMinHardwareFrames);
    }
    std::vector<std::string> failedHardwareParsers;
    for(const auto& chain : chains) {
        if(chain.hardware && skipHardware) continue;
        if(chain.hardware && chain.parser != nullptr && !parsedCapsHaveFormat(path, chain)) {
            if(logger)
                logger->debug("ReplayVideo decoder chain {} {} skipped for {}: the stream caps have no chroma-format or bit-depth-luma",
                              chain.parser,
                              chain.decoder,
                              path.filename().string());
            failedHardwareParsers.emplace_back(chain.parser);
            continue;
        }
        auto player = std::make_unique<GstPlayer>();
        if(player->open(path, chain)) {
            const bool hardwareFailed = !chain.hardware && chain.parser != nullptr
                                        && std::find(failedHardwareParsers.begin(), failedHardwareParsers.end(), chain.parser) != failedHardwareParsers.end();
            if(logger && hardwareFailed) {
                logger->warn("ReplayVideo decodes {} with {} on the CPU: the hardware decoder did not open it", path.filename().string(), chain.decoder);
            } else if(logger) {
                logger->info("ReplayVideo decodes {} with {} ({})", path.filename().string(), chain.decoder, chain.hardware ? "hardware" : "CPU");
            }
            return player;
        }
        if(logger) logger->debug("ReplayVideo decoder chain {} {} did not open {}", chain.parser ? chain.parser : "-", chain.decoder, path.filename().string());
        if(chain.hardware && chain.parser != nullptr) failedHardwareParsers.emplace_back(chain.parser);
    }
    throw std::runtime_error("ReplayVideo missing decoder support for " + path.string());
}

std::vector<Chain> chainsFor(const std::string& name) {
    if(name.size() >= 4 && (name.rfind(".mp4") != std::string::npos || name.rfind(".mov") != std::string::npos)) {
        return {{"qtdemux", "h264parse", "qtic2vdec", false, true},
                {"qtdemux", "h265parse", "qtic2vdec", false, true},
                {"qtdemux", "h264parse", "avdec_h264", false},
                {"qtdemux", "h265parse", "avdec_h265", false},
                {"qtdemux", nullptr, "avdec_mjpeg", true}};
    }
    if(name.size() >= 4 && name.rfind(".avi") != std::string::npos) {
        return {{"avidemux", nullptr, "avdec_ffv1", false}, {"avidemux", nullptr, "avdec_mjpeg", true}};
    }
    if(name.rfind(".jpg") != std::string::npos || name.rfind(".jpeg") != std::string::npos) return {{nullptr, nullptr, "jpegdec", true}};
    if(name.rfind(".png") != std::string::npos) return {{nullptr, nullptr, "pngdec", false}};
    return {};
}

struct DecodedImage {
    std::unique_ptr<GstPlayer> player;
    SamplePtr sample{nullptr, gst_sample_unref};
};

DecodedImage decodeImage(const std::filesystem::path& path, const std::function<bool()>& alive) {
    DecodedImage decoded;
    decoded.player = openFirst(path, chainsFor(fileNameOf(path)));
    bool eos = false;
    decoded.sample.reset(pullSample(*decoded.player, eos, alive));
    if(!decoded.sample && !alive()) return decoded;
    if(!decoded.sample || !decoded.player->readGeometry(decoded.sample.get())) throw std::runtime_error("ReplayVideo image decode failed: " + path.string());
    return decoded;
}

}  // namespace

void alignToFrames(ReplayVideo::State& state, int frameCount) {
    if(!state.recorded || frameCount <= 0) return;
    std::vector<std::int64_t> sequences;
    if(state.compressedImages) {
        for(const auto& frame : state.frames) {
            const auto parsed = replay::classifyFrameFileName(frame.filename().string());
            if(!parsed) {
                sequences.clear();
                break;
            }
            sequences.push_back(parsed->sequence);
        }
    }
    state.metadata = replay::alignMetadata(state.metadata, frameCount, sequences);
    state.range = replay::RecordedRange{};
    for(const auto& message : state.metadata) state.range.add(*message, "ReplayVideo");
    state.range.setNominal(state.fpsSet, state.fps);
}

void readMetadata(const std::filesystem::path& path, ReplayVideo::State& state, int frameCount) {
    auto scan = replay::scanMcap(path, true, "ReplayVideo");
    state.metadata = std::move(scan.frames);
    state.range = scan.range;
    state.recorded = true;
    alignToFrames(state, frameCount);
    const auto& front = state.metadata.front();
    if(state.srcW > 0 && (static_cast<int>(front->getWidth()) != state.srcW || static_cast<int>(front->getHeight()) != state.srcH)) {
        throw std::runtime_error("ReplayVideo metadata frame size does not match: message 0 is " + std::to_string(front->getWidth()) + "x"
                                 + std::to_string(front->getHeight()));
    }
    if(frameCount > 0) state.count = frameCount;
}

namespace {

void logDecodeProgress(const std::shared_ptr<spdlog::async_logger>& logger, const std::string& hash, int done, int total) {
    if(!logger || total <= 0) return;
    const int stride = std::max(total / 10, 1);
    if(total < 10 || done == total || done % stride == 0) logger->info("Replay decode {} {}/{} frames", hash, done, total);
}

std::uint64_t sumFileBytes(const std::filesystem::path& directory) {
    std::uint64_t bytes = 0;
    for(const auto& entry : std::filesystem::directory_iterator(directory)) {
        if(!entry.is_regular_file()) continue;
        const auto size = static_cast<std::uint64_t>(entry.file_size());
        if(bytes > std::numeric_limits<std::uint64_t>::max() - size) throw std::runtime_error("Replay cache decoded size overflow");
        bytes += size;
    }
    return bytes;
}

std::vector<std::filesystem::path> listNv12Frames(const std::filesystem::path& directory) {
    std::vector<std::filesystem::path> frames;
    for(const auto& entry : std::filesystem::directory_iterator(directory)) {
        if(!entry.is_regular_file()) continue;
        const auto name = entry.path().filename().string();
        if(name.rfind("frame_", 0) != 0 || name.size() < 5 || name.compare(name.size() - 5, 5, ".nv12") != 0) continue;
        frames.push_back(entry.path());
    }
    std::sort(frames.begin(), frames.end());
    if(frames.empty()) throw std::runtime_error("ReplayVideo predecoded frame cannot be read: " + directory.string());
    return frames;
}

}  // namespace

std::string decodedIdentity(const ReplayVideo::State& state) {
    auto identity = replay::frameTypeName(state.outType) + " " + std::to_string(state.outW) + "x" + std::to_string(state.outH);
    if(!state.archiveEntry.empty()) identity += " " + state.archiveEntry;
    return identity;
}

void ensureContentHash(ReplayVideo::State& state) {
    if(!state.hash.empty()) return;
    if(state.media.empty()) throw std::runtime_error("ReplayVideo source is not prepared");
    state.hash = replay::cacheContentHash(state.media);
}

void copyDaiFrames(ReplayVideo::State& state, std::uint64_t nodeId, std::uint64_t token, bool persistent, const std::shared_ptr<spdlog::async_logger>& logger) {
    const CacheUser user{nodeId, token, persistent};
    ensureContentHash(state);
    const auto key = replay::decodedCacheKey(state.hash, decodedIdentity(state));
    std::filesystem::path stored;
    if(const auto found = replay::lookupCacheEntry(key)) {
        if(listFrameFiles(found->first).size() == state.frames.size() || !replay::dropIdleCacheEntry(key)) {
            replay::holdCacheEntry(key, user.nodeId, user.token, user.persistent);
            stored = found->first;
        }
    }
    if(stored.empty()) {
        replay::CacheSlotRequest request;
        request.key = key;
        request.kind = ReplayCacheKind::DECODED;
        request.sourceHash = state.hash;
        request.ownsFiles = true;
        for(const auto& frame : state.frames) request.sizeBytes += static_cast<std::uint64_t>(std::filesystem::file_size(frame));
        auto slot = replay::beginCacheEntry(user.nodeId, user.token, user.persistent, request);
        stored = slot.path;
        if(!slot.hit) {
            const int total = static_cast<int>(state.frames.size());
            int done = 0;
            try {
                for(const auto& frame : state.frames) {
                    std::filesystem::copy_file(frame, slot.path / frame.filename(), std::filesystem::copy_options::overwrite_existing);
                    logDecodeProgress(logger, state.hash, ++done, total);
                }
                request.sizeBytes = sumFileBytes(slot.path);
                stored = replay::commitCacheEntry(user.nodeId, user.token, user.persistent, request);
            } catch(...) {
                replay::abortCacheEntry(key);
                throw;
            }
        }
    }
    state.decodedKey = key;
    state.frames = listFrameFiles(stored);
    state.count = static_cast<int>(state.frames.size());
    state.dai = true;
}

void ReplayVideo::buildStage1() {
    if(state != nullptr) {
        state->vote.arm(state->clock, state->stopAtEnd && !state->loop);
        return;
    }
    if(properties.fpsSet && !std::isfinite(properties.fps)) throw std::runtime_error("ReplayVideo fps is not a finite number");
    if(properties.fpsSet && properties.fps < 0.f) throw std::runtime_error("ReplayVideo fps must be 0 or more");
    if(properties.sizeSet && (properties.width <= 0 || properties.height <= 0 || (properties.width % 2) != 0 || (properties.height % 2) != 0)) {
        throw std::runtime_error("ReplayVideo size " + std::to_string(properties.width) + "x" + std::to_string(properties.height) + " is not supported");
    }
    if(properties.resolvedPath.empty()) throw std::runtime_error("ReplayVideo source is not prepared");
    state = std::make_unique<State>();
    try {
        state->clock = replay::LoopClock::of(getParentPipeline().impl());
        state->hash = properties.sourceHash;
        state->loop = properties.loop;
        state->stopAtEnd = properties.stopPipelineAtEnd;
        state->fpsSet = properties.fpsSet && properties.fps > 0.f && std::isfinite(properties.fps);
        state->fps = properties.fps;
        const auto originalName = fileNameOf(properties.sourcePath);
        std::filesystem::path media(properties.resolvedPath);
        auto recording = std::make_unique<RecordingReadLease>();
        recording->acquire(media);
        if(!std::filesystem::exists(media)) throw std::runtime_error("ReplayVideo source is missing: " + media.string());
        if(!std::filesystem::is_directory(media) && (replay::isArchiveName(originalName) || replay::isArchiveName(fileNameOf(media)))) {
            holdScratch(state->scratchLeases, unpackScratchName(media, state->hash));
            const auto root = extractArchive(media, state->hash);
            media = properties.archiveEntrySet ? replay::resolveArchiveEntry(root, properties.archiveEntry, false) : replay::selectReplayArchiveSource(root);
            state->archiveEntry = std::filesystem::relative(media, root).generic_string();
        }
        state->media = media;
        const auto mediaName = fileNameOf(media);
        if(std::filesystem::is_directory(media) || mediaName.rfind(".dai") != std::string::npos) {
            bool mjpeg = false;
            if(std::filesystem::is_directory(media)) {
                const auto listed = listClosedFrames(media);
                for(const auto& frame : listed.frames) state->frames.push_back(frame.path);
                mjpeg = listed.mjpegDai;
            } else {
                state->frames = {media};
            }
            state->dai = replay::lowerExtension(state->frames.front()) == ".dai";
            state->compressedImages = !state->dai;
            state->count = static_cast<int>(state->frames.size());
            for(const auto& frame : state->frames) requireReadablePayload(frame, fileNameOf(frame));
            if(state->dai) {
                const bool predecodeAll = properties.decodeMode == static_cast<std::int32_t>(ReplayDecodeMode::PRE_DECODE);
                for(std::size_t index = 0; index < state->frames.size(); index++) {
                    const bool full = predecodeAll || index == 0;
                    const auto probe = full ? replay::readDai(state->frames[index]) : replay::probeDaiHeader(state->frames[index]);
                    if(full) replay::checkPlaneLayout(*probe, fileNameOf(state->frames[index]));
                    if(index == 0) {
                        state->srcW = static_cast<int>(probe->getWidth());
                        state->srcH = static_cast<int>(probe->getHeight());
                        const auto sourceType = probe->getType();
                        state->passthrough = !properties.outFrameTypeSet && !properties.sizeSet && !mjpeg;
                        if(state->passthrough) {
                            state->outType = sourceType;
                        } else if(!replay::isReplayOutType(sourceType)) {
                            throw std::runtime_error(std::string("ReplayVideo output type is not supported: ") + replay::frameTypeName(sourceType));
                        } else {
                            state->outType = properties.outFrameTypeSet ? static_cast<ImgFrame::Type>(properties.outFrameType)
                                             : mjpeg                    ? ImgFrame::Type::YUV420p
                                                                        : sourceType;
                            if(!replay::isReplayOutType(state->outType)) {
                                throw std::runtime_error(std::string("ReplayVideo output type is not supported: ") + replay::frameTypeName(state->outType));
                            }
                        }
                    }
                    state->range.add(*probe, "ReplayVideo");
                }
                state->recorded = true;
            } else {
                for(std::size_t index = 0; index < state->frames.size(); ++index) {
                    const auto decoded = decodeImage(state->frames[index], [this] { return !state->stopping.load(); });
                    if(!decoded.sample) throw std::runtime_error("ReplayVideo preparation cancelled");
                    if(index == 0) {
                        state->srcW = decoded.player->width;
                        state->srcH = decoded.player->height;
                        state->fullRange = decoded.player->fullRange;
                    } else if(decoded.player->width != state->srcW || decoded.player->height != state->srcH) {
                        throw std::runtime_error("ReplayVideo frame size changed: " + state->frames[index].string());
                    }
                }
            }
        } else {
            const auto fromMedia = chainsFor(mediaName);
            const auto chains = !fromMedia.empty() ? fromMedia : chainsFor(originalName);
            if(chains.empty()) throw std::runtime_error("ReplayVideo unknown extension");
            requireReadablePayload(media, !fromMedia.empty() ? mediaName : originalName);
            state->player = openFirst(media, chains, logger);
            bool eos = false;
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            SamplePtr sample(pullSample(*state->player, eos, [&] { return std::chrono::steady_clock::now() < deadline && !state->stopping.load(); }),
                             gst_sample_unref);
            if(!sample || !state->player->readGeometry(sample.get())) throw std::runtime_error("ReplayVideo frame decode failed: " + media.string());
            sample.reset();
            state->count = state->player->estimatedCount();
            state->player->restart();
            state->srcW = state->player->width;
            state->srcH = state->player->height;
            state->fullRange = state->player->fullRange;
        }
        if(!properties.sizeSet && state->srcW > 0 && ((state->srcW % 2) != 0 || (state->srcH % 2) != 0)) {
            throw std::runtime_error("ReplayVideo size " + std::to_string(state->srcW) + "x" + std::to_string(state->srcH) + " is not supported");
        }
        state->outW = properties.sizeSet ? properties.width : state->srcW;
        state->outH = properties.sizeSet ? properties.height : state->srcH;
        if(!state->dai) {
            state->outType = properties.outFrameTypeSet ? static_cast<ImgFrame::Type>(properties.outFrameType) : ImgFrame::Type::YUV420p;
        }
        if(!state->passthrough && !replay::isReplayOutType(state->outType)) {
            throw std::runtime_error(std::string("ReplayVideo output type is not supported: ") + replay::frameTypeName(state->outType));
        }
        std::filesystem::path metadata;
        if(!properties.resolvedMetadataPath.empty())
            metadata = properties.resolvedMetadataPath;
        else if(properties.metadataPathSet)
            metadata = properties.metadataPath;
        else {
            auto sibling = state->media;
            if(std::filesystem::is_directory(sibling) && !state->frames.empty()) {
                const auto stem = state->frames.front().stem().string();
                sibling /= stem.substr(0, stem.rfind('_')) + ".mcap";
            } else {
                sibling.replace_extension(".mcap");
            }
            if(std::filesystem::exists(sibling)) metadata = sibling;
        }
        if(properties.metadataPathSet && !metadata.empty() && !std::filesystem::is_regular_file(metadata)) {
            throw std::runtime_error("ReplayVideo metadata file is missing: " + metadata.string());
        }
        if(state->dai && !metadata.empty() && logger) logger->warn("ReplayVideo ignored metadata file for a .dai stream: {}", metadata.string());
        if(!state->dai && !metadata.empty() && std::filesystem::exists(metadata)) readMetadata(metadata, *state, state->count);
        if(state->recorded) state->range.setNominal(state->fpsSet, state->fps);
        const bool predecode = properties.decodeMode == static_cast<std::int32_t>(ReplayDecodeMode::PRE_DECODE);
        const auto user = cacheUser(*this, state->clock, properties.persistentUpload);
        if(predecode && state->dai) copyDaiFrames(*state, user.nodeId, user.token, user.persistent, logger);
        if(predecode && (state->player != nullptr || state->compressedImages)) {
            ensureContentHash(*state);
            const auto key = replay::decodedCacheKey(state->hash, decodedIdentity(*state));
            state->predecodedStride = state->srcW + state->srcW % 2;
            state->predecodedUvOffset = state->predecodedStride * state->srcH;
            std::filesystem::path stored;
            if(const auto found = replay::lookupCacheEntry(key)) {
                const auto frames = listNv12Frames(found->first);
                if(state->count <= 0 || static_cast<int>(frames.size()) == state->count || !replay::dropIdleCacheEntry(key)) {
                    replay::holdCacheEntry(key, user.nodeId, user.token, user.persistent);
                    stored = found->first;
                }
            }
            if(stored.empty()) {
                const int expected = state->count;
                replay::CacheSlotRequest request;
                request.key = key;
                request.kind = ReplayCacheKind::DECODED;
                request.sourceHash = state->hash;
                request.ownsFiles = true;
                if(expected > 0) request.sizeBytes = static_cast<std::uint64_t>(expected) * nv12StoredBytes(state->srcW, state->srcH);
                auto slot = replay::beginCacheEntry(user.nodeId, user.token, user.persistent, request);
                stored = slot.path;
                if(!slot.hit) {
                    try {
                        int index = 0;
                        std::uint64_t written = 0;
                        while(!state->stopping.load()) {
                            DecodedImage decoded;
                            GstPlayer* player = state->player.get();
                            SamplePtr sample(nullptr, gst_sample_unref);
                            if(state->compressedImages) {
                                if(index >= state->count) break;
                                decoded = decodeImage(state->frames[static_cast<std::size_t>(index)], [this] { return !state->stopping.load(); });
                                if(!decoded.sample) break;
                                player = decoded.player.get();
                                sample = std::move(decoded.sample);
                            } else {
                                bool eos = false;
                                sample.reset(pullSample(*player, eos, [this] { return !state->stopping.load(); }));
                                if(!sample) {
                                    if(!eos) throw std::runtime_error("ReplayVideo frame decode failed");
                                    break;
                                }
                            }
                            char name[32];
                            std::snprintf(name, sizeof(name), "frame_%08d.nv12", index);
                            saveNv12Sample(*player, sample.get(), slot.path / name, key, written);
                            ++index;
                            if(expected > 0) logDecodeProgress(logger, state->hash, index, expected);
                        }
                        if(state->stopping.load()) throw std::runtime_error("ReplayVideo preparation cancelled");
                        if(index == 0 || (expected > 0 && index != expected)) throw std::runtime_error("ReplayVideo frame decode failed");
                        if(expected <= 0) logDecodeProgress(logger, state->hash, index, index);
                        alignToFrames(*state, index);
                        request.sizeBytes = sumFileBytes(slot.path);
                        stored = replay::commitCacheEntry(user.nodeId, user.token, user.persistent, request);
                    } catch(...) {
                        replay::abortCacheEntry(key);
                        throw;
                    }
                }
            }
            state->decodedKey = key;
            state->frames = listNv12Frames(stored);
            state->count = static_cast<int>(state->frames.size());
            if(state->player) state->player->close();
            state->player.reset();
            state->compressedImages = false;
        }
        if(state->recorded) state->clock->join(state->range);
        state->recording = std::move(recording);
    } catch(...) {
        if(state) releaseDecodedHold(state->decodedKey, cacheUser(*this, state->clock, properties.persistentUpload));
        state.reset();
        throw;
    }
    state->vote.arm(state->clock, state->stopAtEnd && !state->loop);
}

void ReplayVideo::stop() {
    if(state != nullptr) {
        state->stopping = true;
        if(state->player != nullptr) state->player->close();
    }
    ThreadedNode::stop();
}

void ReplayVideo::run() {
    if(state == nullptr) throw std::runtime_error("ReplayVideo source is not prepared");
    if(state->clock == nullptr) state->clock = replay::LoopClock::of(getParentPipeline().impl());
    const replay::LoopClock::Run loopRun(*state->clock);
    const RunHold runHold(runKeys(state->hash, properties.resolvedMetadataPath, state->decodedKey),
                          cacheUser(*this, state->clock, properties.persistentUpload));
    const auto alive = [this] { return mainLoop() && !state->stopping.load(); };
    replay::PlaybackStream stream;
    stream.count = state->count;
    stream.loop = state->loop;
    stream.fps = state->fpsSet ? state->fps : 0.f;
    stream.nominal = state->range.nominal;
    stream.clock = state->clock;
    stream.rewind = [this] {
        if(state->player != nullptr) state->player->restart();
    };
    stream.ended = [this, &stream](int sent) {
        const int got = state->count <= 0 ? sent : ((sent % state->count) == 0 && sent > 0 ? state->count : sent % state->count);
        if(got <= 0) throw std::runtime_error("ReplayVideo frame decode failed");
        if(state->count <= 0) {
            alignToFrames(*state, got);
            state->count = got;
            stream.count = got;
            stream.nominal = state->range.nominal;
            if(state->recorded) state->clock->join(state->range);
        } else if(got != state->count) {
            throw std::runtime_error("ReplayVideo frame decode failed");
        }
    };
    stream.next = [this, &alive](int index, int sent) -> std::optional<replay::PlaybackItem> {
        std::shared_ptr<ImgFrame> frame;
        std::optional<replay::RecordedTime> timing;
        if(state->dai) {
            frame = replay::readDai(state->frames[static_cast<std::size_t>(index)]);
            replay::checkPlaneLayout(*frame, fileNameOf(state->frames[static_cast<std::size_t>(index)]));
            timing = replay::RecordedTime::of(*frame);
            if(!state->passthrough) frame = replay::convertPixels(frame, state->outType, state->outW, state->outH);
        } else if(state->compressedImages) {
            const auto decoded = decodeImage(state->frames[static_cast<std::size_t>(index)], alive);
            if(!decoded.sample) return std::nullopt;
            frame = frameFromSample(*decoded.player, decoded.sample.get(), state->outType, state->outW, state->outH);
        } else if(state->player != nullptr) {
            bool eos = false;
            SamplePtr sample(pullSample(*state->player, eos, alive), gst_sample_unref);
            if(sample == nullptr) return std::nullopt;
            frame = frameFromSample(*state->player, sample.get(), state->outType, state->outW, state->outH);
        } else {
            std::ifstream input(state->frames[static_cast<std::size_t>(index)], std::ios::binary);
            const auto chromaRows = state->srcH / 2 + state->srcH % 2;
            std::vector<std::uint8_t> bytes(static_cast<std::size_t>(state->predecodedUvOffset)
                                            + static_cast<std::size_t>(state->predecodedStride) * chromaRows);
            input.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
            if(!input) throw std::runtime_error("ReplayVideo predecoded frame cannot be read: " + state->frames[static_cast<std::size_t>(index)].string());
            frame = frameFromNv12(bytes.data(),
                                  state->predecodedStride,
                                  state->predecodedUvOffset,
                                  state->srcW,
                                  state->srcH,
                                  state->outType,
                                  state->outW,
                                  state->outH,
                                  state->fullRange,
                                  nullptr);
        }
        if(!state->dai && state->recorded && index < static_cast<int>(state->metadata.size())) {
            const auto& metadata = state->metadata[static_cast<std::size_t>(index)];
            timing = replay::RecordedTime::of(*metadata);
            frame->sourceFb = metadata->sourceFb;
            frame->cam = metadata->cam;
            frame->instanceNum = metadata->instanceNum;
            frame->category = metadata->category;
            if(metadata->transformation.getSize().first != 0) frame->transformation = metadata->transformation;
        }
        if(!state->recorded) timing.reset();
        if(!timing) {
            frame->setSequenceNum(sent);
            frame->setTimestampSystem(std::nullopt);
        }
        if(!state->passthrough && state->srcW > 0 && (state->outW != state->srcW || state->outH != state->srcH)
           && frame->transformation.getSize().first == static_cast<std::size_t>(state->srcW)
           && frame->transformation.getSize().second == static_cast<std::size_t>(state->srcH)) {
            frame->transformation.addScale(static_cast<float>(state->outW) / static_cast<float>(state->srcW),
                                           static_cast<float>(state->outH) / static_cast<float>(state->srcH));
        }
        return replay::PlaybackItem{frame, timing};
    };
    replay::playToEnd(*this, out, stream, alive, state->vote, state->stopAtEnd && !state->loop);
}

void ReplayMetadataOnly::buildStage1() {
    if(state != nullptr) {
        state->vote.arm(state->clock, state->stopAtEnd && !state->loop);
        return;
    }
    if(properties.fpsSet && !std::isfinite(properties.fps)) throw std::runtime_error("ReplayMetadataOnly fps is not a finite number");
    if(properties.fpsSet && properties.fps < 0.f) throw std::runtime_error("ReplayMetadataOnly fps must be 0 or more");
    if(properties.resolvedPath.empty()) throw std::runtime_error("ReplayMetadataOnly source is not prepared");
    state = std::make_unique<State>();
    try {
        state->clock = replay::LoopClock::of(getParentPipeline().impl());
        state->hash = properties.sourceHash;
        state->loop = properties.loop;
        state->stopAtEnd = properties.stopPipelineAtEnd;
        state->fpsSet = properties.fpsSet && properties.fps > 0.f && std::isfinite(properties.fps);
        state->fps = properties.fps;
        std::filesystem::path media(properties.resolvedPath);
        auto recording = std::make_unique<RecordingReadLease>();
        recording->acquire(media);
        if(!std::filesystem::exists(media)) throw std::runtime_error("ReplayMetadataOnly source is missing: " + media.string());
        const auto originalName = fileNameOf(properties.sourcePath);
        if(replay::isArchiveName(originalName) || replay::isArchiveName(fileNameOf(media)) || std::filesystem::is_directory(media)) {
            std::filesystem::path root = media;
            if(!std::filesystem::is_directory(media)) {
                holdScratch(state->scratchLeases, unpackScratchName(media, state->hash));
                root = extractArchive(media, state->hash);
            }
            if(properties.archiveEntry.empty()) throw std::runtime_error("ReplayMetadataOnly source is not an mcap file: " + media.string());
            media = replay::resolveArchiveEntry(root, properties.archiveEntry, true);
        }
#ifndef DEPTHAI_ENABLE_PROTOBUF
        (void)media;
        throw std::runtime_error("ReplayMetadataOnly of .mcap recordings requires protobuf support");
#else
        const auto scan = replay::scanMcap(media, false, "ReplayMetadataOnly");
        state->datatype = static_cast<std::int32_t>(scan.datatype);
        state->count = scan.range.count;
        state->range = scan.range;
        state->range.setNominal(state->fpsSet, state->fps);
        state->clock->join(state->range);
        state->media = media;
        state->recording = std::move(recording);
#endif
    } catch(...) {
        state.reset();
        throw;
    }
    state->vote.arm(state->clock, state->stopAtEnd && !state->loop);
}

void ReplayMetadataOnly::run() {
    if(state == nullptr || state->media.empty()) throw std::runtime_error("ReplayMetadataOnly source is not prepared");
#ifndef DEPTHAI_ENABLE_PROTOBUF
    throw std::runtime_error("ReplayMetadataOnly of .mcap recordings requires protobuf support");
#else
    if(state->clock == nullptr) state->clock = replay::LoopClock::of(getParentPipeline().impl());
    const replay::LoopClock::Run loopRun(*state->clock);
    const RunHold runHold(runKeys(state->hash, {}), cacheUser(*this, state->clock, properties.persistentUpload));
    utility::BytePlayer player;
    player.init(state->media.string());
    replay::PlaybackStream stream;
    stream.count = state->count;
    stream.loop = state->loop;
    stream.fps = state->fpsSet ? state->fps : 0.f;
    stream.nominal = state->range.nominal;
    stream.clock = state->clock;
    stream.rewind = [&player] { player.restart(); };
    stream.next = [&](int, int) -> std::optional<replay::PlaybackItem> {
        auto message = replay::nextRecordedBuffer(player, state->datatype);
        if(message == nullptr) return std::nullopt;
        const auto recorded = replay::RecordedTime::of(*message);
        return replay::PlaybackItem{std::move(message), recorded};
    };
    replay::playToEnd(*this, out, stream, [this] { return mainLoop(); }, state->vote, state->stopAtEnd && !state->loop);
#endif
}

std::tuple<int, int, double> replayCacheSourceSize(const std::string& absolutePath) {
    const std::filesystem::path path(absolutePath);
    if(!path.is_absolute()) throw std::runtime_error("ReplayVideo device path must be absolute: " + absolutePath);
    if(!std::filesystem::exists(path)) throw std::runtime_error("ReplayVideo source is missing: " + absolutePath);
    if(std::filesystem::is_directory(path)) {
        const auto frames = listFrameFiles(path);
        if(replay::lowerExtension(frames.front()) == ".dai") {
            const auto frame = replay::probeDaiHeader(frames.front());
            return {static_cast<int>(frame->getWidth()), static_cast<int>(frame->getHeight()), 0.0};
        }
        auto player = openFirst(frames.front(), chainsFor(fileNameOf(frames.front())));
        bool eos = false;
        GstSample* sample = player->pull(eos);
        if(sample == nullptr || !player->readGeometry(sample)) throw std::runtime_error("ReplayVideo source size is not set");
        const auto size = std::tuple<int, int, double>{player->width, player->height, player->fps};
        gst_sample_unref(sample);
        return size;
    }
    const auto chains = chainsFor(fileNameOf(path));
    if(chains.empty()) throw std::runtime_error("ReplayVideo source size is not set");
    auto player = openFirst(path, chains);
    bool eos = false;
    GstSample* sample = nullptr;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(sample == nullptr && std::chrono::steady_clock::now() < deadline) {
        sample = player->pull(eos);
        if(eos) break;
    }
    if(sample == nullptr || !player->readGeometry(sample)) throw std::runtime_error("ReplayVideo source size is not set");
    const auto size = std::tuple<int, int, double>{player->width, player->height, player->fps};
    gst_sample_unref(sample);
    return size;
}

}  // namespace gate
}  // namespace dai
