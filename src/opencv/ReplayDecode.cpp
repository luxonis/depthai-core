#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <magic_enum/magic_enum.hpp>
#include <map>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>
#include <set>
#include <stdexcept>

#include "ReplayInternal.hpp"
#include "depthai/pipeline/datatype/EncodedFrame.hpp"
#include "depthai/utility/ImageManipImpl.hpp"
#include "imgproc/Color.hpp"
#include "imgproc/Convert.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/Resize.hpp"
#include "utility/CvMatViews.hpp"
#include "utility/ImgFrameView.hpp"
#include "utility/RecordReplayImpl.hpp"

#ifdef DEPTHAI_ENABLE_PROTOBUF
    #include "depthai/schemas/EncodedFrame.pb.h"
    #include "depthai/schemas/ImgFrame.pb.h"
    #include "depthai/schemas/common.pb.h"
#endif

namespace dai {
namespace replay {
namespace {

[[noreturn]] void fail(const std::string& message) {
    throw std::runtime_error(message);
}

bool isVideoName(const std::filesystem::path& path) {
    const auto ext = lowerExtension(path);
    return ext == ".mp4" || ext == ".avi" || ext == ".mkv" || ext == ".mov" || ext == ".m4v";
}

std::uint64_t fileSizeOf(const std::filesystem::path& path) {
    std::error_code error;
    const auto size = std::filesystem::file_size(path, error);
    if(error) return 0;
    return static_cast<std::uint64_t>(size);
}

std::uint32_t pngBigEndian(const unsigned char* bytes) {
    return (static_cast<std::uint32_t>(bytes[0]) << 24) | (static_cast<std::uint32_t>(bytes[1]) << 16) | (static_cast<std::uint32_t>(bytes[2]) << 8)
           | static_cast<std::uint32_t>(bytes[3]);
}

std::pair<int, int> pngSize(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    unsigned char header[26] = {};
    in.read(reinterpret_cast<char*>(header), 26);
    static const unsigned char kSig[8] = {0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a};
    if(!in || std::memcmp(header, kSig, 8) != 0 || std::memcmp(header + 12, "IHDR", 4) != 0) fail("ReplayVideo png header is not valid: " + path.string());
    const int bitDepth = header[24];
    const int colorType = header[25];
    if(bitDepth == 16) fail("ReplayVideo png bit depth 16 is not supported: " + path.string());
    if(colorType == 3) fail("ReplayVideo png palette is not supported: " + path.string());
    const auto width = pngBigEndian(header + 16);
    const auto height = pngBigEndian(header + 20);
    if(width == 0 || height == 0 || width > static_cast<std::uint32_t>(std::numeric_limits<int>::max())
       || height > static_cast<std::uint32_t>(std::numeric_limits<int>::max())) {
        fail("ReplayVideo png header is not valid: " + path.string());
    }
    return {static_cast<int>(width), static_cast<int>(height)};
}

std::pair<int, int> jpegSize(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    unsigned char marker[2] = {};
    in.read(reinterpret_cast<char*>(marker), 2);
    if(!in || marker[0] != 0xff || marker[1] != 0xd8) fail("ReplayVideo jpeg header is not valid: " + path.string());
    while(in) {
        unsigned char byte = 0;
        do {
            in.read(reinterpret_cast<char*>(&byte), 1);
        } while(in && byte != 0xff);
        do {
            in.read(reinterpret_cast<char*>(&byte), 1);
        } while(in && byte == 0xff);
        if(!in) break;
        if(byte == 0xd9 || byte == 0xda) break;
        unsigned char lengthBytes[2] = {};
        in.read(reinterpret_cast<char*>(lengthBytes), 2);
        const int length = (lengthBytes[0] << 8) | lengthBytes[1];
        if(length < 2) fail("ReplayVideo jpeg header is not valid: " + path.string());
        if((byte >= 0xc0 && byte <= 0xc3) || (byte >= 0xc5 && byte <= 0xc7) || (byte >= 0xc9 && byte <= 0xcb) || (byte >= 0xcd && byte <= 0xcf)) {
            unsigned char sof[5] = {};
            in.read(reinterpret_cast<char*>(sof), 5);
            const int height = (sof[1] << 8) | sof[2];
            const int width = (sof[3] << 8) | sof[4];
            return {width, height};
        }
        in.seekg(length - 2, std::ios::cur);
    }
    fail("ReplayVideo jpeg header is not valid: " + path.string());
}

#ifdef DEPTHAI_ENABLE_PROTOBUF
class ProtoCursor {
    std::ifstream& in;

   public:
    explicit ProtoCursor(std::ifstream& input) : in(input) {}

    bool readVarint(std::uint64_t& budget, std::uint64_t& value) {
        value = 0;
        for(int shift = 0; shift < 64; shift += 7) {
            if(budget == 0) return false;
            char byte = 0;
            if(!in.read(&byte, 1)) return false;
            --budget;
            const auto bits = static_cast<std::uint64_t>(static_cast<unsigned char>(byte));
            value |= (bits & 0x7fu) << shift;
            if((bits & 0x80u) == 0) return true;
        }
        return false;
    }

    bool skip(std::uint64_t& budget, std::uint64_t count) {
        if(count > budget) return false;
        if(count == 0) return true;
        in.seekg(static_cast<std::streamoff>(count), std::ios::cur);
        if(!in) return false;
        budget -= count;
        return true;
    }

    bool readString(std::uint64_t& budget, std::string& out, std::uint64_t count) {
        if(count > budget || count > 512) return false;
        out.assign(static_cast<std::size_t>(count), '\0');
        if(count > 0 && !in.read(out.data(), static_cast<std::streamsize>(count))) return false;
        budget -= count;
        return static_cast<bool>(in);
    }

    bool skipField(std::uint64_t& budget, std::uint64_t wire) {
        if(wire == 0) {
            std::uint64_t ignored = 0;
            return readVarint(budget, ignored);
        }
        if(wire == 1) return skip(budget, 8);
        if(wire == 5) return skip(budget, 4);
        if(wire != 2) return false;
        std::uint64_t length = 0;
        return readVarint(budget, length) && skip(budget, length);
    }

    bool takeLength(std::uint64_t& budget, std::uint64_t& length) {
        if(!readVarint(budget, length) || length > budget) return false;
        budget -= length;
        return true;
    }
};

struct ProtoKey {
    std::uint64_t field = 0;
    std::uint64_t wire = 0;
};

bool readKey(ProtoCursor& cursor, std::uint64_t& budget, ProtoKey& key) {
    std::uint64_t raw = 0;
    if(!cursor.readVarint(budget, raw)) return false;
    key.field = raw >> 3;
    key.wire = raw & 7u;
    return key.field != 0;
}
#endif

struct DaiHeader {
    int width = 0;
    int height = 0;
    ImgFrame::Type type = ImgFrame::Type::NONE;
    bool mjpeg = false;
    bool passthrough = false;
    std::int64_t sequenceNum = 0;
    std::chrono::steady_clock::time_point timestamp{};
    std::chrono::steady_clock::time_point timestampDevice{};
    std::optional<std::chrono::system_clock::time_point> timestampSystem;
};

#ifdef DEPTHAI_ENABLE_PROTOBUF
struct ClockParts {
    bool present = false;
    std::int64_t sec = 0;
    std::int64_t nsec = 0;
};

bool readClock(ProtoCursor& cursor, std::uint64_t budget, ClockParts& clock) {
    while(budget > 0) {
        ProtoKey key;
        if(!readKey(cursor, budget, key)) return false;
        if(key.wire == 0 && (key.field == 1 || key.field == 2)) {
            std::uint64_t value = 0;
            if(!cursor.readVarint(budget, value)) return false;
            if(key.field == 1)
                clock.sec = static_cast<std::int64_t>(value);
            else
                clock.nsec = static_cast<std::int64_t>(value);
            clock.present = true;
        } else if(!cursor.skipField(budget, key.wire)) {
            return false;
        }
    }
    return true;
}

std::chrono::steady_clock::time_point toSteady(const ClockParts& clock) {
    if(!clock.present) return {};
    const auto total = std::chrono::seconds(clock.sec) + std::chrono::nanoseconds(clock.nsec);
    return std::chrono::time_point<std::chrono::steady_clock>(std::chrono::duration_cast<std::chrono::steady_clock::duration>(total));
}

std::optional<std::chrono::system_clock::time_point> toSystem(const ClockParts& clock) {
    if(!clock.present) return std::nullopt;
    const auto total = std::chrono::seconds(clock.sec) + std::chrono::nanoseconds(clock.nsec);
    return std::chrono::time_point<std::chrono::system_clock>(std::chrono::duration_cast<std::chrono::system_clock::duration>(total));
}

bool fitUint32(std::uint64_t value, std::uint32_t& out) {
    if(value > std::numeric_limits<std::uint32_t>::max()) return false;
    out = static_cast<std::uint32_t>(value);
    return true;
}

bool readSpecs(ProtoCursor& cursor, std::uint64_t budget, int& type, std::uint32_t& width, std::uint32_t& height) {
    while(budget > 0) {
        ProtoKey key;
        if(!readKey(cursor, budget, key)) return false;
        if(key.wire == 0 && key.field >= 1 && key.field <= 3) {
            std::uint64_t value = 0;
            if(!cursor.readVarint(budget, value)) return false;
            if(key.field == 1) {
                if(value > static_cast<std::uint64_t>(std::numeric_limits<int>::max())) return false;
                type = static_cast<int>(value);
            } else if(key.field == 2) {
                if(!fitUint32(value, width)) return false;
            } else if(!fitUint32(value, height)) {
                return false;
            }
        } else if(!cursor.skipField(budget, key.wire)) {
            return false;
        }
    }
    return true;
}

bool dimension(std::uint32_t value, int& out) {
    if(value == 0 || value > static_cast<std::uint32_t>(std::numeric_limits<int>::max())) return false;
    out = static_cast<int>(value);
    return true;
}
#endif

DaiHeader readDaiHeader(const std::filesystem::path& path) {
#ifndef DEPTHAI_ENABLE_PROTOBUF
    (void)path;
    fail("ReplayVideo of .dai frames requires protobuf support");
#else
    const auto bytes = fileSizeOf(path);
    std::ifstream file(path, std::ios::binary);
    if(!file || bytes == 0) fail("ReplayVideo source cannot be read: " + path.string());
    ProtoCursor cursor(file);
    std::uint64_t budget = bytes;
    std::string schema;
    bool sawMessage = false;
    DaiHeader header;
    const auto imageSchema = proto::img_frame::ImgFrame::descriptor()->full_name();
    const auto encodedSchema = proto::encoded_frame::EncodedFrame::descriptor()->full_name();
    while(budget > 0) {
        ProtoKey key;
        if(!readKey(cursor, budget, key)) fail("ReplayVideo dai envelope is not valid: " + path.string());
        if(key.wire == 2 && (key.field == 1 || key.field == 3)) {
            std::uint64_t length = 0;
            if(!cursor.takeLength(budget, length)) fail("ReplayVideo dai envelope is not valid: " + path.string());
            if(key.field == 1) {
                if(!cursor.readString(length, schema, length)) fail("ReplayVideo dai envelope is not valid: " + path.string());
                continue;
            }
            if(schema != imageSchema && schema != encodedSchema) fail("ReplayVideo dai message type is not supported: " + path.string());
            const bool image = schema == imageSchema;
            std::uint64_t inner = length;
            int rawType = 0;
            std::uint32_t width = 0;
            std::uint32_t height = 0;
            int profile = 0;
            ClockParts timestamp;
            ClockParts timestampDevice;
            ClockParts timestampSystem;
            bool sawSequence = false;
            while(inner > 0) {
                ProtoKey field;
                if(!readKey(cursor, inner, field)) fail("ReplayVideo dai envelope is not valid: " + path.string());
                const bool clockField = field.wire == 2
                                        && ((image && (field.field == 1 || field.field == 2 || field.field == 12))
                                            || (!image && (field.field == 13 || field.field == 14 || field.field == 17)));
                const bool specsField = image && field.wire == 2 && field.field == 4;
                const bool dataField = field.wire == 2 && ((image && field.field == 11) || (!image && field.field == 16));
                if(specsField || clockField) {
                    std::uint64_t nested = 0;
                    if(!cursor.takeLength(inner, nested)) fail("ReplayVideo dai envelope is not valid: " + path.string());
                    bool ok = false;
                    if(specsField) {
                        ok = readSpecs(cursor, nested, rawType, width, height);
                    } else if((image && field.field == 1) || (!image && field.field == 13)) {
                        ok = readClock(cursor, nested, timestamp);
                    } else if((image && field.field == 2) || (!image && field.field == 14)) {
                        ok = readClock(cursor, nested, timestampDevice);
                    } else {
                        ok = readClock(cursor, nested, timestampSystem);
                    }
                    if(!ok) fail("ReplayVideo dai envelope is not valid: " + path.string());
                } else if(field.wire == 0
                          && ((image && field.field == 3) || (!image && (field.field == 3 || field.field == 4 || field.field == 7 || field.field == 12)))) {
                    std::uint64_t value = 0;
                    if(!cursor.readVarint(inner, value)) fail("ReplayVideo dai envelope is not valid: " + path.string());
                    if(image && field.field == 3) {
                        header.sequenceNum = static_cast<std::int64_t>(value);
                        sawSequence = true;
                    } else if(!image && field.field == 3) {
                        if(!fitUint32(value, width)) fail("ReplayVideo dai envelope is not valid: " + path.string());
                    } else if(!image && field.field == 4) {
                        if(!fitUint32(value, height)) fail("ReplayVideo dai envelope is not valid: " + path.string());
                    } else if(!image && field.field == 7) {
                        if(value > 2) fail("ReplayVideo dai message type is not supported: " + path.string());
                        profile = static_cast<int>(value);
                    } else if(!image && field.field == 12) {
                        header.sequenceNum = static_cast<std::int64_t>(value);
                        sawSequence = true;
                    }
                } else if(dataField) {
                    std::uint64_t payload = 0;
                    if(!cursor.takeLength(inner, payload) || !cursor.skip(payload, payload)) fail("ReplayVideo dai envelope is not valid: " + path.string());
                } else if(!cursor.skipField(inner, field.wire)) {
                    fail("ReplayVideo dai envelope is not valid: " + path.string());
                }
            }
            if(!dimension(width, header.width) || !dimension(height, header.height)) fail("ReplayVideo dai envelope is not valid: " + path.string());
            if(image) {
                if(!magic_enum::enum_contains(static_cast<ImgFrame::Type>(rawType))) fail("ReplayVideo dai envelope is not valid: " + path.string());
                header.type = static_cast<ImgFrame::Type>(rawType);
                if(header.type == ImgFrame::Type::BITSTREAM) fail("ReplayVideo BITSTREAM is not supported: " + path.string());
                header.passthrough = !isReplayOutType(header.type);
            } else {
                if(profile == static_cast<int>(EncodedFrame::Profile::AVC) || profile == static_cast<int>(EncodedFrame::Profile::HEVC)) {
                    fail("ReplayVideo H264 or H265 EncodedFrame is not supported in .dai: " + path.string());
                }
                if(profile != static_cast<int>(EncodedFrame::Profile::JPEG)) fail("ReplayVideo dai message type is not supported: " + path.string());
                header.mjpeg = true;
                header.type = ImgFrame::Type::NV12;
                header.passthrough = false;
            }
            if(!sawSequence) header.sequenceNum = 0;
            header.timestamp = toSteady(timestamp);
            header.timestampDevice = toSteady(timestampDevice);
            header.timestampSystem = toSystem(timestampSystem);
            sawMessage = true;
            break;
        }
        if(!cursor.skipField(budget, key.wire)) fail("ReplayVideo dai envelope is not valid: " + path.string());
    }
    if(!sawMessage) fail("ReplayVideo dai envelope is not valid: " + path.string());
    if(!file) fail("ReplayVideo dai envelope is not valid: " + path.string());
    return header;
#endif
}

void setPackedLayout(ImgFrame& frame, ImgFrame::Type type, unsigned width, unsigned height) {
    frame.setType(type);
    frame.setSize(width, height);
    const unsigned ySize = width * height;
    frame.fb.p1Offset = 0;
    if(type == ImgFrame::Type::GRAY8 || type == ImgFrame::Type::RAW8) {
        frame.fb.stride = width;
        frame.fb.p2Offset = 0;
        frame.fb.p3Offset = 0;
    } else if(type == ImgFrame::Type::RGB888p || type == ImgFrame::Type::BGR888p) {
        frame.fb.stride = width;
        frame.fb.p2Offset = ySize;
        frame.fb.p3Offset = ySize * 2;
    } else if(type == ImgFrame::Type::YUV420p) {
        frame.fb.stride = width;
        frame.fb.p2Offset = ySize;
        frame.fb.p3Offset = ySize + ySize / 4;
    } else if(type == ImgFrame::Type::NV12) {
        frame.fb.stride = width;
        frame.fb.p2Offset = ySize;
        frame.fb.p3Offset = ySize;
    } else {
        frame.fb.stride = width * 3;
        frame.fb.p2Offset = 0;
        frame.fb.p3Offset = 0;
    }
}

std::shared_ptr<ImgFrame> frameFromPacked(ImgFrame::Type type, int width, int height, std::vector<std::uint8_t> data) {
    auto frame = std::make_shared<ImgFrame>();
    setPackedLayout(*frame, type, static_cast<unsigned>(width), static_cast<unsigned>(height));
    frame->setData(std::move(data));
    return frame;
}

std::shared_ptr<ImgFrame> frameFromDecoded(const cv::Mat& image, bool grayToBgr) {
    const int channels = image.channels();
    if(channels != 1 && channels != 3 && channels != 4) fail("ReplayVideo image has " + std::to_string(channels) + " channels");
    const bool gray = channels == 1 && !grayToBgr;
    auto frame = std::make_shared<ImgFrame>();
    imgproc::prepareOutput(*frame, gray ? ImgFrame::Type::GRAY8 : ImgFrame::Type::BGR888i, image.cols, image.rows);
    const auto dst = imgproc::planeView(*frame, 0);
    auto src = utility::constView(image);
    imgproc::Image converted;
    if(src.elem() != imgproc::Elem::U8) {
        converted = imgproc::Image(image.cols, image.rows, imgproc::Elem::U8, channels);
        imgproc::convertScale(src, converted.view());
        src = converted.view();
    }
    if(channels == 4) {
        imgproc::dropAlpha(src, dst);
    } else if(channels == 1 && !gray) {
        imgproc::grayToBgr(src, dst);
    } else {
        imgproc::copy(src, dst);
    }
    return frame;
}

void copyPlaybackInfo(ImgFrame& dst, const ImgFrame& src) {
    dst.sourceFb = src.sourceFb;
    dst.cam = src.cam;
    dst.instanceNum = src.instanceNum;
    dst.category = src.category;
    dst.transformation = src.transformation;
    dst.setSequenceNum(src.getSequenceNum());
    dst.setTimestamp(src.getTimestamp());
    dst.setTimestampDevice(src.getTimestampDevice());
    dst.setTimestampSystem(src.getTimestampSystem());
}

}  // namespace

std::shared_ptr<ImgFrame> readDai(const std::filesystem::path& path) {
#ifndef DEPTHAI_ENABLE_PROTOBUF
    (void)path;
    fail("ReplayVideo of .dai frames requires protobuf support");
#else
    std::ifstream file(path, std::ios::binary);
    if(!file) fail("ReplayVideo source cannot be read: " + path.string());
    proto::common::ProtoSerializableMessage envelope;
    if(!envelope.ParseFromIstream(&file)) fail("ReplayVideo dai envelope is not valid: " + path.string());
    ImgFrame imgProbe;
    EncodedFrame encProbe;
    if(envelope.schema_name() == imgProbe.serializeSchema().schemaName) {
        auto frame = std::make_shared<ImgFrame>();
        frame->load(path);
        if(frame->getType() == ImgFrame::Type::BITSTREAM) fail("ReplayVideo BITSTREAM is not supported: " + path.string());
        return frame;
    }
    if(envelope.schema_name() == encProbe.serializeSchema().schemaName) {
        EncodedFrame encoded;
        encoded.load(path);
        if(encoded.profile == EncodedFrame::Profile::AVC || encoded.profile == EncodedFrame::Profile::HEVC) {
            fail("ReplayVideo H264 or H265 EncodedFrame is not supported in .dai: " + path.string());
        }
        const auto span = encoded.getData();
        std::vector<std::uint8_t> bytes(span.begin(), span.end());
        cv::Mat buffer(1, static_cast<int>(bytes.size()), CV_8UC1, bytes.data());
        cv::Mat image = cv::imdecode(buffer, cv::IMREAD_UNCHANGED | cv::IMREAD_IGNORE_ORIENTATION);
        if(image.empty()) fail("ReplayVideo jpeg data is not valid: " + path.string());
        auto frame = frameFromDecoded(image, false);
        frame->setSequenceNum(encoded.getSequenceNum());
        frame->setTimestamp(encoded.getTimestamp());
        frame->setTimestampDevice(encoded.getTimestampDevice());
        frame->setTimestampSystem(encoded.getTimestampSystem());
        return frame;
    }
    fail("ReplayVideo dai message type is not supported: " + path.string());
#endif
}

ListedSource listFrameDirectory(const std::filesystem::path& directory) {
    struct Item {
        std::filesystem::path path;
        std::int64_t sequence = 0;
        std::string prefix;
        std::string ext;
    };
    std::vector<Item> frames;
    std::uint64_t directoryBytes = 0;
    for(const auto& entry : std::filesystem::directory_iterator(directory)) {
        if(!entry.is_regular_file()) continue;
        const auto filename = entry.path().filename().string();
        if(filename.empty() || filename.front() == '.') continue;
        directoryBytes += fileSizeOf(entry.path());
        const auto parsed = classifyFrameFileName(filename);
        if(!parsed) continue;
        Item item;
        item.path = entry.path();
        item.sequence = parsed->sequence;
        item.prefix = parsed->prefix;
        item.ext = parsed->extension;
        frames.push_back(std::move(item));
    }
    if(frames.empty()) fail("ReplayVideo source is empty: " + directory.string());
    std::set<std::string> prefixes;
    std::set<std::string> extensions;
    for(const auto& frame : frames) {
        prefixes.insert(frame.prefix);
        extensions.insert(frame.ext);
    }
    if(prefixes.size() != 1) {
        std::string listed;
        for(const auto& prefix : prefixes) {
            if(!listed.empty()) listed += ", ";
            listed += prefix;
        }
        fail("ReplayVideo directory has more than one stream: " + listed);
    }
    if(extensions.size() != 1) fail("ReplayVideo directory has more than one extension: " + directory.string());
    std::map<std::int64_t, std::string> seen;
    for(const auto& frame : frames) {
        if(!seen.emplace(frame.sequence, frame.path.filename().string()).second) {
            fail("ReplayVideo duplicate frame number " + std::to_string(frame.sequence) + " in " + frame.path.filename().string());
        }
    }
    std::sort(frames.begin(), frames.end(), [](const auto& a, const auto& b) { return a.sequence < b.sequence; });
    ListedSource source;
    source.kind = ListedSource::Kind::FRAMES;
    source.path = directory;
    source.stream = *prefixes.begin();
    source.dai = *extensions.begin() == ".dai";
    source.jpegOrPng = !source.dai;
    const auto metadata = directory / (source.stream + ".mcap");
    if(std::filesystem::exists(metadata)) source.autoMetadata = metadata;
    if(source.dai) {
        const auto first = readDaiHeader(frames.front().path);
        source.width = first.width;
        source.height = first.height;
        source.sourceType = first.type;
        source.passthrough = first.passthrough && !first.mjpeg;
        source.mjpegDai = first.mjpeg;
        if(first.mjpeg) {
            source.sourceType = ImgFrame::Type::NV12;
            source.passthrough = false;
        }
        for(std::size_t i = 1; i < frames.size(); i++) {
            const auto other = readDaiHeader(frames[i].path);
            if(other.width != source.width || other.height != source.height) {
                fail("ReplayVideo frame size does not match: " + frames[i].path.string() + " is " + std::to_string(other.width) + "x"
                     + std::to_string(other.height));
            }
            if(other.type != source.sourceType && !first.mjpeg) {
                fail("ReplayVideo frame type does not match: " + frames[i].path.string());
            }
        }
    } else {
        const bool png = *extensions.begin() == ".png";
        const auto size = png ? pngSize(frames.front().path) : jpegSize(frames.front().path);
        source.width = size.first;
        source.height = size.second;
        source.sourceType = ImgFrame::Type::NV12;
        for(std::size_t i = 1; i < frames.size(); i++) {
            const auto other = png ? pngSize(frames[i].path) : jpegSize(frames[i].path);
            if(other.first != source.width || other.second != source.height) {
                fail("ReplayVideo frame size does not match: " + frames[i].path.string() + " is " + std::to_string(other.first) + "x"
                     + std::to_string(other.second));
            }
        }
    }
    source.frameCount = static_cast<int>(frames.size());
    source.bytes = directoryBytes;
    for(const auto& frame : frames) source.frames.push_back(ListedFrame{frame.path, frame.sequence});
    return source;
}

namespace {

std::string lowerCodecTag(const std::string& tag) {
    std::string codec = tag;
    for(char& character : codec) {
        const auto value = static_cast<unsigned char>(character);
        if(value < 32 || value > 126)
            character = ' ';
        else
            character = static_cast<char>(std::tolower(value));
    }
    return codec;
}

bool bytesAt(const std::vector<char>& data, std::size_t index, const char* key, std::size_t length) {
    if(index + length > data.size()) return false;
    return std::memcmp(data.data() + index, key, length) == 0;
}

int openCvBitDepthMinus8(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if(!in) return 0;
    std::vector<char> data(4 << 20);
    in.read(data.data(), static_cast<std::streamsize>(data.size()));
    data.resize(static_cast<std::size_t>(std::max<std::streamsize>(0, in.gcount())));
    for(std::size_t index = 0; index + 22 < data.size(); index++) {
        if(!bytesAt(data, index, "hvcC", 4)) continue;
        if(static_cast<unsigned char>(data[index + 4]) != 1) continue;
        const int luma = static_cast<unsigned char>(data[index + 21]) & 0x7;
        if(luma != 0) return luma;
    }
    for(std::size_t index = 0; index + 6 < data.size(); index++) {
        if(!bytesAt(data, index, "avcC", 4)) continue;
        if(static_cast<unsigned char>(data[index + 4]) != 1) continue;
        const auto profile = static_cast<unsigned char>(data[index + 5]);
        if(profile == 110 || profile == 122) return 2;
    }
    return 0;
}

void rejectOpenCvCodec(const std::filesystem::path& path, const std::string& codec) {
    const bool vp9 = codec.find("vp9") != std::string::npos || codec.find("vp09") != std::string::npos || codec.find("vp90") != std::string::npos;
    const bool vp8 = codec.find("vp8") != std::string::npos || codec.find("vp08") != std::string::npos || codec.find("vp80") != std::string::npos;
    if(vp9) fail("ReplayVideo codec vp9 is not supported");
    if(vp8) fail("ReplayVideo codec vp8 is not supported");
    const int minus8 = openCvBitDepthMinus8(path);
    if(minus8 > 0) {
        const auto name = codec.find_first_not_of(' ') == std::string::npos ? std::string("hevc") : codec;
        fail("ReplayVideo bit depth " + std::to_string(8 + minus8) + " is not supported: " + name);
    }
}

ListedSource probeOpenCv(const std::filesystem::path& path) {
    cv::VideoCapture capture(path.string(), cv::CAP_FFMPEG);
    if(!capture.isOpened()) fail("ReplayVideo missing decoder support for " + path.string());
    ListedSource source;
    source.kind = ListedSource::Kind::VIDEO;
    source.path = path;
    source.stream = path.stem().string();
    source.width = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_WIDTH));
    source.height = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_HEIGHT));
    source.fps = capture.get(cv::CAP_PROP_FPS);
    source.frameCount = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_COUNT));
    const int fourcc = static_cast<int>(capture.get(cv::CAP_PROP_FOURCC));
    char tag[5] = {static_cast<char>(fourcc & 0xff),
                   static_cast<char>((fourcc >> 8) & 0xff),
                   static_cast<char>((fourcc >> 16) & 0xff),
                   static_cast<char>((fourcc >> 24) & 0xff),
                   0};
    source.codec = tag;
    rejectOpenCvCodec(path, lowerCodecTag(tag));
    if(source.frameCount <= 0 || source.width <= 0 || source.height <= 0) fail("ReplayVideo source is empty: " + path.string());
    source.sourceType = ImgFrame::Type::YUV420p;
    source.bytes = fileSizeOf(path);
    const auto metadata = path.parent_path() / (source.stream + ".mcap");
    if(std::filesystem::exists(metadata)) source.autoMetadata = metadata;
    return source;
}

int rowBytesOf(ImgFrame::Type type, int width) {
    if(type == ImgFrame::Type::RGB888i || type == ImgFrame::Type::BGR888i) return width * 3;
    return width;
}

std::size_t packedBytes(ImgFrame::Type type, int width, int height) {
    const auto area = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    if(type == ImgFrame::Type::GRAY8 || type == ImgFrame::Type::RAW8) return area;
    if(type == ImgFrame::Type::YUV420p || type == ImgFrame::Type::NV12) return area + area / 2;
    if(type == ImgFrame::Type::RGB888i || type == ImgFrame::Type::BGR888i || type == ImgFrame::Type::RGB888p || type == ImgFrame::Type::BGR888p)
        return area * 3;
    return 0;
}

bool canonicalLayout(const ImgFrame& frame) {
    const auto type = frame.getType();
    const int width = static_cast<int>(frame.getWidth());
    const int height = static_cast<int>(frame.getHeight());
    const auto need = packedBytes(type, width, height);
    if(width <= 0 || height <= 0 || need == 0 || frame.getData().size() < need) return false;
    const int rowBytes = rowBytesOf(type, width);
    if(frame.fb.stride != 0 && static_cast<int>(frame.fb.stride) != rowBytes) return false;
    if(frame.fb.p1Offset != 0) return false;
    const auto area = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    if(type == ImgFrame::Type::YUV420p) {
        if(frame.fb.p2Offset != 0 && frame.fb.p2Offset != area) return false;
        if(frame.fb.p3Offset != 0 && frame.fb.p3Offset != area + area / 4) return false;
    } else if(type == ImgFrame::Type::NV12) {
        if(frame.fb.p2Offset != 0 && frame.fb.p2Offset != area) return false;
        if(frame.fb.p3Offset != 0 && frame.fb.p3Offset != area) return false;
    } else if(type == ImgFrame::Type::RGB888p || type == ImgFrame::Type::BGR888p) {
        if(frame.fb.p2Offset != 0 && frame.fb.p2Offset != area) return false;
        if(frame.fb.p3Offset != 0 && frame.fb.p3Offset != area * 2) return false;
    } else if(frame.fb.p2Offset != 0 || frame.fb.p3Offset != 0) {
        return false;
    }
    return true;
}

struct PlaneRows {
    std::size_t offset = 0;
    std::size_t stride = 0;
    int rows = 0;
    int rowBytes = 0;
};

std::vector<PlaneRows> planeRowsOf(const ImgFrame& frame) {
    const auto type = frame.getType();
    const int width = static_cast<int>(frame.getWidth());
    const int height = static_cast<int>(frame.getHeight());
    const bool explicitOffsets = frame.fb.p1Offset != 0 || frame.fb.p2Offset != 0 || frame.fb.p3Offset != 0;
    const auto rowStride = frame.fb.stride != 0 ? static_cast<std::size_t>(frame.fb.stride) : static_cast<std::size_t>(rowBytesOf(type, width));
    const auto first = static_cast<std::size_t>(frame.fb.p1Offset);
    if(type == ImgFrame::Type::GRAY8 || type == ImgFrame::Type::RAW8) return {{first, rowStride, height, width}};
    if(type == ImgFrame::Type::BGR888i || type == ImgFrame::Type::RGB888i) return {{first, rowStride, height, width * 3}};
    if(type == ImgFrame::Type::BGR888p || type == ImgFrame::Type::RGB888p) {
        const auto area = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
        const auto stride = frame.fb.stride != 0 ? static_cast<std::size_t>(frame.fb.stride) : static_cast<std::size_t>(width);
        const auto plane0 = explicitOffsets ? static_cast<std::size_t>(frame.fb.p1Offset) : 0;
        const auto plane1 = explicitOffsets ? static_cast<std::size_t>(frame.fb.p2Offset) : area;
        const auto plane2 = explicitOffsets ? static_cast<std::size_t>(frame.fb.p3Offset) : area * 2;
        return {{plane0, stride, height, width}, {plane1, stride, height, width}, {plane2, stride, height, width}};
    }
    if(type == ImgFrame::Type::YUV420p) {
        const int chromaWidth = width / 2 + width % 2;
        const int chromaHeight = height / 2 + height % 2;
        const auto halfLumaStride = (rowStride + 1) / 2;
        const auto stackedSecond = first + rowStride * static_cast<std::size_t>(height);
        const auto stackedThird = stackedSecond + halfLumaStride * static_cast<std::size_t>(chromaHeight);
        const auto second = explicitOffsets ? static_cast<std::size_t>(frame.fb.p2Offset) : stackedSecond;
        const auto third = explicitOffsets ? static_cast<std::size_t>(frame.fb.p3Offset) : stackedThird;
        const auto deviceLumaStride = dai::impl::ALIGN_UP(static_cast<std::size_t>(width), static_cast<std::size_t>(DEPTHAI_STRIDE_ALIGNMENT));
        const auto deviceChromaStride = dai::impl::ALIGN_UP(static_cast<std::size_t>(width) / 2, static_cast<std::size_t>(DEPTHAI_STRIDE_ALIGNMENT));
        const auto alignedLumaHeight = dai::impl::ALIGN_UP(static_cast<std::size_t>(height), static_cast<std::size_t>(DEPTHAI_HEIGHT_ALIGNMENT));
        const auto alignedChromaHeight = dai::impl::ALIGN_UP(static_cast<std::size_t>(height) / 2, static_cast<std::size_t>(DEPTHAI_HEIGHT_ALIGNMENT) / 2);
        const auto deviceSecond = first + dai::impl::ALIGN_UP(deviceLumaStride * alignedLumaHeight, static_cast<std::size_t>(DEPTHAI_PLANE_ALIGNMENT));
        const auto thirdWith = [&](std::size_t chromaStride) {
            return deviceSecond + dai::impl::ALIGN_UP(chromaStride * alignedChromaHeight, static_cast<std::size_t>(DEPTHAI_PLANE_ALIGNMENT));
        };
        const bool deviceLayout =
            rowStride == deviceLumaStride && second == deviceSecond && third == thirdWith(deviceChromaStride) && third != thirdWith(halfLumaStride);
        const auto chromaStride = deviceLayout ? deviceChromaStride : halfLumaStride;
        return {{first, rowStride, height, width}, {second, chromaStride, chromaHeight, chromaWidth}, {third, chromaStride, chromaHeight, chromaWidth}};
    }
    if(type == ImgFrame::Type::NV12) {
        const int chromaHeight = height / 2 + height % 2;
        const int chromaWidth = width / 2 + width % 2;
        const auto second = explicitOffsets ? static_cast<std::size_t>(frame.fb.p2Offset) : rowStride * static_cast<std::size_t>(height);
        return {{first, rowStride, height, width}, {second, rowStride, chromaHeight, chromaWidth * 2}};
    }
    return {};
}

bool planeFits(const PlaneRows& plane, std::size_t size) {
    const auto rowBytes = static_cast<std::size_t>(plane.rowBytes);
    return plane.rows > 0 && plane.rowBytes > 0 && plane.stride >= rowBytes && plane.offset <= size && size - plane.offset >= rowBytes
           && static_cast<std::size_t>(plane.rows - 1) <= (size - plane.offset - rowBytes) / plane.stride;
}

constexpr const char* kBadPlaneLayout = "ReplayVideo frame payload is too small or has an invalid plane layout";

std::shared_ptr<ImgFrame> repack(const ImgFrame& frame) {
    const auto type = frame.getType();
    const int width = static_cast<int>(frame.getWidth());
    const int height = static_cast<int>(frame.getHeight());
    const auto planes = planeRowsOf(frame);
    if(planes.empty()) fail(std::string("ReplayVideo output type is not supported: ") + frameTypeName(type));
    const auto bytes = frame.getData();
    std::vector<std::uint8_t> packed;
    packed.reserve(packedBytes(type, width, height));
    for(const auto& plane : planes) {
        if(!planeFits(plane, bytes.size())) fail(kBadPlaneLayout);
        for(int row = 0; row < plane.rows; row++) {
            const auto* begin = bytes.data() + plane.offset + static_cast<std::size_t>(row) * plane.stride;
            packed.insert(packed.end(), begin, begin + plane.rowBytes);
        }
    }
    auto out = frameFromPacked(type, width, height, std::move(packed));
    copyPlaybackInfo(*out, frame);
    return out;
}

bool isLuma(ImgFrame::Type type) {
    return type == ImgFrame::Type::GRAY8 || type == ImgFrame::Type::RAW8 || type == ImgFrame::Type::YUV420p || type == ImgFrame::Type::NV12;
}

std::shared_ptr<ImgFrame> finishPacked(ImgFrame::Type type, int width, int height, std::vector<std::uint8_t> data, const ImgFrame& source) {
    auto out = frameFromPacked(type, width, height, std::move(data));
    copyPlaybackInfo(*out, source);
    return out;
}

void interleaveChroma(std::uint8_t* dst, const std::uint8_t* u, const std::uint8_t* v, int count) {
    for(int index = 0; index < count; ++index) {
        dst[static_cast<std::size_t>(index) * 2] = u[index];
        dst[static_cast<std::size_t>(index) * 2 + 1] = v[index];
    }
}

void splitChroma(std::uint8_t* u, std::uint8_t* v, const std::uint8_t* src, int count) {
    for(int index = 0; index < count; ++index) {
        u[index] = src[static_cast<std::size_t>(index) * 2];
        v[index] = src[static_cast<std::size_t>(index) * 2 + 1];
    }
}

void placePlane(const imgproc::ConstImageView& src, const imgproc::ImageView& dst) {
    if(src.width() == dst.width() && src.height() == dst.height()) {
        if(src.data() == dst.data()) return;
        imgproc::copy(src, dst);
        return;
    }
    const bool down = static_cast<std::int64_t>(dst.width()) * dst.height() < static_cast<std::int64_t>(src.width()) * src.height();
    imgproc::resize(src, dst, down ? imgproc::Interp::Area : imgproc::Interp::Linear);
}

std::shared_ptr<ImgFrame> convertLuma(const ImgFrame& frame, ImgFrame::Type outType, int outW, int outH) {
    const int width = static_cast<int>(frame.getWidth());
    const int height = static_cast<int>(frame.getHeight());
    const auto bytes = frame.getData();
    const auto* src = bytes.data();
    const int ySize = width * height;
    const int outY = outW * outH;
    const auto srcType = frame.getType();
    const bool srcChroma = srcType == ImgFrame::Type::YUV420p || srcType == ImgFrame::Type::NV12;
    const bool outChroma = outType == ImgFrame::Type::YUV420p || outType == ImgFrame::Type::NV12;
    std::vector<std::uint8_t> packed(packedBytes(outType, outW, outH));
    const auto source = [&](std::size_t offset, int w, int h, int channels) {
        return imgproc::ConstImageView::wrap(src + offset, bytes.size() - offset, w, h, static_cast<std::int64_t>(w) * channels, imgproc::Elem::U8, channels);
    };
    const auto target = [&](std::size_t offset, int w, int h, int channels) {
        return imgproc::ImageView::wrap(
            packed.data() + offset, packed.size() - offset, w, h, static_cast<std::int64_t>(w) * channels, imgproc::Elem::U8, channels);
    };

    if(srcChroma && srcType == ImgFrame::Type::YUV420p && outType == ImgFrame::Type::NV12 && width == outW && height == outH) {
        std::memcpy(packed.data(), src, static_cast<std::size_t>(ySize));
        const int chroma = ySize / 4;
        interleaveChroma(packed.data() + ySize, src + ySize, src + ySize + chroma, chroma);
        return finishPacked(outType, outW, outH, std::move(packed), frame);
    }
    if(srcChroma && srcType == ImgFrame::Type::NV12 && outType == ImgFrame::Type::YUV420p && width == outW && height == outH) {
        std::memcpy(packed.data(), src, static_cast<std::size_t>(ySize));
        const int chroma = ySize / 4;
        splitChroma(packed.data() + ySize, packed.data() + ySize + chroma, src + ySize, chroma);
        return finishPacked(outType, outW, outH, std::move(packed), frame);
    }

    placePlane(source(0, width, height, 1), target(0, outW, outH, 1));
    if(!outChroma) return finishPacked(outType, outW, outH, std::move(packed), frame);

    const int chromaRows = outH / 2;
    const int chromaCols = outW / 2;
    const int chroma = chromaRows * chromaCols;
    if(!srcChroma) {
        std::memset(packed.data() + outY, 128, packed.size() - static_cast<std::size_t>(outY));
        return finishPacked(outType, outW, outH, std::move(packed), frame);
    }
    if((width % 2) != 0 || (height % 2) != 0) fail("ReplayVideo frame dimensions are invalid");

    if(srcType == ImgFrame::Type::YUV420p && outType == ImgFrame::Type::YUV420p) {
        placePlane(source(ySize, width / 2, height / 2, 1), target(outY, chromaCols, chromaRows, 1));
        placePlane(source(ySize + ySize / 4, width / 2, height / 2, 1), target(outY + chroma, chromaCols, chromaRows, 1));
    } else if(srcType == ImgFrame::Type::NV12 && outType == ImgFrame::Type::NV12) {
        placePlane(source(ySize, width / 2, height / 2, 2), target(outY, chromaCols, chromaRows, 2));
    } else if(srcType == ImgFrame::Type::YUV420p) {
        imgproc::Image u(chromaCols, chromaRows, imgproc::Elem::U8, 1);
        imgproc::Image v(chromaCols, chromaRows, imgproc::Elem::U8, 1);
        placePlane(source(ySize, width / 2, height / 2, 1), u.view());
        placePlane(source(ySize + ySize / 4, width / 2, height / 2, 1), v.view());
        interleaveChroma(packed.data() + outY, u.view().data(), v.view().data(), chroma);
    } else {
        imgproc::Image uv(chromaCols, chromaRows, imgproc::Elem::U8, 2);
        placePlane(source(ySize, width / 2, height / 2, 2), uv.view());
        splitChroma(packed.data() + outY, packed.data() + outY + chroma, uv.view().data(), chroma);
    }
    return finishPacked(outType, outW, outH, std::move(packed), frame);
}

std::shared_ptr<ImgFrame> convertColor(const ImgFrame& frame, ImgFrame::Type outType, int outW, int outH) {
    using Type = ImgFrame::Type;
    ImgFrame packed = frame;  // Shares the payload; a packed frame may leave its plane offsets at 0
    setPackedLayout(packed, frame.getType(), frame.getWidth(), frame.getHeight());
    auto out = std::make_shared<ImgFrame>();
    imgproc::prepareOutput(*out, outType, outW, outH);
    copyPlaybackInfo(*out, frame);
    const auto p = imgproc::planes(*out);
    const bool sameSize = static_cast<int>(frame.getWidth()) == outW && static_cast<int>(frame.getHeight()) == outH;
    const auto interleaved = outType == Type::RGB888i ? utility::FramePixels::Rgb : utility::FramePixels::Bgr;
    if(sameSize && (outType == Type::BGR888i || outType == Type::RGB888i) && !utility::framePixelsIsView(packed.getType(), interleaved)) {
        utility::convertFramePixels(packed, interleaved, p.view[0]);
        return out;
    }
    imgproc::Image converted;
    auto bgr = utility::framePixels(packed, utility::FramePixels::Bgr, converted);
    imgproc::Image resized;
    if(!sameSize) {
        if(outType == Type::BGR888i) {
            imgproc::resize(bgr, p.view[0]);
            return out;
        }
        resized = imgproc::Image(outW, outH, imgproc::Elem::U8, 3);
        imgproc::resize(bgr, resized.view());
        bgr = resized.view();
    }
    if(outType == Type::BGR888i) {
        imgproc::copy(bgr, p.view[0]);
    } else if(outType == Type::RGB888i) {
        imgproc::swapRb(bgr, p.view[0]);
    } else if(outType == Type::GRAY8 || outType == Type::RAW8) {
        imgproc::bgrToGray(bgr, p.view[0]);
    } else if(outType == Type::NV12) {
        imgproc::bgrToYuv420sp({bgr}, p.view[0], p.view[1]);
    } else if(outType == Type::YUV420p) {
        imgproc::bgrToYuv420p({bgr}, p.view[0], p.view[1], p.view[2]);
    } else if(outType == Type::RGB888p) {
        imgproc::split(bgr, {p.view[2], p.view[1], p.view[0]});
    } else if(outType == Type::BGR888p) {
        imgproc::split(bgr, {p.view[0], p.view[1], p.view[2]});
    } else {
        fail(std::string("ReplayVideo output type is not supported: ") + frameTypeName(outType));
    }
    return out;
}

}  // namespace

std::pair<int, int> imageFileSize(const std::filesystem::path& path) {
    return lowerExtension(path) == ".png" ? pngSize(path) : jpegSize(path);
}

std::shared_ptr<ImgFrame> probeDaiHeader(const std::filesystem::path& path) {
    const DaiHeader header = readDaiHeader(path);
    auto frame = std::make_shared<ImgFrame>();
    frame->setType(header.type);
    frame->setSize(static_cast<unsigned>(header.width), static_cast<unsigned>(header.height));
    frame->setSequenceNum(header.sequenceNum);
    frame->setTimestamp(header.timestamp);
    frame->setTimestampDevice(header.timestampDevice);
    frame->setTimestampSystem(header.timestampSystem);
    return frame;
}

bool isReplayOutType(ImgFrame::Type type) {
    return type == ImgFrame::Type::NV12 || type == ImgFrame::Type::YUV420p || type == ImgFrame::Type::GRAY8 || type == ImgFrame::Type::RGB888i
           || type == ImgFrame::Type::BGR888i || type == ImgFrame::Type::RGB888p || type == ImgFrame::Type::BGR888p || type == ImgFrame::Type::RAW8;
}

std::string frameTypeName(ImgFrame::Type type) {
    const auto name = magic_enum::enum_name(type);
    return name.empty() ? std::string("unsupported") : std::string(name);
}

ListedSource inspectReplaySource(const std::filesystem::path& path) {
    if(!std::filesystem::exists(path)) fail("ReplayVideo source is missing: " + path.string());
    if(std::filesystem::is_directory(path)) return listFrameDirectory(path);
    if(isArchiveName(path)) fail("ReplayVideo archive must be extracted before inspection: " + path.string());
    if(lowerExtension(path) == ".mcap") {
        ListedSource source;
        source.kind = ListedSource::Kind::MCAP;
        source.path = path;
        source.stream = path.stem().string();
        source.bytes = fileSizeOf(path);
        if(source.bytes == 0) fail("ReplayVideo source is empty: " + path.string());
        return source;
    }
    if(!isVideoName(path)) fail("ReplayVideo unknown extension: " + path.extension().string());
    if(fileSizeOf(path) == 0) fail("ReplayVideo source is empty: " + path.string());
    return probeOpenCv(path);
}

std::filesystem::path resolveArchiveEntry(const std::filesystem::path& root, const std::string& entry, bool metadataOnly) {
    if(entry.empty()) return root;
    const auto direct = root / entry;
    if(!metadataOnly && std::filesystem::is_directory(direct)) return direct;
    if(metadataOnly) {
        const auto mcap = root / (entry + ".mcap");
        if(std::filesystem::exists(mcap)) return mcap;
    } else {
        for(const char* ext : {".mp4", ".avi"}) {
            const auto video = root / (entry + ext);
            if(std::filesystem::exists(video)) return video;
        }
        const auto mcap = root / (entry + ".mcap");
        if(std::filesystem::exists(mcap)) return mcap;
    }
    fail(std::string(metadataOnly ? "ReplayMetadataOnly" : "ReplayVideo") + " archive entry is missing: " + entry);
}

std::tuple<int, int, double> probeMediaSize(const std::filesystem::path& path) {
    if(std::filesystem::is_directory(path)) {
        const auto listed = listFrameDirectory(path);
        return {listed.width, listed.height, listed.fps};
    }
    const auto listed = inspectReplaySource(path);
    return {listed.width, listed.height, listed.fps};
}

struct FrameReader::State {
    ListedSource source;
    int next = 0;
    cv::VideoCapture capture;
    bool opencv = false;
};

FrameReader::FrameReader() = default;
FrameReader::~FrameReader() = default;
FrameReader::FrameReader(FrameReader&&) noexcept = default;
FrameReader& FrameReader::operator=(FrameReader&&) noexcept = default;

void FrameReader::open(const ListedSource& source) {
    ListedSource kept = source;  // Copy first. A loop reopens with state->source, and replacing state frees that object.
    state = std::make_unique<State>();
    state->source = std::move(kept);
    if(state->source.kind == ListedSource::Kind::VIDEO) {
        state->opencv = true;
        state->capture.open(state->source.path.string(), cv::CAP_FFMPEG);
        if(!state->capture.isOpened()) fail("ReplayVideo missing decoder support for " + state->source.path.string());
    }
}

int FrameReader::count() const {
    return state ? state->source.frameCount : 0;
}

std::shared_ptr<ImgFrame> FrameReader::read(int index) {
    if(!state) fail("ReplayVideo reader is not open");
    if(index < state->next) open(state->source);
    if(state->source.kind == ListedSource::Kind::FRAMES) {
        if(index < 0 || index >= static_cast<int>(state->source.frames.size())) fail("ReplayVideo frame is missing");
        const auto& path = state->source.frames[static_cast<std::size_t>(index)].path;
        const auto ext = lowerExtension(path);
        std::shared_ptr<ImgFrame> frame;
        if(ext == ".dai") {
            frame = readDai(path);
        } else {
            if(ext == ".png") pngSize(path);
            cv::Mat image = cv::imread(path.string(), cv::IMREAD_UNCHANGED | cv::IMREAD_IGNORE_ORIENTATION);
            if(image.empty()) fail("ReplayVideo image cannot be read: " + path.string());
            frame = frameFromDecoded(image, false);
        }
        state->next = index + 1;
        const auto expected = state->source.frames[static_cast<std::size_t>(index)].path;
        if(!std::filesystem::exists(expected)) fail("ReplayVideo frame changed during replay: " + expected.string());
        return frame;
    }
    if(state->opencv) {
        while(state->next <= index) {
            cv::Mat image;
            if(!state->capture.read(image) || image.empty()) fail("ReplayVideo frame decode failed");
            std::shared_ptr<ImgFrame> frame;
            frame = frameFromDecoded(image, true);
            state->next++;
            if(state->next - 1 == index) return frame;
        }
    }
    fail("ReplayVideo frame decode failed");
}

std::shared_ptr<ImgFrame> convertPixels(const std::shared_ptr<ImgFrame>& frame, ImgFrame::Type outType, int outW, int outH) {
    if(!frame) fail("ReplayVideo frame is missing");
    if(!isReplayOutType(frame->getType())) return frame;
    if((outW % 2) != 0 || (outH % 2) != 0) {
        fail("ReplayVideo size " + std::to_string(outW) + "x" + std::to_string(outH) + " is not supported");
    }
    const int width = static_cast<int>(frame->getWidth());
    const int height = static_cast<int>(frame->getHeight());
    if(width <= 0 || height <= 0 || outW <= 0 || outH <= 0) fail("ReplayVideo frame dimensions are invalid");
    if(!isReplayOutType(outType)) fail(std::string("ReplayVideo output type is not supported: ") + frameTypeName(outType));

    const bool same = frame->getType() == outType && width == outW && height == outH;
    if(same && canonicalLayout(*frame)) return frame;
    auto tight = canonicalLayout(*frame) ? frame : repack(*frame);
    if(same) return tight;

    if(isLuma(tight->getType()) && isLuma(outType)) return convertLuma(*tight, outType, outW, outH);
    return convertColor(*tight, outType, outW, outH);
}

void checkPlaneLayout(const ImgFrame& frame, const std::string& name) {
    const auto bytes = frame.getData();
    const int width = static_cast<int>(frame.getWidth());
    const int height = static_cast<int>(frame.getHeight());
    const auto planes = planeRowsOf(frame);
    const bool fits = std::all_of(planes.begin(), planes.end(), [&](const PlaneRows& plane) { return planeFits(plane, bytes.size()); });
    if(isReplayOutType(frame.getType()) && (bytes.data() == nullptr || width <= 0 || height <= 0 || !fits)) {
        fail(std::string(kBadPlaneLayout) + (name.empty() ? "" : ": " + name));
    }
}

}  // namespace replay
}  // namespace dai
