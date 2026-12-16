#include "EncodedVideoRecorder.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

#ifdef DEPTHAI_ENABLE_MP4V2
    #include <mp4v2.h>
#endif

namespace dai {
namespace utility {
namespace {
constexpr unsigned int MP4V2_TIMESCALE = 90000;
constexpr uint8_t kH264MainProfileIndication = 77;
constexpr uint8_t kH264ProfileCompatibilityNone = 0;
constexpr uint8_t kH264Level40Indication = 40;

enum class NALU { P = 1, Idr = 5, SPS = 7, PPS = 8, INVALID = 0x00 };

struct NaluView {
    dai::span<const uint8_t> data;
    NALU type = NALU::INVALID;
};

struct H26xNals {
    dai::span<const uint8_t> data;
    size_t index = 0;

    explicit H26xNals(dai::span<const uint8_t> data) : data(data) {}

    static bool findStartCode(dai::span<const uint8_t> data, size_t offset, size_t& start, size_t& startCodePos) {
        for(size_t i = offset; i + 3 < data.size(); ++i) {
            if(data[i] == 0 && data[i + 1] == 0) {
                if(data[i + 2] == 1) {
                    startCodePos = i;
                    start = i + 3;
                    return true;
                }
                if(data[i + 2] == 0 && data[i + 3] == 1) {
                    startCodePos = i;
                    start = i + 4;
                    return true;
                }
            }
        }
        return false;
    }

    std::optional<NaluView> next() {
        if(index >= data.size()) return std::nullopt;
        size_t start = 0;
        size_t startCodePos = 0;
        if(!findStartCode(data, index, start, startCodePos)) {
            if(index == 0 && !data.empty()) {
                index = data.size();
                return NaluView{data, static_cast<NALU>(data[0] & 0x1F)};
            }
            return std::nullopt;
        }
        size_t nextStart = 0;
        size_t nextStartCodePos = 0;
        size_t end = data.size();
        if(findStartCode(data, start, nextStart, nextStartCodePos)) {
            end = nextStartCodePos;
        }
        if(end <= start) {
            index = end;
            return std::nullopt;
        }
        index = end;
        auto nal = data.subspan(start, end - start);
        return NaluView{nal, static_cast<NALU>(nal[0] & 0x1F)};
    }
};

#ifdef DEPTHAI_ENABLE_MP4V2
// Each box in [start, end) has a size that fits, and the boxes of a container fill it exactly. mp4v2 writes a size
// after the box content: a close that failed leaves 0 or a size past the end of the file.
bool boxesFit(std::ifstream& file, std::uint64_t start, std::uint64_t end, bool topLevel, bool& moov) {
    static constexpr const char* containers[] = {"moov", "trak", "mdia", "minf", "stbl", "dinf", "edts", "udta"};
    std::uint64_t offset = start;
    while(offset < end) {
        if(end - offset < 8) return false;
        unsigned char header[16];
        file.seekg(static_cast<std::streamoff>(offset));
        if(!file.read(reinterpret_cast<char*>(header), 8)) return false;
        std::uint64_t box = (std::uint64_t{header[0]} << 24) | (std::uint64_t{header[1]} << 16) | (std::uint64_t{header[2]} << 8) | header[3];
        std::uint64_t headerSize = 8;
        if(box == 1) {
            if(end - offset < 16 || !file.read(reinterpret_cast<char*>(header + 8), 8)) return false;
            box = 0;
            for(int index = 8; index < 16; ++index) box = (box << 8) | header[index];
            headerSize = 16;
        }
        if(box < headerSize || box > end - offset) return false;
        if(topLevel && std::memcmp(header + 4, "moov", 4) == 0) moov = true;
        for(const char* container : containers) {
            if(std::memcmp(header + 4, container, 4) == 0 && !boxesFit(file, offset + headerSize, offset + box, false, moov)) return false;
        }
        offset += box;
    }
    return true;
}

// True when the file has a moov box and every box size is consistent. A close that could not write the index fails this.
bool completeMp4(const std::string& path) {
    std::error_code error;
    const auto size = std::filesystem::file_size(path, error);
    if(error) return false;
    std::ifstream file(path, std::ios::binary);
    if(!file) return false;
    bool moov = false;
    return boxesFit(file, 0, size, true, moov) && moov;
}
#endif

}  // namespace

struct EncodedVideoRecorder::State {
#ifdef DEPTHAI_ENABLE_MP4V2
    MP4FileHandle mp4Writer = MP4_INVALID_FILE_HANDLE;
    std::string path;
    MP4TrackId mp4Track = MP4_INVALID_TRACK_ID;
    unsigned int width = 0;
    unsigned int height = 0;
    MP4Duration duration = 0;
    bool mjpeg = false;
    bool spsInstalled = false;
    bool ppsInstalled = false;
    std::vector<uint8_t> cachedSps;
    std::vector<uint8_t> cachedPps;

    static bool sameBytes(span<const uint8_t> left, const std::vector<uint8_t>& right) {
        return left.size() == right.size() && std::equal(left.begin(), left.end(), right.begin());
    }

    void remember(NALU type, span<const uint8_t> data) {
        if(type == NALU::SPS)
            cachedSps.assign(data.begin(), data.end());
        else if(type == NALU::PPS)
            cachedPps.assign(data.begin(), data.end());
    }

    void addParameterSet(NALU type, span<const uint8_t> data) {
        if(data.size() > std::numeric_limits<uint16_t>::max()) throw std::runtime_error("Record H264 parameter set is too large");
        const auto size = static_cast<uint16_t>(data.size());
        if(type == NALU::SPS) {
            if(data.size() < 4) throw std::runtime_error("Record invalid H264 SPS");
            MP4SetTrackIntegerProperty(mp4Writer, mp4Track, "mdia.minf.stbl.stsd.avc1.avcC.AVCProfileIndication", data[1]);
            MP4SetTrackIntegerProperty(mp4Writer, mp4Track, "mdia.minf.stbl.stsd.avc1.avcC.profile_compatibility", data[2]);
            MP4SetTrackIntegerProperty(mp4Writer, mp4Track, "mdia.minf.stbl.stsd.avc1.avcC.AVCLevelIndication", data[3]);
            MP4AddH264SequenceParameterSet(mp4Writer, mp4Track, data.data(), size);
            spsInstalled = true;
        } else {
            MP4AddH264PictureParameterSet(mp4Writer, mp4Track, data.data(), size);
            ppsInstalled = true;
        }
    }

    void requireTrack(span<const uint8_t> sps = {}) {
        if(mp4Track != MP4_INVALID_TRACK_ID) return;
        if(mjpeg) {
            mp4Track = MP4AddVideoTrack(mp4Writer, MP4V2_TIMESCALE, duration, width, height, MP4_JPEG_VIDEO_TYPE);
        } else {
            const auto profileSource = sps.size() >= 4 ? sps : span<const uint8_t>(cachedSps);
            const bool haveProfile = profileSource.size() >= 4;
            const uint8_t avcProfile = haveProfile ? profileSource[1] : kH264MainProfileIndication;
            const uint8_t compatibility = haveProfile ? profileSource[2] : kH264ProfileCompatibilityNone;
            const uint8_t level = haveProfile ? profileSource[3] : kH264Level40Indication;
            mp4Track = MP4AddH264VideoTrack(mp4Writer, MP4V2_TIMESCALE, duration, width, height, avcProfile, compatibility, level, 3);
        }
        if(mp4Track == MP4_INVALID_TRACK_ID) throw std::runtime_error("Failed to create MP4 video track");
        MP4SetVideoProfileLevel(mp4Writer, 0x7F);
        if(mjpeg) return;
        if(!cachedSps.empty() && !spsInstalled) addParameterSet(NALU::SPS, cachedSps);
        if(!cachedPps.empty() && !ppsInstalled) addParameterSet(NALU::PPS, cachedPps);
    }

    void parameterSet(const NaluView& nal) {
        const bool already = (nal.type == NALU::SPS && spsInstalled && sameBytes(nal.data, cachedSps))
                             || (nal.type == NALU::PPS && ppsInstalled && sameBytes(nal.data, cachedPps));
        if(already) return;
        remember(nal.type, nal.data);
        if(mp4Track == MP4_INVALID_TRACK_ID) {
            requireTrack(nal.type == NALU::SPS ? nal.data : span<const uint8_t>{});
            return;
        }
        addParameterSet(nal.type, nal.data);
    }

    void writeSample(span<const uint8_t> data, bool sync) {
        requireTrack();
        errno = 0;
        if(!MP4WriteSample(mp4Writer, mp4Track, data.data(), static_cast<uint32_t>(data.size()), duration, 0, sync)) {
            throw std::runtime_error(errno == ENOSPC ? "ENOSPC writing MP4 file" : "Failed to write sample to MP4 file");
        }
    }

    bool writeH264(span<const uint8_t> data) {
        H26xNals nals(data);
        std::vector<uint8_t> sample;
        sample.reserve(data.size());
        bool sync = false;
        while(auto nal = nals.next()) {
            if(nal->type == NALU::SPS || nal->type == NALU::PPS) {
                parameterSet(*nal);
                continue;
            }
            if(nal->type == NALU::Idr) sync = true;
            const auto size = static_cast<uint32_t>(nal->data.size());
            constexpr auto MAX_SAMPLE = std::numeric_limits<uint32_t>::max();
            if(sample.size() > MAX_SAMPLE - 4 || nal->data.size() > MAX_SAMPLE - 4 - sample.size()) throw std::runtime_error("Record H264 sample is too large");
            sample.push_back(static_cast<uint8_t>(size >> 24));
            sample.push_back(static_cast<uint8_t>(size >> 16));
            sample.push_back(static_cast<uint8_t>(size >> 8));
            sample.push_back(static_cast<uint8_t>(size));
            sample.insert(sample.end(), nal->data.begin(), nal->data.end());
        }
        if(sample.empty()) throw std::runtime_error("Record H264 frame contains no sample");
        writeSample(sample, sync);
        return true;
    }

    bool write(span<const uint8_t> data) {
        if(mjpeg) {
            writeSample(data, true);
            return true;
        }
        return writeH264(data);
    }

#endif
};

EncodedVideoRecorder::EncodedVideoRecorder() = default;
EncodedVideoRecorder::~EncodedVideoRecorder() {
    try {
        close();
    } catch(const std::exception&) {
    }
}

void EncodedVideoRecorder::init(const std::string& filePath, unsigned int width, unsigned int height, double fps, bool mjpeg) {
#ifdef DEPTHAI_ENABLE_MP4V2
    if(state) throw std::runtime_error("EncodedVideoRecorder already initialized");
    if(std::filesystem::path(filePath).extension() != ".mp4") throw std::runtime_error("Encoded video can only be recorded in .mp4 format");
    if(width == 0 || height == 0 || width > 65535 || height > 65535) throw std::runtime_error("Record invalid video size");
    if(!std::isfinite(fps) || fps <= 0 || fps > MP4V2_TIMESCALE) throw std::runtime_error("Record invalid video fps");
    const double ticks = MP4V2_TIMESCALE / fps;
    if(!std::isfinite(ticks) || ticks >= static_cast<double>(std::numeric_limits<long long>::max())) throw std::runtime_error("Record video fps is too small");
    auto opened = std::make_unique<State>();
    opened->width = width;
    opened->height = height;
    opened->duration = static_cast<MP4Duration>(std::llround(ticks));
    opened->mjpeg = mjpeg;
    opened->path = filePath;
    opened->mp4Writer = MP4Create(filePath.c_str());
    if(opened->mp4Writer == MP4_INVALID_FILE_HANDLE) throw std::runtime_error("Failed to create MP4 file");
    state = std::move(opened);
    MP4SetTimeScale(state->mp4Writer, MP4V2_TIMESCALE);
#else
    (void)filePath;
    (void)width;
    (void)height;
    (void)fps;
    (void)mjpeg;
    throw std::runtime_error("Encoded video requires DEPTHAI_ENABLE_MP4V2=ON");
#endif
}

void EncodedVideoRecorder::setH264ParameterSets(span<const uint8_t> sps, span<const uint8_t> pps) {
#ifdef DEPTHAI_ENABLE_MP4V2
    if(!state) throw std::runtime_error("EncodedVideoRecorder not initialized");
    if(state->mjpeg) throw std::runtime_error("H264 parameter sets do not apply to MJPEG");
    if(sps.size() < 4) throw std::runtime_error("Record invalid H264 SPS");
    if(pps.empty()) throw std::runtime_error("Record invalid H264 PPS");
    if(state->mp4Track != MP4_INVALID_TRACK_ID) throw std::runtime_error("H264 parameter sets must be set before the first sample");
    state->cachedSps.assign(sps.begin(), sps.end());
    state->cachedPps.assign(pps.begin(), pps.end());
    state->spsInstalled = false;
    state->ppsInstalled = false;
#else
    (void)sps;
    (void)pps;
    throw std::runtime_error("Encoded video requires DEPTHAI_ENABLE_MP4V2=ON");
#endif
}

H264ParameterSets EncodedVideoRecorder::copyH264ParameterSets() const {
#ifdef DEPTHAI_ENABLE_MP4V2
    if(!state) return {};
    return {state->cachedSps, state->cachedPps};
#else
    return {};
#endif
}

H264ParameterSets EncodedVideoRecorder::peekH264ParameterSets(span<const uint8_t> data) {
    H264ParameterSets sets;
    H26xNals nals(data);
    while(auto nal = nals.next()) {
        if(nal->type == NALU::SPS && nal->data.size() >= 4)
            sets.sps.assign(nal->data.begin(), nal->data.end());
        else if(nal->type == NALU::PPS && !nal->data.empty())
            sets.pps.assign(nal->data.begin(), nal->data.end());
    }
    return sets;
}

bool EncodedVideoRecorder::containsIdr(span<const uint8_t> data) {
    H26xNals nals(data);
    while(auto nal = nals.next()) {
        if(nal->type == NALU::Idr) return true;
    }
    return false;
}

bool EncodedVideoRecorder::write(span<const uint8_t> data) {
#ifdef DEPTHAI_ENABLE_MP4V2
    if(!state) throw std::runtime_error("EncodedVideoRecorder not initialized");
    if(data.size() > std::numeric_limits<uint32_t>::max()) throw std::runtime_error("Record encoded frame is too large");
    return state->write(data);
#else
    (void)data;
    throw std::runtime_error("Encoded video requires DEPTHAI_ENABLE_MP4V2=ON");
#endif
}

void EncodedVideoRecorder::close() {
#ifdef DEPTHAI_ENABLE_MP4V2
    if(!state) return;
    const auto handle = state->mp4Writer;
    const auto path = state->path;
    state.reset();
    errno = 0;
    MP4Close(handle);
    const int closeError = errno;
    if(closeError == ENOSPC) throw std::runtime_error("ENOSPC closing MP4 file");
    // MP4Close returns no result, and errno alone is not reliable: check the file it left
    if(!completeMp4(path)) {
        throw std::runtime_error("Failed to close MP4 file " + path + (closeError != 0 ? std::string(": ") + std::strerror(closeError) : std::string()));
    }
#endif
}

}  // namespace utility
}  // namespace dai
