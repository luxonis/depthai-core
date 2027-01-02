#pragma once

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>

#include "depthai/config/config.hpp"
#include "depthai/properties/VideoEncoderProperties.hpp"
#include "nlohmann/json.hpp"

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include <opencv2/opencv.hpp>
#endif

namespace dai {

/**
 * RecordVideo container. VIDEO writes a video file and metadata. RAW_FRAMES writes one .dai file per frame.
 */
enum class RecordFormat : std::int32_t {
    /// Video file plus .mcap metadata.
    VIDEO = 0,
    /// One .dai file per frame.
    RAW_FRAMES = 1
};

/**
 * How holistic replay ends.
 * LOOP plays again. STOP plays once and stops the pipeline after every stream has finished.
 * NOTHING plays once and leaves the pipeline running.
 */
enum class HolisticReplayOnEnd : std::int32_t {
    /// Play the recording again.
    LOOP = 0,
    /// Play once and stop the pipeline after every stream has finished.
    STOP = 1,
    /// Play once and leave the pipeline running.
    NOTHING = 2
};

/**
 * Name stored for a holistic replay ending.
 * @param onEnd Ending selected for the recording.
 * @returns "loop", "stop", or "nothing", the spelling used by record_config.json and DEPTHAI_REPLAY_ON_END.
 * @throws std::invalid_argument when onEnd is not one of the three values.
 */
inline const char* holisticReplayOnEndName(HolisticReplayOnEnd onEnd) {
    switch(onEnd) {
        case HolisticReplayOnEnd::LOOP:
            return "loop";
        case HolisticReplayOnEnd::STOP:
            return "stop";
        case HolisticReplayOnEnd::NOTHING:
            return "nothing";
    }
    throw std::invalid_argument("Holistic replay on end must be loop, stop, or nothing");
}

/**
 * Parse a holistic replay ending. Leading and trailing spaces are ignored and the match is case-insensitive.
 * @param text One of "loop", "stop", or "nothing".
 * @returns The ending named by the text.
 * @throws std::invalid_argument when text is not one of those names.
 */
inline HolisticReplayOnEnd holisticReplayOnEndFromString(const std::string& text) {
    std::size_t begin = 0;
    while(begin < text.size() && std::isspace(static_cast<unsigned char>(text[begin])) != 0) ++begin;
    std::size_t end = text.size();
    while(end > begin && std::isspace(static_cast<unsigned char>(text[end - 1])) != 0) --end;
    std::string lower;
    lower.reserve(end - begin);
    for(std::size_t index = begin; index < end; ++index) {
        lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(text[index]))));
    }
    if(lower == "loop") return HolisticReplayOnEnd::LOOP;
    if(lower == "stop") return HolisticReplayOnEnd::STOP;
    if(lower == "nothing") return HolisticReplayOnEnd::NOTHING;
    throw std::invalid_argument("Holistic replay on end must be loop, stop, or nothing");
}

/**
 * Configuration for recording and replaying messages
 */
struct RecordConfig {
    using Profile = dai::VideoEncoderProperties::Profile;
    enum class RecordReplayState { RECORD, REPLAY, NONE };
    enum class CompressionLevel : uint8_t { NONE, FASTEST, FAST, DEFAULT, SLOW, SLOWEST };

    /**
     * Fps of one holistic stream, stored in record_config.json under streams.
     */
    struct StreamConfig {
        /** Frames per second of this stream. */
        float fps = 30.f;
    };

    struct VideoEncoding {
        bool enabled = true;
        int bitrate = 0;
        Profile profile = Profile::H264_MAIN;
        bool lossless = false;
        int quality = 80;
    };

    RecordReplayState state = RecordReplayState::NONE;

    std::filesystem::path outputDir;
    VideoEncoding videoEncoding;
    CompressionLevel compressionLevel = CompressionLevel::DEFAULT;
    bool syncCameraOutputs = true;
    /** VIDEO keeps the encoder path. RAW_FRAMES records the camera frames directly. */
    RecordFormat format = RecordFormat::VIDEO;
    /** Keep the device copy after a holistic or record-node transfer. */
    bool keepOnDevice = false;
    /** Per-stream fps written for holistic replay. Optional when a JSON config is read. */
    std::map<std::string, StreamConfig> streams;
    /**
     * How holistic replay of this recording ends. Stored in record_config.json as "loop", "stop", or "nothing".
     * Absent means loop.
     */
    std::optional<HolisticReplayOnEnd> replayOnEnd;
};

struct NodeRecordParams {
    bool video;
    std::string name;
};

}  // namespace dai

using json = nlohmann::json;

namespace nlohmann {
template <>
struct adl_serializer<dai::RecordConfig> {
    static void to_json(json& j, const dai::RecordConfig& p) {  // NOLINT this is a specialization, naming conventions don't apply
        std::string profile;
        switch(p.videoEncoding.profile) {
            case dai::RecordConfig::Profile::H264_BASELINE:
                profile = "H264_BASELINE";
                break;
            case dai::RecordConfig::Profile::H264_HIGH:
                profile = "H264_HIGH";
                break;
            case dai::RecordConfig::Profile::H264_MAIN:
                profile = "H264_MAIN";
                break;
            case dai::RecordConfig::Profile::H265_MAIN:
                profile = "H265_MAIN";
                break;
            case dai::RecordConfig::Profile::MJPEG:
                profile = "MJPEG";
                break;
            case dai::RecordConfig::Profile::JPEG_TURBO:
                profile = "JPEG_TURBO";
                break;
        }
        auto vidEnc = json{{"enabled", p.videoEncoding.enabled},
                           {"bitrate", p.videoEncoding.bitrate},
                           {"profile", profile},
                           {"lossless", p.videoEncoding.lossless},
                           {"quality", p.videoEncoding.quality}};
        j = json{{"outputDir", p.outputDir}, {"videoEncoding", vidEnc}, {"compressionLevel", p.compressionLevel}, {"syncCameraOutputs", p.syncCameraOutputs}};
        j["format"] = p.format == dai::RecordFormat::RAW_FRAMES ? "RAW_FRAMES" : "VIDEO";
        j["keepOnDevice"] = p.keepOnDevice;
        json streams = json::object();
        for(const auto& stream : p.streams) {
            streams[stream.first] = json{{"fps", stream.second.fps}};
        }
        j["streams"] = streams;
        if(p.replayOnEnd.has_value()) j["replayOnEnd"] = holisticReplayOnEndName(*p.replayOnEnd);
    }

    static void from_json(const json& j, dai::RecordConfig& p) {  // NOLINT this is a specialization, naming conventions don't apply
        if(j.contains("videoEncoding")) {
            const auto& encoding = j.at("videoEncoding");
            if(encoding.contains("enabled")) encoding.at("enabled").get_to(p.videoEncoding.enabled);
            if(p.videoEncoding.enabled) {
                if(encoding.contains("bitrate")) encoding.at("bitrate").get_to(p.videoEncoding.bitrate);
                if(encoding.contains("lossless")) encoding.at("lossless").get_to(p.videoEncoding.lossless);
                if(encoding.contains("quality")) encoding.at("quality").get_to(p.videoEncoding.quality);
                if(encoding.contains("profile")) {
                    std::string profile;
                    encoding.at("profile").get_to(profile);
                    std::transform(profile.begin(), profile.end(), profile.begin(), ::tolower);
                    p.videoEncoding.profile = dai::RecordConfig::Profile::MJPEG;
                    if(profile == "h264_baseline" || profile == "avc_baseline") {
                        p.videoEncoding.profile = dai::RecordConfig::Profile::H264_BASELINE;
                    } else if(profile == "h264_high" || profile == "avc_high") {
                        p.videoEncoding.profile = dai::RecordConfig::Profile::H264_HIGH;
                    } else if(profile == "h264_main" || profile == "avc_main" || profile == "h264" || profile == "avc") {
                        p.videoEncoding.profile = dai::RecordConfig::Profile::H264_MAIN;
                    } else if(profile == "h265_main" || profile == "hevc_main" || profile == "h265" || profile == "hevc") {
                        p.videoEncoding.profile = dai::RecordConfig::Profile::H265_MAIN;
                    } else if(profile == "mjpeg") {
                        p.videoEncoding.profile = dai::RecordConfig::Profile::MJPEG;
                    } else if(profile == "jpeg_turbo") {
                        p.videoEncoding.profile = dai::RecordConfig::Profile::JPEG_TURBO;
                    }
                }
            }
        }
        if(j.contains("compressionLevel")) {
            j.at("compressionLevel").get_to(p.compressionLevel);
        }
        if(j.contains("syncCameraOutputs")) {
            j.at("syncCameraOutputs").get_to(p.syncCameraOutputs);
        }

        j.at("outputDir").get_to(p.outputDir);
        if(j.contains("format")) {
            std::string format;
            j.at("format").get_to(format);
            if(format == "VIDEO") {
                p.format = dai::RecordFormat::VIDEO;
            } else if(format == "RAW_FRAMES") {
                p.format = dai::RecordFormat::RAW_FRAMES;
            } else {
                throw std::invalid_argument("Unknown record format: " + format);
            }
        }
        if(j.contains("keepOnDevice")) {
            j.at("keepOnDevice").get_to(p.keepOnDevice);
        }
        if(j.contains("streams")) {
            p.streams.clear();
            for(const auto& stream : j.at("streams").items()) {
                dai::RecordConfig::StreamConfig streamConfig;
                stream.value().at("fps").get_to(streamConfig.fps);
                p.streams.emplace(stream.key(), streamConfig);
            }
        }
        if(j.contains("replayOnEnd") && !j.at("replayOnEnd").is_null()) {
            std::string onEnd;
            j.at("replayOnEnd").get_to(onEnd);
            p.replayOnEnd = dai::holisticReplayOnEndFromString(onEnd);
        }
    }
};
}  // namespace nlohmann
