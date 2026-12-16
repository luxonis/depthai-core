#include "depthai/pipeline/node/host/Replay.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/DatatypeEnum.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/xlink/XLinkConnection.hpp"
#include "opencv/ReplayInternal.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/node/host/ReplayPrepare.hpp"
#include "utility/ArchiveSession.hpp"
#include "utility/Environment.hpp"
#include "utility/InterruptCheck.hpp"
#include "utility/Platform.hpp"
#include "utility/RecordReplayImpl.hpp"
#include "utility/ReplayArchive.hpp"
#include "utility/ReplayPacing.hpp"
#include "utility/ReplayPlayback.hpp"

namespace dai {
namespace node {

namespace {

using Steady = std::chrono::steady_clock;
using SteadyTime = Steady::time_point;

bool deviceIsRvc4(const DeviceNode& node) {
    const auto device = node.getDevice();
    if(!device) return false;
    try {
        return device->getPlatform() == Platform::RVC4;
    } catch(const std::exception&) {
        return false;
    }
}

struct FileSnap {
    std::filesystem::path path;
    std::uintmax_t size = 0;
    std::filesystem::file_time_type mtime{};
};

FileSnap snapOf(const std::filesystem::path& path) {
    FileSnap snap;
    snap.path = path;
    snap.size = std::filesystem::file_size(path);
    snap.mtime = std::filesystem::last_write_time(path);
    return snap;
}

void checkSnap(const FileSnap& snap) {
    std::error_code error;
    const auto size = std::filesystem::file_size(snap.path, error);
    const auto mtime = std::filesystem::last_write_time(snap.path, error);
    if(error || size != snap.size || mtime != snap.mtime) {
        throw std::runtime_error("ReplayVideo frame changed during replay: " + snap.path.string());
    }
}

void checkCurrentSnap(const std::vector<FileSnap>& snaps, int index) {
    if(snaps.empty()) return;
    if(snaps.size() == 1) {
        checkSnap(snaps.front());
        return;
    }
    if(index < 0 || index >= static_cast<int>(snaps.size())) return;
    checkSnap(snaps[static_cast<std::size_t>(index)]);
}

void rejectEscapingArchiveLinks(const std::filesystem::path& archive) {
    utility::ArchiveSession session(archive, "ReplayVideo archive");
    session.forEachEntry([&](struct archive_entry* entry) {
        const char* link = archive_entry_symlink(entry);
        if(link == nullptr) link = archive_entry_hardlink(entry);
        if(link != nullptr && replay::escapesArchive(link)) {
            const char* name = archive_entry_pathname(entry);
            const std::string member = name == nullptr ? std::string(link) : std::string(name);
            throw std::runtime_error("ReplayVideo archive entry escapes: " + member);
        }
    });
}

void logLines(const std::shared_ptr<spdlog::async_logger>& logger, const std::vector<std::string>& lines) {
    if(!logger) return;
    for(const auto& line : lines) logger->info("{}", line);
}

void logProgress(
    const std::shared_ptr<spdlog::async_logger>& logger, const std::string& kind, const std::string& hash, std::uint64_t done, std::uint64_t total) {
    if(!logger || total == 0) return;
    if(kind == "upload") {
        logger->warn("Replay {} {} {}/{} {}", kind, hash, done, total, "bytes");
        return;
    }
    logger->info("Replay {} {} {}/{} {}", kind, hash, done, total, "frames");
}

void logUploadBoundaries(
    const std::shared_ptr<spdlog::async_logger>& logger, const std::string& hash, std::uint64_t done, std::uint64_t total, int& lastBucket) {
    if(total == 0) return;
    const int bucket = static_cast<int>((done * 100) / total) / 10 * 10;
    while(lastBucket + 10 <= bucket) {
        lastBucket += 10;
        logProgress(logger, "upload", hash, lastBucket >= 100 ? total : done, total);
    }
}

}  // namespace

struct ReplayRuntime {
    std::uint64_t nodeId = 0;
    std::uint64_t token = 0;
    std::shared_ptr<replay::LoopClock> clock;
    replay::StopVote vote;
    bool persistent = false;
    bool onHost = true;
    bool loop = true;
    bool stopAtEnd = true;
    bool fpsSet = false;
    float fps = 0.f;
    std::vector<std::string> cacheKeys;
    std::shared_ptr<Device> device;

    bool video = false;
    replay::ListedSource listed;
    replay::FrameReader reader;
    bool usePredecoded = false;
    std::filesystem::path predecodedDir;
    ImgFrame::Type outType = ImgFrame::Type::YUV420p;
    int outW = 0;
    int outH = 0;
    bool passthrough = false;
    bool recorded = false;
    int count = 0;
    replay::RecordedRange range;
    std::vector<std::shared_ptr<ImgFrame>> metadata;
    std::string metadataWarning;
    std::vector<FileSnap> snaps;
    std::filesystem::path mcapPath;
};

namespace {

constexpr std::uint64_t kDeviceUploadChunk = 32ull << 20;  // One stream call: Ctrl+C waits for at most one chunk (about 1 s on USB 2)

template <typename Write>
void readUploadChunks(const std::filesystem::path& path, std::uint64_t size, bool rejectTrailing, Write&& write) {
    std::ifstream input(path, std::ios::binary);
    if(!input) throw std::runtime_error("ReplayVideo source cannot be read: " + path.string());
    std::vector<std::uint8_t> chunk;
    std::uint64_t offset = 0;
    while(offset < size) {
        utility::checkInterrupt();
        const auto count = std::min<std::uint64_t>(kDeviceUploadChunk, size - offset);
        chunk.resize(static_cast<std::size_t>(count));
        input.read(reinterpret_cast<char*>(chunk.data()), static_cast<std::streamsize>(count));
        if(input.gcount() != static_cast<std::streamsize>(count) || input.bad()) {
            throw std::runtime_error("ReplayVideo source changed: " + path.string());
        }
        write(offset, chunk);
        offset += count;
    }
    if(rejectTrailing && (input.bad() || input.peek() != std::char_traits<char>::eof())) {
        throw std::runtime_error("ReplayVideo source changed: " + path.string());
    }
}

/// Uploads files under one cache key: a hit returns at once, a failure releases or aborts the key.
std::string uploadToCache(Device& device,
                          const std::shared_ptr<spdlog::async_logger>& logger,
                          const std::string& hash,
                          std::tuple<bool, std::string, std::uint64_t> prepared,
                          std::uint64_t total,
                          const std::function<void(const std::function<void(std::uint64_t)>&)>& writeAll) {
    bool completed = std::get<0>(prepared);
    try {
        if(completed) {
            if(logger) logger->info("Replay cache hit {}", hash);
            return std::get<1>(prepared);
        }
        std::uint64_t done = 0;
        int lastBucket = 0;
        writeAll([&](std::uint64_t bytes) {
            done += bytes;
            logUploadBoundaries(logger, hash, done, total, lastBucket);
        });
        device.replayCacheCommit(hash);
        completed = true;
        logUploadBoundaries(logger, hash, total, total, lastBucket);
    } catch(...) {
        try {
            if(completed)
                device.replayCacheRelease({hash});
            else
                device.replayCacheAbort(hash);
        } catch(const std::exception&) {
        }
        throw;
    }
    if(logger) logger->info("Replay cache upload {} {} bytes", hash, total);
    return std::get<1>(prepared);
}

std::string uploadFile(Device& device, const std::shared_ptr<spdlog::async_logger>& logger, const std::filesystem::path& file, const std::string& hash) {
    const auto total = static_cast<std::uint64_t>(std::filesystem::file_size(file));
    return uploadToCache(device, logger, hash, device.replayCachePrepareFile(hash, total), total, [&](const std::function<void(std::uint64_t)>& progress) {
        readUploadChunks(file, total, true, [&](std::uint64_t offset, const std::vector<std::uint8_t>& bytes) {
            device.replayCacheWrite(hash, offset, bytes);
            progress(bytes.size());
        });
    });
}

/// Uploads a flat set of files (name -> local path) as one cache directory.
std::string uploadFiles(Device& device,
                        const std::shared_ptr<spdlog::async_logger>& logger,
                        const std::string& hash,
                        const std::map<std::string, std::filesystem::path>& files,
                        bool rejectTrailing) {
    std::map<std::string, std::uint64_t> sizes;
    std::uint64_t total = 0;
    for(const auto& file : files) {
        const auto size = static_cast<std::uint64_t>(std::filesystem::file_size(file.second));
        if(size > std::numeric_limits<std::uint64_t>::max() - total) throw std::runtime_error("ReplayVideo directory size overflow");
        total += size;
        sizes.emplace(file.first, size);
    }
    return uploadToCache(device, logger, hash, device.replayCacheBeginDirectory(hash, sizes), total, [&](const std::function<void(std::uint64_t)>& progress) {
        for(const auto& file : files) {
            readUploadChunks(file.second, sizes.at(file.first), rejectTrailing, [&](std::uint64_t offset, const std::vector<std::uint8_t>& bytes) {
                device.replayCacheWriteFile(hash, file.first, offset, bytes);
                progress(bytes.size());
            });
        }
    });
}

void checkDirectoryClosed(const std::filesystem::path& directory) {
    std::string stream;
    for(const auto& entry : std::filesystem::directory_iterator(directory)) {
        if(!entry.is_regular_file()) continue;
        const auto filename = entry.path().filename().string();
        if(filename.empty() || filename.front() == '.') continue;
        if(replay::lowerExtension(entry.path()) != ".dai") continue;
        const auto stem = entry.path().stem().string();
        const auto split = stem.rfind('_');
        if(split == std::string::npos || split == 0) continue;
        stream = stem.substr(0, split);
        break;
    }
    if(stream.empty()) return;
    replay::rejectOpenDaiRecording(directory, stream);
}

void checkRecordingClosed(const replay::ListedSource& source) {
    if(source.kind != replay::ListedSource::Kind::FRAMES || !source.dai) return;
    replay::rejectOpenDaiRecording(source.path, source.stream);
}

std::pair<std::string, std::string> uploadDirectory(Device& device,
                                                    const std::shared_ptr<spdlog::async_logger>& logger,
                                                    const std::filesystem::path& directory) {
    std::map<std::string, std::filesystem::path>
        files;  // Flat directory and its TR-1 hash, including metadata sidecars. A tar would change the hash and the cache size.
    for(const auto& entry : std::filesystem::directory_iterator(directory)) {
        const auto name = entry.path().filename().string();
        if(name.empty() || name.front() == '.') continue;
        if(entry.is_symlink()) throw std::runtime_error("ReplayVideo directory contains a symbolic link: " + entry.path().string());
        if(!entry.is_regular_file()) continue;
        files.emplace(name, entry.path());
    }
    checkDirectoryClosed(directory);
    const auto hash = replay::sha1OfDirectory(directory);
    return {hash, uploadFiles(device, logger, hash, files, true)};
}

std::pair<std::string, std::string> uploadFilePair(Device& device,
                                                   const std::shared_ptr<spdlog::async_logger>& logger,
                                                   const std::filesystem::path& video,
                                                   const std::filesystem::path& metadata,
                                                   const std::string& hash) {
    const auto videoName = video.filename().string();
    const auto metadataName = metadata.filename().string();
    if(videoName == metadataName) throw std::runtime_error("ReplayVideo metadata file name matches the video");
    return {hash, uploadFiles(device, logger, hash, {{videoName, video}, {metadataName, metadata}}, false)};
}

replay::CacheSlot acquireSlot(ReplayRuntime& runtime,
                              const std::shared_ptr<spdlog::async_logger>& logger,
                              const replay::CacheSlotRequest& request,
                              bool copyBytes) {
    auto slot = replay::beginCacheEntry(runtime.nodeId, runtime.token, runtime.persistent, request);
    if(slot.hit) {
        logLines(logger, slot.logs);
        runtime.cacheKeys.push_back(request.key);
        return slot;
    }
    try {
        replay::commitCacheEntry(runtime.nodeId, runtime.token, runtime.persistent, request);
    } catch(...) {
        replay::abortCacheEntry(request.key);
        throw;
    }
    runtime.cacheKeys.push_back(request.key);
    if(copyBytes && logger) logger->info("Replay cache upload {} {} bytes", request.sourceHash, request.sizeBytes);
    return slot;
}

/// Extracts a host archive into the host cache (or finds it there) and returns the extracted root.
std::filesystem::path extractArchiveToCache(ReplayRuntime& runtime,
                                            const std::shared_ptr<spdlog::async_logger>& logger,
                                            const std::filesystem::path& archive,
                                            const std::string& hash) {
    rejectEscapingArchiveLinks(archive);
    const auto extracted = replay::archivePayloadBytes(archive);
    replay::CacheSlotRequest request;
    request.key = hash;
    request.kind = ReplayCacheKind::SOURCE;
    request.sourceHash = hash;
    request.sizeBytes = extracted;
    request.diskBytes = extracted;
    request.ownsFiles = true;
    auto slot = replay::beginCacheEntry(runtime.nodeId, runtime.token, runtime.persistent, request);
    try {
        if(!slot.hit) {
            const auto listing = replay::extractReplayArchive(archive, slot.path);
            request.sizeBytes = listing.entryBytes;
            request.diskBytes = listing.entryBytes;
            replay::commitCacheEntry(runtime.nodeId, runtime.token, runtime.persistent, request);
            if(logger) logger->info("Replay cache upload {} {} bytes", hash, listing.entryBytes);
        } else {
            logLines(logger, slot.logs);
        }
    } catch(...) {
        if(!slot.hit) replay::abortCacheEntry(request.key);
        throw;
    }
    runtime.cacheKeys.push_back(hash);
    return slot.path;
}

/// Leaves the stop vote and releases the cache entries of a prepared source.
void releaseRuntime(ReplayRuntime& runtime, const std::shared_ptr<spdlog::async_logger>& logger) {
    runtime.vote.abandon();
    try {
        if(runtime.onHost)
            replay::releaseReplayNode(runtime.nodeId, runtime.token);
        else if(runtime.device)
            runtime.device->replayCacheRelease(runtime.cacheKeys);
    } catch(const std::exception& ex) {
        if(logger) logger->warn("Replay cache release failed: {}", ex.what());
    }
}

std::filesystem::path automaticMetadata(const std::filesystem::path& sourcePath) {
    std::error_code error;
    if(std::filesystem::is_directory(sourcePath, error)) return replay::inspectReplaySource(sourcePath).autoMetadata;
    if(error) return {};
    if(replay::lowerExtension(sourcePath) == ".mcap") return {};
    const auto metadata = sourcePath.parent_path() / (sourcePath.stem().string() + ".mcap");
    if(!std::filesystem::is_regular_file(metadata)) return {};
    return metadata;
}

void applyEnv(bool& persistent, bool persistentSet, std::int32_t& decodeMode, bool decodeModeSet, const char* nodeName) {
    if(!persistentSet) {
        const auto flag = utility::getEnvAs<std::string>("DEPTHAI_REPLAY_PERSISTENT_UPLOAD", "", false);
        if(flag == "1" || flag == "true" || flag == "TRUE") persistent = true;
    }
    if(!decodeModeSet) {
        const auto mode = utility::getEnvAs<std::string>("DEPTHAI_REPLAY_DECODE_MODE", "", false);
        if(mode.empty() || mode == "STREAM")
            decodeMode = 0;
        else if(mode == "PRE_DECODE")
            decodeMode = 1;
        else
            throw std::runtime_error(std::string(nodeName) + " decode mode is not supported: " + mode);
    }
}

void checkFps(float fps, bool fpsSet, const char* nodeName) {
    if(fpsSet && !std::isfinite(fps)) throw std::runtime_error(std::string(nodeName) + " fps is not a finite number");
    if(fpsSet && fps < 0.f) throw std::runtime_error(std::string(nodeName) + " fps must be 0 or more");
}

#ifdef DEPTHAI_ENABLE_PROTOBUF
void noteDaiTiming(ReplayRuntime& runtime, const ImgFrame& frame, int index) {
    if(index == 0) runtime.range = replay::RecordedRange{};
    if(index > 0 && frame.getSequenceNum() <= runtime.range.seqLast) throw std::runtime_error("ReplayVideo sequence numbers do not increase");
    runtime.range.add(frame, "ReplayVideo");
    runtime.recorded = true;
}
#endif

std::shared_ptr<ImgFrame> frameFromPixels(const std::shared_ptr<ImgFrame>& raw, const ReplayRuntime& runtime, const std::shared_ptr<ImgFrame>& metadata) {
    const bool passthrough = runtime.passthrough || !replay::isReplayOutType(raw->getType());
    auto frame = passthrough ? raw : replay::convertPixels(raw, runtime.outType, runtime.outW, runtime.outH);
    if(metadata != nullptr) {
        frame->sourceFb = metadata->sourceFb;
        frame->cam = metadata->cam;
        frame->instanceNum = metadata->instanceNum;
        frame->category = metadata->category;
        frame->transformation = metadata->transformation;
    } else if(!passthrough && raw->sourceFb.width == 0) {
        frame->sourceFb = frame->fb;
    }
    if(!runtime.passthrough && (runtime.outW != runtime.listed.width || runtime.outH != runtime.listed.height) && runtime.listed.width > 0
       && runtime.listed.height > 0 && frame->transformation.getSize().first == static_cast<std::size_t>(runtime.listed.width)
       && frame->transformation.getSize().second == static_cast<std::size_t>(runtime.listed.height)) {
        frame->transformation.addScale(static_cast<float>(runtime.outW) / static_cast<float>(runtime.listed.width),
                                       static_cast<float>(runtime.outH) / static_cast<float>(runtime.listed.height));
    }
    if(!passthrough && frame->transformation.getSize().first == 0) {
        frame->transformation = ImgTransformation(static_cast<size_t>(frame->getWidth()), static_cast<size_t>(frame->getHeight()));
    }
    return frame;
}

std::optional<replay::RecordedTime> timingFrom(const ImgFrame& frame, const std::shared_ptr<ImgFrame>& metadata, bool useFrameTiming) {
    if(metadata != nullptr) return replay::RecordedTime::of(*metadata);
    if(useFrameTiming) return replay::RecordedTime::of(frame);
    return std::nullopt;
}

#ifdef DEPTHAI_ENABLE_PROTOBUF
struct MeasuredDecode {
    std::vector<std::shared_ptr<ImgFrame>> frames;
    std::uint64_t bytes = 0;
};

bool takeDecodedHit(ReplayRuntime& runtime, const std::shared_ptr<spdlog::async_logger>& logger, const replay::CacheSlotRequest& request) {
    bool cached = false;
    for(const auto& entry : replay::readHostCacheInfo().entries) {
        if(entry.key == request.key) {
            cached = true;
            break;
        }
    }
    if(!cached) return false;
    auto slot = replay::beginCacheEntry(runtime.nodeId, runtime.token, runtime.persistent, request);
    if(!slot.hit) {
        replay::abortCacheEntry(request.key);
        return false;
    }
    logLines(logger, slot.logs);
    runtime.cacheKeys.push_back(request.key);
    runtime.usePredecoded = true;
    runtime.predecodedDir = slot.path;
    return true;
}

void readDecodedPass(ReplayRuntime& runtime, const std::filesystem::path& metadataPath, bool decodingToCache, MeasuredDecode& measured) {
    if(decodingToCache && runtime.count > 0) measured.frames.reserve(static_cast<std::size_t>(runtime.count));
    for(int index = 0; index < runtime.count; index++) {
        checkCurrentSnap(runtime.snaps, index);
        if(runtime.listed.dai && !decodingToCache) {
            if(metadataPath.empty()) {
                const auto header = replay::probeDaiHeader(runtime.listed.frames[static_cast<std::size_t>(index)].path);
                noteDaiTiming(runtime, *header, index);
            }
            continue;
        }
        auto pixels = runtime.reader.read(index);
        if(runtime.listed.dai && metadataPath.empty()) noteDaiTiming(runtime, *pixels, index);
        if(!decodingToCache) continue;
        const auto metadata = index < static_cast<int>(runtime.metadata.size()) ? runtime.metadata[static_cast<std::size_t>(index)] : nullptr;
        auto frame = frameFromPixels(pixels, runtime, metadata);
        const auto timing = timingFrom(*pixels, metadata, runtime.listed.dai);
        if(timing) {
            frame->setSequenceNum(timing->sequence);
            frame->setTimestamp(timing->timestamp);
            frame->setTimestampDevice(timing->timestampDevice);
            frame->setTimestampSystem(timing->timestampSystem);
        }
        const auto stored = replay::storedDaiBytes(*frame);
        if(stored > std::numeric_limits<std::uint64_t>::max() - measured.bytes) throw std::runtime_error("Replay cache frame is too large");
        measured.bytes += stored;
        measured.frames.push_back(std::move(frame));
    }
}

void writeDecodedCache(ReplayRuntime& runtime,
                       const std::shared_ptr<spdlog::async_logger>& logger,
                       const std::string& hash,
                       replay::CacheSlotRequest& request,
                       MeasuredDecode& measured) {
    request.sizeBytes = measured.bytes;
    request.diskBytes = measured.bytes;
    auto slot = replay::beginCacheEntry(runtime.nodeId, runtime.token, runtime.persistent, request);
    if(slot.hit) {
        logLines(logger, slot.logs);
        runtime.cacheKeys.push_back(request.key);
        runtime.usePredecoded = true;
        runtime.predecodedDir = slot.path;
        return;
    }
    try {
        const auto total = static_cast<std::uint64_t>(runtime.count);
        for(int index = 0; index < static_cast<int>(measured.frames.size()); index++) {
            char name[32];
            std::snprintf(name, sizeof(name), "frame_%08d.dai", index);
            measured.frames[static_cast<std::size_t>(index)]->save(slot.path / name);
            const auto done = static_cast<std::uint64_t>(index + 1);
            if(runtime.count < 10 || done == total || (index + 1) % std::max(runtime.count / 10, 1) == 0) {
                logProgress(logger, "decode", hash, done, total);
            }
        }
        replay::commitCacheEntry(runtime.nodeId, runtime.token, runtime.persistent, request);
    } catch(...) {
        replay::abortCacheEntry(request.key);
        throw;
    }
    runtime.cacheKeys.push_back(request.key);
    runtime.usePredecoded = true;
    runtime.predecodedDir = slot.path;
}

void preparePredecoded(ReplayRuntime& runtime,
                       const std::shared_ptr<spdlog::async_logger>& logger,
                       const std::string& hash,
                       bool predecode,
                       const std::filesystem::path& metadataPath) {
    if(!predecode) {
        MeasuredDecode ignored;
        readDecodedPass(runtime, metadataPath, false, ignored);
        return;
    }
    replay::CacheSlotRequest request;
    request.key = hash + "_" + runtime.listed.stream + "_" + replay::frameTypeName(runtime.outType) + "_" + std::to_string(runtime.outW) + "x"
                  + std::to_string(runtime.outH);
    request.kind = ReplayCacheKind::DECODED;
    request.sourceHash = hash;
    request.ownsFiles = true;
    if(takeDecodedHit(runtime, logger, request)) return;
    MeasuredDecode measured;
    readDecodedPass(runtime, metadataPath, true, measured);
    writeDecodedCache(runtime, logger, hash, request, measured);
}
#endif

}  // namespace

}  // namespace node

namespace replay {

std::uint64_t storedDaiBytes(const ImgFrame& frame) {
#ifndef DEPTHAI_ENABLE_PROTOBUF
    (void)frame;
    throw std::runtime_error("ReplayVideo of .dai frames requires protobuf support");
#else
    const auto varintBytes = [](std::uint64_t value) {
        std::uint64_t bytes = 1;
        while(value >= 0x80ull) {
            value >>= 7;
            ++bytes;
        }
        return bytes;
    };
    const auto addBytes = [](std::uint64_t total, std::uint64_t extra) {
        if(extra > std::numeric_limits<std::uint64_t>::max() - total) throw std::runtime_error("Replay cache frame is too large");
        return total + extra;
    };
    const auto lengthDelimited = [&](std::uint64_t fieldNumber, std::uint64_t size) {
        return addBytes(addBytes(varintBytes((fieldNumber << 3) | 2ull), varintBytes(size)), size);
    };
    const auto metadata = frame.serializeProto(true);
    const auto payload = static_cast<std::uint64_t>(frame.getData().size());
    std::uint64_t inner = metadata.size();
    if(payload > 0) inner = addBytes(inner, lengthDelimited(11, payload));
    const auto schema = frame.serializeSchema().schemaName;
    std::uint64_t outer = 0;
    if(!schema.empty()) outer = addBytes(outer, lengthDelimited(1, static_cast<std::uint64_t>(schema.size())));
    if(inner > 0) outer = addBytes(outer, lengthDelimited(3, inner));
    return outer;
#endif
}

}  // namespace replay

namespace node {

void releaseEveryReplayPrepare(Pipeline& pipeline) {
    for(const auto& node : pipeline.getAllNodes()) {
        if(auto video = std::dynamic_pointer_cast<ReplayVideo>(node)) video->releaseAfterStop();
        if(auto metadata = std::dynamic_pointer_cast<ReplayMetadataOnly>(node)) metadata->releaseAfterStop();
    }
}

namespace {

std::uint64_t uploadBytes(const std::filesystem::path& path) {
    std::error_code error;
    if(!std::filesystem::is_directory(path, error)) {
        const auto size = std::filesystem::file_size(path, error);
        return error ? 0 : static_cast<std::uint64_t>(size);
    }
    std::uint64_t total = 0;
    for(const auto& entry : std::filesystem::directory_iterator(path, error)) {
        const auto name = entry.path().filename().string();
        if(name.empty() || name.front() == '.' || !entry.is_regular_file(error)) continue;
        const auto size = entry.file_size(error);
        if(!error) total += static_cast<std::uint64_t>(size);
    }
    return total;
}

}  // namespace

void checkDeviceReplayCacheFit(Pipeline& pipeline) {
    // One start holds all of its uploads together, and each upload may evict idle entries to make room for itself.
    // Refuse the start before the first upload when its sources cannot be held together.
    std::map<const Device*, std::pair<std::shared_ptr<Device>, std::map<std::string, std::uint64_t>>> uploads;
    for(const auto& node : pipeline.getAllNodes()) {
        std::shared_ptr<Device> device;
        std::filesystem::path source;
        std::filesystem::path metadata;
        if(auto video = std::dynamic_pointer_cast<ReplayVideo>(node)) {
            if(video->runOnHost() || !video->properties.sourcePathSet) continue;
            if(static_cast<ReplaySourceLocation>(video->properties.sourceLocation) != ReplaySourceLocation::HOST) continue;
            device = video->getDevice();
            source = video->properties.sourcePath;
            std::error_code error;
            if(!std::filesystem::is_directory(source, error)) {
                if(video->properties.metadataPathSet)
                    metadata = video->properties.metadataPath;
                else if(!replay::isArchiveName(source))
                    metadata = automaticMetadata(source);
            }
        } else if(auto only = std::dynamic_pointer_cast<ReplayMetadataOnly>(node)) {
            if(only->runOnHost() || !only->properties.sourcePathSet) continue;
            if(static_cast<ReplaySourceLocation>(only->properties.sourceLocation) != ReplaySourceLocation::HOST) continue;
            device = only->getDevice();
            source = only->properties.sourcePath;
        } else {
            continue;
        }
        if(!device || source.empty()) continue;
        const auto key = source.lexically_normal().string() + '\n' + metadata.lexically_normal().string();
        auto& perDevice = uploads[device.get()];
        perDevice.first = device;
        perDevice.second[key] = uploadBytes(source) + (metadata.empty() ? 0 : uploadBytes(metadata));
    }
    for(const auto& item : uploads) {
        const auto& sources = item.second.second;
        if(sources.size() < 2) continue;  // One source: the device checks it before it evicts anything
        std::uint64_t needed = 0;
        for(const auto& source : sources) needed += source.second;
        const auto limit = item.second.first->getReplayCacheInfo().limitBytes;
        if(needed > limit) {
            throw std::runtime_error("Replay cache needs " + std::to_string(needed) + " bytes for the " + std::to_string(sources.size())
                                     + " sources of this pipeline, limit " + std::to_string(limit) + " bytes");
        }
    }
}

ReplayVideo::ReplayVideo() = default;

ReplayVideo::ReplayVideo(const std::shared_ptr<Device>& device) : DeviceNodeCRTP<DeviceNode, ReplayVideo, ReplayVideoProperties>(device) {}

ReplayVideo::ReplayVideo(std::unique_ptr<Properties> props) : DeviceNodeCRTP<DeviceNode, ReplayVideo, ReplayVideoProperties>(std::move(props)) {}

ReplayVideo::~ReplayVideo() {
    releaseAfterStop();
}

void ReplayVideo::releaseAfterStop() {
    if(runtime == nullptr) return;
    releaseRuntime(*runtime, pimpl->logger);
    rearmPipelineStop = false;
    prepared = false;
    runtime.reset();
}

void ReplayVideo::invalidatePrepare() {
    prepared = false;
    runtime.reset();
}

bool ReplayVideo::isSupportedOutFrameType(ImgFrame::Type type) {
    return replay::isReplayOutType(type);
}

void ReplayVideo::setReplayCacheLimit(std::uint64_t bytes) {
    replay::writeHostCacheLimit(bytes);
}

ReplayCacheInfo ReplayVideo::getReplayCacheInfo() {
    return replay::readHostCacheInfo();
}

void ReplayVideo::clearReplayCache() {
    replay::clearHostCache();
}

std::filesystem::path ReplayVideo::getReplayMetadataFile() const {
    return properties.metadataPath;
}

std::filesystem::path ReplayVideo::getReplayVideoFile() const {
    return properties.sourcePath;
}

ImgFrame::Type ReplayVideo::getOutFrameType() const {
    return static_cast<ImgFrame::Type>(properties.outFrameType);
}

bool ReplayVideo::getOutFrameTypeSet() const {
    return properties.outFrameTypeSet;
}

std::tuple<int, int> ReplayVideo::getSize() const {
    if(!properties.sizeSet) return {0, 0};
    return {properties.width, properties.height};
}

float ReplayVideo::getFps() const {
    if(!properties.fpsSet) return 0.f;
    return properties.fps;
}

bool ReplayVideo::getLoop() const {
    return properties.loop;
}

ReplaySourceLocation ReplayVideo::getSourceLocation() const {
    return static_cast<ReplaySourceLocation>(properties.sourceLocation);
}

ReplayDecodeMode ReplayVideo::getDecodeMode() const {
    return static_cast<ReplayDecodeMode>(properties.decodeMode);
}

bool ReplayVideo::getPersistentUpload() const {
    return properties.persistentUpload;
}

std::string ReplayVideo::getArchiveEntry() const {
    return properties.archiveEntry;
}

bool ReplayVideo::getStopPipelineAtEnd() const {
    return properties.stopPipelineAtEnd;
}

ReplayVideo& ReplayVideo::setReplayVideoFile(const std::filesystem::path& replayVideo) {
    return setSource(replayVideo, ReplaySourceLocation::HOST);
}

ReplayVideo& ReplayVideo::setReplayMetadataFile(const std::filesystem::path& replayFile) {
    return setMetadataFile(replayFile);
}

ReplayVideo& ReplayVideo::setOutFrameType(ImgFrame::Type outFrameType) {
    properties.outFrameType = static_cast<std::int32_t>(outFrameType);
    properties.outFrameTypeSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setSize(std::tuple<int, int> size) {
    properties.width = std::get<0>(size);
    properties.height = std::get<1>(size);
    properties.sizeSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setSize(int width, int height) {
    return setSize(std::make_tuple(width, height));
}

ReplayVideo& ReplayVideo::setFps(float fps) {
    properties.fps = fps;
    properties.fpsSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setLoop(bool loop) {
    properties.loop = loop;
    properties.loopSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setSource(const std::filesystem::path& path, ReplaySourceLocation location) {
    properties.sourcePath = path.string();
    properties.sourcePathSet = true;
    properties.sourceLocation = static_cast<std::int32_t>(location);
    properties.sourceLocationSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setMetadataFile(const std::filesystem::path& path) {
    properties.metadataPath = path.string();
    properties.metadataPathSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setDecodeMode(ReplayDecodeMode mode) {
    properties.decodeMode = static_cast<std::int32_t>(mode);
    properties.decodeModeSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setRunOnHost(bool runOnHost) {
    properties.runOnHostMode = runOnHost ? 1 : 2;
    return *this;
}

ReplayVideo& ReplayVideo::setPersistentUpload(bool persistent) {
    properties.persistentUpload = persistent;
    properties.persistentUploadSet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setArchiveEntry(const std::string& entry) {
    properties.archiveEntry = entry;
    properties.archiveEntrySet = true;
    return *this;
}

ReplayVideo& ReplayVideo::setStopPipelineAtEnd(bool stopPipeline) {
    properties.stopPipelineAtEnd = stopPipeline;
    properties.stopPipelineAtEndSet = true;
    return *this;
}

bool ReplayVideo::runOnHost() const {
    if(properties.runOnHostMode == 1) return true;
    if(properties.runOnHostMode == 2) return false;
    return !deviceIsRvc4(*this);
}

void ReplayVideo::buildStage1() {
    auto& logger = pimpl->logger;
    try {
        if(prepared) return;
        checkFps(properties.fps, properties.fpsSet, "ReplayVideo");
        if(properties.sizeSet && (properties.width <= 0 || properties.height <= 0 || (properties.width % 2) != 0 || (properties.height % 2) != 0)) {
            throw std::runtime_error("ReplayVideo size " + std::to_string(properties.width) + "x" + std::to_string(properties.height) + " is not supported");
        }
        if(properties.outFrameTypeSet && !replay::isReplayOutType(static_cast<ImgFrame::Type>(properties.outFrameType))) {
            throw std::runtime_error(std::string("ReplayVideo output type is not supported: ")
                                     + replay::frameTypeName(static_cast<ImgFrame::Type>(properties.outFrameType)));
        }
        const bool onHost = runOnHost();
        if(properties.runOnHostMode == 2 && !deviceIsRvc4(*this)) {
            throw std::runtime_error("ReplayVideo setRunOnHost(false) is not supported without an RVC4 device");
        }
        if(!properties.sourcePathSet || properties.sourcePath.empty()) throw std::runtime_error("ReplayVideo source is not set");
        const auto location = static_cast<ReplaySourceLocation>(properties.sourceLocation);
        const std::filesystem::path sourcePath(properties.sourcePath);
        if(location == ReplaySourceLocation::DEVICE) {
            if(onHost) throw std::runtime_error("ReplayVideo DEVICE source cannot run on the host");
            if(!sourcePath.is_absolute()) throw std::runtime_error("ReplayVideo device path must be absolute: " + sourcePath.string());
        }
        applyEnv(properties.persistentUpload, properties.persistentUploadSet, properties.decodeMode, properties.decodeModeSet, "ReplayVideo");
        const bool predecode = properties.decodeMode == static_cast<std::int32_t>(ReplayDecodeMode::PRE_DECODE);

        runtime = std::make_unique<ReplayRuntime>();
        runtime->nodeId = static_cast<std::uint64_t>(id < 0 ? 0 : id);
        runtime->clock = replay::LoopClock::of(parent.lock().get());
        runtime->token = runtime->clock->token();
        runtime->persistent = properties.persistentUpload;
        runtime->onHost = onHost;
        runtime->loop = properties.loop;
        runtime->stopAtEnd = properties.stopPipelineAtEnd;
        runtime->fpsSet = properties.fpsSet && properties.fps > 0.f && std::isfinite(properties.fps);
        runtime->fps = properties.fps;
        runtime->device = getDevice();

        if(!onHost && location == ReplaySourceLocation::DEVICE) {
            properties.resolvedPath = sourcePath.string();
            properties.resolvedOnHost = false;
            properties.sourceHash.clear();
            if(!properties.sizeSet) {
                const auto size = getDevice()->replayCacheSourceSize(sourcePath.string());
                properties.resolvedWidth = std::get<0>(size);
                properties.resolvedHeight = std::get<1>(size);
                properties.resolvedFps = static_cast<float>(std::get<2>(size));
            }
            prepared = true;
            return;
        }

        if(onHost && getDevice() && getDevice()->getProtocol() == X_LINK_LOCAL_SHDMEM) replay::setReplayCacheStandalone(true);

        std::filesystem::path local = sourcePath;
        std::string hash;
        const bool archive = !std::filesystem::is_directory(sourcePath) && replay::isArchiveName(sourcePath);
        if(!std::filesystem::exists(sourcePath)) throw std::runtime_error("ReplayVideo source is missing: " + sourcePath.string());

        if(onHost && archive) {
            hash = replay::sha1OfFile(sourcePath);
            const auto root = extractArchiveToCache(*runtime, logger, sourcePath, hash);
            local = properties.archiveEntrySet ? replay::resolveArchiveEntry(root, properties.archiveEntry, false) : replay::selectReplayArchiveSource(root);
        } else if(onHost && std::filesystem::is_directory(sourcePath)) {
            hash = replay::sha1OfDirectory(sourcePath);
            replay::CacheSlotRequest request;
            request.key = hash;
            request.kind = ReplayCacheKind::SOURCE;
            request.sourceHash = hash;
            request.ownsFiles = false;
            request.externalPath = sourcePath;
            request.sizeBytes = 0;
            request.diskBytes = 0;
            auto slot = acquireSlot(*runtime, logger, request, false);
            local = properties.archiveEntrySet ? replay::resolveArchiveEntry(sourcePath, properties.archiveEntry, false) : sourcePath;
            (void)slot;
        } else if(onHost) {
            std::filesystem::path metadata = properties.metadataPathSet ? std::filesystem::path(properties.metadataPath) : std::filesystem::path{};
            hash =
                (!metadata.empty() && std::filesystem::exists(metadata)) ? replay::sha1OfFileAndMetadata(sourcePath, metadata) : replay::sha1OfFile(sourcePath);
            replay::CacheSlotRequest request;
            request.key = hash;
            request.kind = ReplayCacheKind::SOURCE;
            request.sourceHash = hash;
            request.sizeBytes = 0;
            request.diskBytes = 0;
            request.ownsFiles = false;
            request.externalPath = sourcePath;
            acquireSlot(*runtime, logger, request, false);
            local = sourcePath;
        } else {
            const bool directory = std::filesystem::is_directory(sourcePath);
            std::filesystem::path pairedMetadata;
            if(!directory && properties.metadataPathSet) {
                pairedMetadata = properties.metadataPath;
                if(!std::filesystem::exists(pairedMetadata)) {
                    throw std::runtime_error("ReplayVideo metadata file is missing: " + pairedMetadata.string());
                }
            } else if(!directory && !archive) {
                const auto automatic = automaticMetadata(sourcePath);
                if(!automatic.empty() && std::filesystem::is_regular_file(automatic)) pairedMetadata = automatic;
            }
            if(!directory && !pairedMetadata.empty()) {
                hash = replay::sha1OfFileAndMetadata(sourcePath, pairedMetadata);
                const auto uploaded = uploadFilePair(*getDevice(), logger, sourcePath, pairedMetadata, hash);
                const std::filesystem::path cacheDirectory(uploaded.second);
                properties.resolvedPath = (cacheDirectory / sourcePath.filename()).string();
                properties.resolvedMetadataPath = (cacheDirectory / pairedMetadata.filename()).string();
            } else if(directory) {
                std::tie(hash, properties.resolvedPath) = uploadDirectory(*getDevice(), logger, sourcePath);
                if(properties.metadataPathSet) {
                    runtime->cacheKeys.push_back(hash);  // Before the metadata upload: its failure path releases the directory too
                    const std::filesystem::path metadata = properties.metadataPath;
                    if(!std::filesystem::is_regular_file(metadata)) throw std::runtime_error("ReplayVideo metadata file is missing: " + metadata.string());
                    const auto metadataHash = replay::sha1OfFile(metadata);
                    properties.resolvedMetadataPath = uploadFile(*getDevice(), logger, metadata, metadataHash);
                    if(metadataHash != hash) runtime->cacheKeys.push_back(metadataHash);
                }
            } else {
                hash = replay::sha1OfFile(sourcePath);
                properties.resolvedPath = uploadFile(*getDevice(), logger, sourcePath, hash);
            }
            properties.sourceHash = hash;
            properties.resolvedOnHost = false;
            if(std::find(runtime->cacheKeys.begin(), runtime->cacheKeys.end(), hash) == runtime->cacheKeys.end()) runtime->cacheKeys.push_back(hash);
        }

        if(!onHost) {
            prepared = true;
            properties.sourceHash = hash;
            return;
        }

        runtime->listed = replay::inspectReplaySource(local);
        checkRecordingClosed(runtime->listed);
        if(!properties.sizeSet && ((runtime->listed.width % 2) != 0 || (runtime->listed.height % 2) != 0)) {
            throw std::runtime_error("ReplayVideo size " + std::to_string(runtime->listed.width) + "x" + std::to_string(runtime->listed.height)
                                     + " is not supported");
        }
        const bool keepDaiType = runtime->listed.dai && !runtime->listed.mjpegDai && !properties.outFrameTypeSet && !properties.sizeSet;
        if(keepDaiType) {
            runtime->outType = runtime->listed.sourceType;
            runtime->passthrough = runtime->listed.passthrough;
            runtime->outW = runtime->listed.width;
            runtime->outH = runtime->listed.height;
        } else {
            if(runtime->listed.passthrough) {
                throw std::runtime_error(std::string("ReplayVideo output type is not supported: ") + replay::frameTypeName(runtime->listed.sourceType));
            }
            runtime->outType = properties.outFrameTypeSet ? static_cast<ImgFrame::Type>(properties.outFrameType)
                               : (runtime->listed.dai && !runtime->listed.mjpegDai && replay::isReplayOutType(runtime->listed.sourceType))
                                   ? runtime->listed.sourceType
                                   : ImgFrame::Type::YUV420p;
            if(!replay::isReplayOutType(runtime->outType)) {
                throw std::runtime_error(std::string("ReplayVideo output type is not supported: ") + replay::frameTypeName(runtime->outType));
            }
            runtime->outW = properties.sizeSet ? properties.width : runtime->listed.width;
            runtime->outH = properties.sizeSet ? properties.height : runtime->listed.height;
        }
        runtime->count = runtime->listed.frameCount;
        if(runtime->listed.kind == replay::ListedSource::Kind::MCAP) {
            throw std::runtime_error("ReplayVideo source is metadata only: " + local.string());
        }

        std::filesystem::path metadataPath;
        if(runtime->listed.dai) {
            if(properties.metadataPathSet || !runtime->listed.autoMetadata.empty()) {
                runtime->metadataWarning = "ReplayVideo ignored metadata file for a .dai stream: "
                                           + (properties.metadataPathSet ? properties.metadataPath : runtime->listed.autoMetadata.string());
            }
        } else if(properties.metadataPathSet) {
            metadataPath = properties.metadataPath;
            if(!std::filesystem::exists(metadataPath)) throw std::runtime_error("ReplayVideo metadata file is missing: " + metadataPath.string());
        } else if(!runtime->listed.autoMetadata.empty()) {
            metadataPath = runtime->listed.autoMetadata;
        }
        if(!metadataPath.empty()) {
#ifndef DEPTHAI_ENABLE_PROTOBUF
            throw std::runtime_error("ReplayVideo of .mcap metadata requires protobuf support");
#else
            const auto scan = replay::scanMcap(metadataPath, true, "ReplayVideo");
            std::vector<std::int64_t> frameSequences;
            for(const auto& frame : runtime->listed.frames) frameSequences.push_back(frame.sequence);
            auto aligned = replay::alignMetadata(scan.frames, runtime->listed.frameCount, frameSequences);
            const auto message = aligned.front();
            if(message != nullptr
               && (static_cast<int>(message->getWidth()) != runtime->listed.width || static_cast<int>(message->getHeight()) != runtime->listed.height)) {
                throw std::runtime_error("ReplayVideo metadata frame size does not match: message 0 is " + std::to_string(message->getWidth()) + "x"
                                         + std::to_string(message->getHeight()));
            }
            for(const auto& frame : aligned) runtime->range.add(*frame, "ReplayVideo");
            runtime->metadata = std::move(aligned);
            runtime->recorded = true;
#endif
        }

        if(runtime->listed.kind == replay::ListedSource::Kind::VIDEO) runtime->snaps.push_back(snapOf(runtime->listed.path));
        for(const auto& frame : runtime->listed.frames) runtime->snaps.push_back(snapOf(frame.path));

        runtime->reader.open(runtime->listed);
        if(predecode || runtime->listed.dai) {
#ifndef DEPTHAI_ENABLE_PROTOBUF
            throw std::runtime_error(runtime->listed.dai ? "ReplayVideo of .dai frames requires protobuf support"
                                                         : "ReplayVideo predecode to .dai frames requires protobuf support");
#else
            preparePredecoded(*runtime, logger, hash, predecode, metadataPath);
#endif
        } else {
            for(const auto& snap : runtime->snaps) checkSnap(snap);
            runtime->reader.read(0);
        }
        if(runtime->recorded) {
            runtime->range.setNominal(runtime->fpsSet, runtime->fps);
            runtime->clock->join(runtime->range);
        }
        properties.resolvedPath = local.string();
        properties.resolvedMetadataPath = metadataPath.string();
        properties.sourceHash = hash;
        properties.resolvedWidth = runtime->outW;
        properties.resolvedHeight = runtime->outH;
        properties.resolvedType = static_cast<std::int32_t>(runtime->outType);
        properties.resolvedFps = runtime->fpsSet ? runtime->fps : static_cast<float>(runtime->listed.fps);
        properties.resolvedOnHost = true;
        runtime->vote.arm(runtime->clock, runtime->stopAtEnd && !runtime->loop);
        prepared = true;
    } catch(...) {
        releaseAfterStop();
        throw;
    }
}

void ReplayVideo::run() {
    auto& logger = pimpl->logger;
    if((!prepared || runtime == nullptr) && runOnHost()) buildStage1();
    if(rearmPipelineStop && runOnHost() && runtime != nullptr) {
        runtime->vote.arm(runtime->clock, runtime->stopAtEnd && !runtime->loop);
        rearmPipelineStop = false;
    }
    if(!prepared || runtime == nullptr) throw std::runtime_error("ReplayVideo source is not prepared");
    if(!runtime->onHost) throw std::runtime_error("ReplayVideo device execution is running on the device");
    rearmPipelineStop = true;  // A restart of the pipeline joins the stop vote again
    const replay::LoopClock::Run loopRun(*runtime->clock);
    if(!runtime->metadataWarning.empty() && logger) logger->warn("{}", runtime->metadataWarning);
    replay::PlaybackStream stream;
    stream.count = runtime->count;
    stream.loop = runtime->loop;
    stream.fps = runtime->fpsSet ? runtime->fps : 0.f;
    stream.nominal = runtime->range.nominal;
    stream.clock = runtime->clock;
    bool opened = runtime->usePredecoded;
    stream.next = [this, &opened](int index, int sent) -> std::optional<replay::PlaybackItem> {
        if(!opened) runtime->reader.open(runtime->listed);
        opened = true;
        checkCurrentSnap(runtime->snaps, index);
        std::shared_ptr<ImgFrame> frame;
        std::optional<replay::RecordedTime> timing;
        if(runtime->usePredecoded) {
#ifndef DEPTHAI_ENABLE_PROTOBUF
            throw std::runtime_error("ReplayVideo of .dai frames requires protobuf support");
#else
            char name[32];
            std::snprintf(name, sizeof(name), "frame_%08d.dai", index);
            frame = std::make_shared<ImgFrame>();
            frame->load(runtime->predecodedDir / name);
            timing = replay::RecordedTime::of(*frame);
#endif
        } else {
            auto pixels = runtime->reader.read(index);
            const auto metadata = index < static_cast<int>(runtime->metadata.size()) ? runtime->metadata[static_cast<std::size_t>(index)] : nullptr;
            frame = frameFromPixels(pixels, *runtime, metadata);
            timing = timingFrom(*pixels, metadata, runtime->listed.dai);
        }
        if(!runtime->recorded) timing.reset();
        if(!timing) {
            frame->setSequenceNum(sent);
            frame->setTimestampSystem(std::nullopt);
            frame->sourceFb = frame->fb;
            if(frame->transformation.getSize().first == 0)
                frame->transformation = ImgTransformation(static_cast<size_t>(runtime->outW), static_cast<size_t>(runtime->outH));
        }
        return replay::PlaybackItem{frame, timing};
    };
    replay::playToEnd(*this, out, stream, [this] { return mainLoop(); }, runtime->vote, runtime->stopAtEnd && !runtime->loop);
}

ReplayMetadataOnly::ReplayMetadataOnly() = default;

ReplayMetadataOnly::ReplayMetadataOnly(const std::shared_ptr<Device>& device)
    : DeviceNodeCRTP<DeviceNode, ReplayMetadataOnly, ReplayMetadataOnlyProperties>(device) {}

ReplayMetadataOnly::ReplayMetadataOnly(std::unique_ptr<Properties> props)
    : DeviceNodeCRTP<DeviceNode, ReplayMetadataOnly, ReplayMetadataOnlyProperties>(std::move(props)) {}

ReplayMetadataOnly::~ReplayMetadataOnly() {
    releaseAfterStop();
}

void ReplayMetadataOnly::releaseAfterStop() {
    if(runtime == nullptr) return;
    releaseRuntime(*runtime, pimpl->logger);
    rearmPipelineStop = false;
    prepared = false;
    runtime.reset();
}

void ReplayMetadataOnly::invalidatePrepare() {
    prepared = false;
    runtime.reset();
}

std::filesystem::path ReplayMetadataOnly::getReplayFile() const {
    return properties.sourcePath;
}
float ReplayMetadataOnly::getFps() const {
    return properties.fpsSet ? properties.fps : 0.f;
}
bool ReplayMetadataOnly::getLoop() const {
    return properties.loop;
}
ReplaySourceLocation ReplayMetadataOnly::getSourceLocation() const {
    return static_cast<ReplaySourceLocation>(properties.sourceLocation);
}
bool ReplayMetadataOnly::getPersistentUpload() const {
    return properties.persistentUpload;
}
std::string ReplayMetadataOnly::getArchiveEntry() const {
    return properties.archiveEntry;
}
bool ReplayMetadataOnly::getStopPipelineAtEnd() const {
    return properties.stopPipelineAtEnd;
}

ReplayMetadataOnly& ReplayMetadataOnly::setReplayFile(const std::filesystem::path& replayFile) {
    return setSource(replayFile, ReplaySourceLocation::HOST);
}
ReplayMetadataOnly& ReplayMetadataOnly::setFps(float fps) {
    properties.fps = fps;
    properties.fpsSet = true;
    return *this;
}
ReplayMetadataOnly& ReplayMetadataOnly::setLoop(bool loop) {
    properties.loop = loop;
    properties.loopSet = true;
    return *this;
}
ReplayMetadataOnly& ReplayMetadataOnly::setSource(const std::filesystem::path& path, ReplaySourceLocation location) {
    properties.sourcePath = path.string();
    properties.sourcePathSet = true;
    properties.sourceLocation = static_cast<std::int32_t>(location);
    properties.sourceLocationSet = true;
    return *this;
}
ReplayMetadataOnly& ReplayMetadataOnly::setRunOnHost(bool runOnHost) {
    properties.runOnHostMode = runOnHost ? 1 : 2;
    return *this;
}
ReplayMetadataOnly& ReplayMetadataOnly::setPersistentUpload(bool persistent) {
    properties.persistentUpload = persistent;
    properties.persistentUploadSet = true;
    return *this;
}
ReplayMetadataOnly& ReplayMetadataOnly::setArchiveEntry(const std::string& entry) {
    properties.archiveEntry = entry;
    properties.archiveEntrySet = true;
    return *this;
}
ReplayMetadataOnly& ReplayMetadataOnly::setStopPipelineAtEnd(bool stopPipeline) {
    properties.stopPipelineAtEnd = stopPipeline;
    properties.stopPipelineAtEndSet = true;
    return *this;
}

bool ReplayMetadataOnly::runOnHost() const {
    if(properties.runOnHostMode == 1) return true;
    if(properties.runOnHostMode == 2) return false;
    return !deviceIsRvc4(*this);
}

void ReplayMetadataOnly::buildStage1() {
    auto& logger = pimpl->logger;
    try {
        if(prepared) return;
        checkFps(properties.fps, properties.fpsSet, "ReplayMetadataOnly");
        const bool onHost = runOnHost();
        if(properties.runOnHostMode == 2 && !deviceIsRvc4(*this)) {
            throw std::runtime_error("ReplayMetadataOnly setRunOnHost(false) is not supported without an RVC4 device");
        }
        if(!properties.sourcePathSet || properties.sourcePath.empty()) throw std::runtime_error("ReplayMetadataOnly source is not set");
        const auto location = static_cast<ReplaySourceLocation>(properties.sourceLocation);
        const std::filesystem::path sourcePath(properties.sourcePath);
        if(location == ReplaySourceLocation::DEVICE) {
            if(onHost) throw std::runtime_error("ReplayMetadataOnly DEVICE source cannot run on the host");
            if(!sourcePath.is_absolute()) throw std::runtime_error("ReplayMetadataOnly device path must be absolute: " + sourcePath.string());
        }
        std::int32_t ignoredDecode = 0;
        applyEnv(properties.persistentUpload, properties.persistentUploadSet, ignoredDecode, true, "ReplayMetadataOnly");
        runtime = std::make_unique<ReplayRuntime>();
        runtime->nodeId = static_cast<std::uint64_t>(id < 0 ? 0 : id);
        runtime->clock = replay::LoopClock::of(parent.lock().get());
        runtime->token = runtime->clock->token();
        runtime->persistent = properties.persistentUpload;
        runtime->onHost = onHost;
        runtime->loop = properties.loop;
        runtime->stopAtEnd = properties.stopPipelineAtEnd;
        runtime->fpsSet = properties.fpsSet && properties.fps > 0.f && std::isfinite(properties.fps);
        runtime->fps = properties.fps;
        runtime->device = getDevice();
        if(!onHost && location == ReplaySourceLocation::DEVICE) {
            properties.resolvedPath = sourcePath.string();
            properties.resolvedOnHost = false;
            prepared = true;
            return;
        }
        if(!std::filesystem::exists(sourcePath)) throw std::runtime_error("ReplayMetadataOnly source is missing: " + sourcePath.string());
        if(onHost && getDevice() && getDevice()->getProtocol() == X_LINK_LOCAL_SHDMEM) replay::setReplayCacheStandalone(true);
        std::filesystem::path local = sourcePath;
        if(onHost && std::filesystem::is_directory(sourcePath)) {
            const auto hash = replay::sha1OfDirectory(sourcePath);
            replay::CacheSlotRequest request;
            request.key = hash;
            request.sourceHash = hash;
            request.kind = ReplayCacheKind::SOURCE;
            request.ownsFiles = false;
            request.externalPath = sourcePath;
            request.sizeBytes = 0;
            request.diskBytes = 0;
            acquireSlot(*runtime, logger, request, false);
            local = properties.archiveEntrySet ? replay::resolveArchiveEntry(sourcePath, properties.archiveEntry, true) : sourcePath;
        } else if(onHost) {
            if(replay::isArchiveName(sourcePath)) {
                const auto hash = replay::sha1OfFile(sourcePath);
                const auto root = extractArchiveToCache(*runtime, logger, sourcePath, hash);
                local = properties.archiveEntrySet ? replay::resolveArchiveEntry(root, properties.archiveEntry, true) : replay::selectReplayArchiveSource(root);
            } else {
                const auto hash = replay::sha1OfFile(sourcePath);
                replay::CacheSlotRequest request;
                request.key = hash;
                request.sourceHash = hash;
                request.kind = ReplayCacheKind::SOURCE;
                request.ownsFiles = false;
                request.externalPath = sourcePath;
                request.sizeBytes = 0;
                request.diskBytes = 0;
                acquireSlot(*runtime, logger, request, false);
            }
        } else {
            if(std::filesystem::is_directory(sourcePath)) {
                throw std::runtime_error("ReplayMetadataOnly directory source must be archived before device replay: " + sourcePath.string());
            }
            const auto hash = replay::sha1OfFile(sourcePath);
            properties.resolvedPath = uploadFile(*getDevice(), logger, sourcePath, hash);
            properties.sourceHash = hash;
            properties.resolvedOnHost = false;
            runtime->cacheKeys.push_back(hash);
            prepared = true;
            return;
        }
        if(std::filesystem::is_directory(local)) {
            if(!properties.archiveEntry.empty())
                local = replay::resolveArchiveEntry(local, properties.archiveEntry, true);
            else
                throw std::runtime_error("ReplayMetadataOnly source is not an mcap file: " + local.string());
        }
#ifndef DEPTHAI_ENABLE_PROTOBUF
        (void)local;
        throw std::runtime_error("ReplayMetadataOnly of .mcap recordings requires protobuf support");
#else
        const auto scan = replay::scanMcap(local, false, "ReplayMetadataOnly");
        runtime->mcapPath = local;
        runtime->count = scan.range.count;
        runtime->recorded = true;
        runtime->range = scan.range;
        runtime->range.setNominal(runtime->fpsSet, runtime->fps);
        runtime->clock->join(runtime->range);
        runtime->snaps.push_back(snapOf(local));
        properties.resolvedPath = local.string();
        properties.sourceHash = replay::sha1OfFile(std::filesystem::is_directory(sourcePath) ? local : sourcePath);
        properties.resolvedOnHost = true;
        runtime->vote.arm(runtime->clock, runtime->stopAtEnd && !runtime->loop);
        prepared = true;
#endif
    } catch(...) {
        releaseAfterStop();
        throw;
    }
}

void ReplayMetadataOnly::run() {
    if((!prepared || runtime == nullptr) && runOnHost()) buildStage1();
    if(rearmPipelineStop && runOnHost() && runtime != nullptr) {
        runtime->vote.arm(runtime->clock, runtime->stopAtEnd && !runtime->loop);
        rearmPipelineStop = false;
    }
    if(!prepared || runtime == nullptr || runtime->mcapPath.empty()) throw std::runtime_error("ReplayMetadataOnly source is not prepared");
    if(!runtime->onHost) throw std::runtime_error("ReplayMetadataOnly device execution is running on the device");
#ifndef DEPTHAI_ENABLE_PROTOBUF
    throw std::runtime_error("ReplayMetadataOnly of .mcap recordings requires protobuf support");
#else
    rearmPipelineStop = true;  // As in ReplayVideo::run()
    const replay::LoopClock::Run loopRun(*runtime->clock);
    utility::BytePlayer player;
    std::optional<std::int32_t> datatype;
    replay::PlaybackStream stream;
    stream.count = runtime->count;
    stream.loop = runtime->loop;
    stream.fps = runtime->fpsSet ? runtime->fps : 0.f;
    stream.nominal = runtime->range.nominal;
    stream.clock = runtime->clock;
    stream.rewind = [&player] { player.restart(); };
    stream.next = [&](int index, int) -> std::optional<replay::PlaybackItem> {
        if(!datatype) datatype = replay::datatypeFromSchema(player.init(runtime->mcapPath.string()));
        auto message = replay::nextRecordedBuffer(player, *datatype);
        if(message == nullptr) return std::nullopt;
        checkCurrentSnap(runtime->snaps, index);
        const auto recorded = replay::RecordedTime::of(*message);
        return replay::PlaybackItem{std::move(message), recorded};
    };
    replay::playToEnd(*this, out, stream, [this] { return mainLoop(); }, runtime->vote, runtime->stopAtEnd && !runtime->loop);
#endif
}

}  // namespace node
}  // namespace dai
