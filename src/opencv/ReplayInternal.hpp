#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/utility/ReplayCache.hpp"
#include "utility/ReplayArchive.hpp"
#include "utility/ReplayCacheIndex.hpp"

namespace dai {
namespace replay {

constexpr std::uint64_t kDefaultCacheLimit = 32ull << 30;
constexpr std::uint64_t kUploadChunk = 1ull << 20;

struct CacheSlotRequest {
    std::string key;
    ReplayCacheKind kind = ReplayCacheKind::SOURCE;
    std::string sourceHash;
    std::uint64_t sizeBytes = 0;
    std::uint64_t diskBytes = 0;
    bool ownsFiles = false;
    std::filesystem::path externalPath;
};

struct CacheSlot {
    bool hit = false;
    std::filesystem::path path;
    std::vector<std::string> logs;
};

std::filesystem::path hostCacheDirectory(bool standalone);
void setReplayCacheStandalone(bool standalone);

CacheSlot beginCacheEntry(std::uint64_t nodeId, std::uint64_t pipelineToken, bool persistent, const CacheSlotRequest& request);
void commitCacheEntry(std::uint64_t nodeId, std::uint64_t pipelineToken, bool persistent, const CacheSlotRequest& request);
void abortCacheEntry(const std::string& key);
void releaseReplayNode(std::uint64_t nodeId, std::uint64_t pipelineToken);

ReplayCacheInfo readHostCacheInfo();
void writeHostCacheLimit(std::uint64_t bytes);
void clearHostCache();

struct ListedFrame {
    std::filesystem::path path;
    std::int64_t sequence = 0;
};

struct ListedSource {
    enum class Kind { VIDEO, FRAMES, MCAP };
    Kind kind = Kind::VIDEO;
    std::filesystem::path path;
    std::string stream;
    std::vector<ListedFrame> frames;
    std::filesystem::path autoMetadata;
    bool dai = false;
    bool mjpegDai = false;
    bool jpegOrPng = false;
    int width = 0;
    int height = 0;
    ImgFrame::Type sourceType = ImgFrame::Type::YUV420p;
    bool passthrough = false;
    double fps = 0;
    int frameCount = 0;
    std::string codec;
    std::uint64_t bytes = 0;
};

ListedSource inspectReplaySource(const std::filesystem::path& path);
/// The frames of a recording folder (<stream>_<n>.dai, .jpg or .png), sorted by number.
ListedSource listFrameDirectory(const std::filesystem::path& directory);
/// One .dai frame: an ImgFrame, or an MJPEG EncodedFrame decoded to BGR888i or GRAY8.
std::shared_ptr<ImgFrame> readDai(const std::filesystem::path& path);
/// Throws when the payload of a replay output type is smaller than its stride and plane offsets need. name, when set,
/// ends the message.
void checkPlaneLayout(const ImgFrame& frame, const std::string& name = {});
std::filesystem::path resolveArchiveEntry(const std::filesystem::path& root, const std::string& entry, bool metadataOnly);

std::shared_ptr<ImgFrame> probeDaiHeader(const std::filesystem::path& path);

class FrameReader {
   public:
    FrameReader();
    ~FrameReader();
    FrameReader(FrameReader&&) noexcept;
    FrameReader& operator=(FrameReader&&) noexcept;
    void open(const ListedSource& source);
    int count() const;
    std::shared_ptr<ImgFrame> read(int index);

   private:
    struct State;
    std::unique_ptr<State> state;
};

std::shared_ptr<ImgFrame> convertPixels(const std::shared_ptr<ImgFrame>& frame, ImgFrame::Type outType, int outW, int outH);

bool isReplayOutType(ImgFrame::Type type);
std::string frameTypeName(ImgFrame::Type type);

std::tuple<int, int, double> probeMediaSize(const std::filesystem::path& path);

std::uint64_t storedDaiBytes(const ImgFrame& frame);

}  // namespace replay
}  // namespace dai
