#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "depthai/pipeline/Node.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"
#include "depthai/pipeline/datatype/RecordControl.hpp"
#include "depthai/pipeline/datatype/RecordStatus.hpp"
#include "depthai/utility/RecordReplay.hpp"

namespace dai {
class ThreadedNode;
namespace utility {
class VideoRecorder;
class ByteRecorder;
}  // namespace utility

namespace record {

struct HeldFrame {
    std::shared_ptr<Buffer> message;
    std::chrono::steady_clock::time_point received;
    std::uint64_t bytes = 0;
};

class Platform {
   public:
    virtual ~Platform();
    virtual std::shared_ptr<Buffer> keep(const std::shared_ptr<Buffer>& frame) {
        return frame;
    }
    virtual std::shared_ptr<void> access(const Buffer&) {
        return nullptr;
    }
    virtual void check(const Buffer&) {}
    virtual double fps() = 0;
    virtual void claim(const std::vector<std::filesystem::path>&) {}
    virtual void manualStart() {}
    virtual void publish(const std::shared_ptr<RecordStatus>& status) = 0;
    virtual std::string failure(const std::string& reason, int savedErrno, bool videoOpened, bool mp4Ok) = 0;
    virtual void failed() {}
};

struct SessionConfig {
    RecordFormat format = RecordFormat::VIDEO;
    std::filesystem::path directory;  // The recording folder
    std::string stream;
    bool legacy = false;  // setRecordVideoFile / setRecordMetadataFile: these two files, no folder
    std::filesystem::path legacyVideo;
    std::filesystem::path legacyMetadata;
    bool markers = false;  // The .dai_closed_<stream> marker while a segment is open (host recordings)
    bool fpsExplicit = false;
    bool measureFps = false;  // Without an explicit fps, a VIDEO segment holds its first frames to measure the rate
    RecordConfig::CompressionLevel compression = RecordConfig::CompressionLevel::DEFAULT;
    bool waitForTrigger = false;
    std::int32_t preTriggerFrames = 60;
    std::uint64_t maxPreTriggerBytes = 268435456ull;
    std::chrono::milliseconds idleSleep{20};
};

class Session {
   public:
    Session(ThreadedNode& node, Node::Input& input, Node::Input& control, std::atomic<std::uint64_t>& drops, Platform& platform, SessionConfig config);
    ~Session();
    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;

    void run();
    void onPipelineStop();

   private:
    enum class FrameKind { NONE, IMAGE, ENCODED };
    enum class Phase { IDLE, RECORDING };

    std::filesystem::path recordingDirectory() const;
    void publish(RecordStatus::State state, const std::string& error, bool idleValues, std::chrono::steady_clock::time_point when);
    void addSkipped(std::uint64_t extra);
    void warnDrops();
    [[noreturn]] void fail(const std::string& text);
    void writeMarker(const std::string& contents);
    void removeMarker();
    void removeEmptyRecordingTree();
    bool closeFilesQuiet(std::string* failure = nullptr);
    void ensureSpace(const std::filesystem::path& directory, std::uint64_t bytes);
    void noteSkip(std::int64_t sequence);
    void noteRate(std::uint64_t bytes);
    void accept(const std::shared_ptr<Buffer>& message);
    void checkVideoShape(const std::shared_ptr<Buffer>& message);
    void openWriters(const std::shared_ptr<Buffer>& message);
    bool writeVideo(const std::shared_ptr<Buffer>& message);
    void writeRaw(const std::shared_ptr<Buffer>& message);
    double containerFps();
    bool needsMeasuredFps() const;
    unsigned fpsFromHold();
    void accountLeadingDrops();
    bool writeFrame(const HeldFrame& held);
    void dropOldestIdle();
    void pushIdle(const HeldFrame& held);
    bool isAvc(const std::shared_ptr<Buffer>& message) const;
    bool isIdrFrame(const std::shared_ptr<Buffer>& message);
    void rememberH264(const std::shared_ptr<Buffer>& message);
    void dropUntilKeyframe(const HeldFrame& held);
    void moveIncoming();
    void handoffIncoming();
    bool sizeReached() const;
    void dropUndecodablePretrigger();
    bool pastDuration(std::chrono::steady_clock::time_point received) const;
    void beginSegment(std::int32_t maxFrames, std::int32_t maxDurationMs, std::int32_t maxSizeKb, bool manual);
    void flushMeasuredHold();
    void closeSegment();
    void moveRestToIdle();
    void writeOne();
    void pullIncoming();
    void apply(const std::shared_ptr<RecordControl>& control);
    void flushPending();
    void drainControls();
    void noteFrame(const std::shared_ptr<Buffer>& message, std::chrono::steady_clock::time_point received);

    ThreadedNode& node;
    Node::Input& input;
    Node::Input& control;
    std::atomic<std::uint64_t>& inputDrops;
    Platform& platform;
    const SessionConfig config;

    Phase phase = Phase::IDLE;
    bool fatal = false;
    bool stopRequested = false;
    bool preTriggerChecked = false;
    bool preFullWarned = false;
    bool warnedH264 = false;
    bool warnedH265 = false;
    bool filesOpen = false;
    bool videoOpened = false;
    FrameKind kind = FrameKind::NONE;
    std::int32_t segmentIndex = -1;
    std::int32_t lastClosedSegment = -1;
    std::int32_t statusSequence = 0;
    std::int32_t maxFramesLimit = -1;
    std::int32_t maxDurationLimit = -1;
    std::int32_t maxSizeKbLimit = -1;
    std::uint64_t segmentBytes = 0;
    std::int32_t framesInSegment = 0;
    std::int32_t skipped = 0;
    std::int64_t firstSeq = -1;
    std::int64_t lastSeq = -1;
    bool haveLast = false;
    bool rateWarned = false;
    std::uint32_t videoWidth = 0;
    std::uint32_t videoHeight = 0;
    int videoProfile = -1;
    bool videoShapeSet = false;
    std::size_t pretriggerRemaining = 0;
    std::uint64_t preBytes = 0;
    std::deque<HeldFrame> pretrigger;
    std::deque<HeldFrame> pending;
    std::deque<HeldFrame> incoming;
    std::chrono::steady_clock::time_point segmentStart{};
    std::unique_ptr<utility::VideoRecorder> video;
    std::unique_ptr<utility::ByteRecorder> metadata;
    bool waitingForIdr = false;  // H.264 starts on an IDR. Frames before it are not written.
    std::vector<std::uint8_t> h264Sps;
    std::vector<std::uint8_t> h264Pps;
    bool measuredReady = false;
    unsigned measuredFps = 0;
    std::deque<HeldFrame> measuredHold;
    std::uint64_t leadingDrops = 0;
    std::uint64_t idrDrops = 0;
    std::uint64_t explicitDrops = 0;
    bool leadingTaken = false;
    bool dropWarned = false;
};

}  // namespace record
}  // namespace dai
