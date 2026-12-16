#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "depthai/pipeline/Node.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "utility/ReplayPacing.hpp"

namespace dai {
class ThreadedNode;
namespace utility {
class BytePlayer;
}

// Playback of recorded messages, shared by the replay nodes of the host and of the RVC4 firmware.
namespace replay {

using PlaybackTime = PlaybackClock::time_point;
using PlaybackDuration = PlaybackClock::duration;

std::int32_t datatypeFromSchema(const std::string& schema);

/// The next message of an .mcap recording, or nullptr at the end.
std::shared_ptr<Buffer> nextRecordedBuffer(utility::BytePlayer& player, std::int32_t datatypeValue);

/// The recorded time fields of one message: the Buffer fields that a loop pass shifts.
struct RecordedTime {
    std::int64_t sequence = 0;
    PlaybackTime timestamp{};
    PlaybackTime timestampDevice{};
    std::optional<std::chrono::system_clock::time_point> timestampSystem;

    static RecordedTime of(const Buffer& message);
};

/// The first and last recorded message of one stream, and its playback period.
struct RecordedRange {
    int count = 0;
    std::int64_t seqFirst = 0;
    std::int64_t seqLast = 0;
    PlaybackTime deviceFirst{};
    PlaybackTime deviceLast{};
    PlaybackDuration nominal{};

    /// Adds the next message. Throws "<owner> sequence numbers decrease" or "<owner> timestamps decrease"; equal values
    /// are accepted (some IMU firmware sends sequence number 0 on every packet).
    void add(const Buffer& message, const char* owner);
    /// nominal = 1/fps when fps is set, else the mean recorded interval, else 1/30 s.
    void setNominal(bool fpsSet, float fps);
    /// The length of one pass: the recorded span plus one period.
    PlaybackDuration span() const;
    std::int64_t seqStride() const;
};

/// All messages of an .mcap file, checked for order.
struct McapScan {
    RecordedRange range;
    DatatypeEnum datatype = DatatypeEnum::Buffer;
    std::vector<std::shared_ptr<ImgFrame>> frames;  // Only with imgFramesOnly
};

McapScan scanMcap(const std::filesystem::path& path, bool imgFramesOnly, const char* owner);

/// The metadata message of each of frameCount frames: by the sequence numbers of the frame files when they all match,
/// by index when the messages are numbered 0..n-1, else in file order. More messages than frames are accepted; fewer
/// throw.
std::vector<std::shared_ptr<ImgFrame>> alignMetadata(const std::vector<std::shared_ptr<ImgFrame>>& messages,
                                                     int frameCount,
                                                     const std::vector<std::int64_t>& frameSequences);

/// The loop clock of the replay nodes of one pipeline. Looping streams start each pass together, so the streams of one
/// recording stay in step; a pass is as long as the longest stream. It also counts the stop-at-end votes.
class LoopClock {
   public:
    struct Shift {
        std::int64_t pass = 0;
        PlaybackDuration span{};
        std::int64_t seqStride = 1;
    };

    /// The clock of a pipeline; it lives while a node holds it.
    static std::shared_ptr<LoopClock> of(const void* pipeline);

    /// Unique for each pipeline instance (host cache holds use it).
    std::uint64_t token() const {
        return id;
    }
    void join(const RecordedRange& range);
    Shift shift(std::int64_t playedPass) const;
    std::optional<PlaybackTime> notBefore(std::int64_t playedPass) const;

    /// A running stream. The first one starts the clock; a run after all have left starts it again.
    class Run {
       public:
        explicit Run(LoopClock& clock);
        ~Run();
        Run(const Run&) = delete;
        Run& operator=(const Run&) = delete;

       private:
        LoopClock& clock;
    };

   private:
    friend class StopVote;
    explicit LoopClock(std::uint64_t id) : id(id) {}

    const std::uint64_t id;
    mutable std::mutex mutex;
    PlaybackDuration maxSpan{};
    std::int64_t maxSeqStride = 0;
    int runners = 0;
    bool started = false;
    PlaybackTime startedAt{};
    int stopPending = 0;
};

/// The vote of one stream to stop the pipeline at its end. The pipeline stops when the last stop-at-end stream ends.
class StopVote {
   public:
    /// Joins the count once, when the stream stops the pipeline at its end (stopAtEnd and no loop).
    void arm(const std::shared_ptr<LoopClock>& clock, bool stopAtEnd);
    void abandon();
    /// Leaves the count. True when the end was natural and no other stream still has to end.
    bool finish(bool natural, bool stopAtEnd);
    ~StopVote() {
        abandon();
    }

   private:
    std::shared_ptr<LoopClock> clock;
    bool joined = false;
};

/// Sets the recorded time of the message, shifted by the loop passes; RGBD children move with it.
void applyRecorded(Buffer& message, const RecordedTime& recorded, const LoopClock::Shift& shift);

/// The recorded interval to wait, at most twice the period: a gap in the recording does not stall playback.
std::optional<PlaybackDuration> pacedInterval(std::optional<PlaybackDuration> recorded, PlaybackDuration nominal);

std::int64_t playedPass(int sent, int count);

/// One message to send. Without a recorded time it is sent with the send time.
struct PlaybackItem {
    std::shared_ptr<Buffer> message;
    std::optional<RecordedTime> recorded;
};

/// One replay stream for play().
struct PlaybackStream {
    int count = 0;  // Messages in one pass; 0 while the source does not know it
    bool loop = true;
    float fps = 0.f;  // 0: recorded timing
    PlaybackDuration nominal{};
    std::shared_ptr<LoopClock> clock;
    /// The message at index; sent is the count of messages sent so far. Empty when the source ended this pass early
    /// (or stopped).
    std::function<std::optional<PlaybackItem>(int index, int sent)> next;
    /// Called before index 0 of each later pass. Optional.
    std::function<void()> rewind;
    /// Called when next() ended a pass early, with the count sent so far. It may set count and nominal, or throw.
    /// Optional.
    std::function<void(int sent)> ended;
};

/// Sends the stream on out, paced by the recorded timing or fps, until it ends or alive() is false. Returns true when
/// the stream ended naturally.
bool play(ThreadedNode& node, Node::Output& out, PlaybackStream& stream, const std::function<bool()>& alive);

/// play(), then the end of the run: leaves the stop vote, logs "Replay finished" after a natural end, and stops the
/// pipeline when this was the last stop-at-end stream. An exception (for example a closed output queue) also ends the
/// stream: it leaves the vote, or the pipeline never stops when the other stop-at-end streams end, and is rethrown.
/// stopAtEnd: the stream stops the pipeline at its end (stopPipelineAtEnd and no loop).
void playToEnd(ThreadedNode& node, Node::Output& out, PlaybackStream& stream, const std::function<bool()>& alive, StopVote& vote, bool stopAtEnd);

}  // namespace replay
}  // namespace dai
