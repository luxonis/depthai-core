#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "depthai/pipeline/Node.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"

namespace dai {
class ThreadedNode;
namespace utility {
class BytePlayer;
}

namespace replay {

using PlaybackClock = std::chrono::steady_clock;

inline PlaybackClock::duration playbackPeriod(double fps) {
    if(!std::isfinite(fps) || fps <= 0) throw std::invalid_argument("Replay invalid fps");
    using Duration = PlaybackClock::duration;
    const long double ticks = static_cast<long double>(Duration::period::den) / Duration::period::num / fps;
    if(ticks >= static_cast<long double>(Duration::max().count())) return Duration::max();
    return Duration(std::max<Duration::rep>(1, static_cast<Duration::rep>(ticks)));
}

class PlaybackPacer {
   public:
    using Time = PlaybackClock::time_point;
    using Duration = PlaybackClock::duration;

    explicit PlaybackPacer(float fps = 0) {
        if(!std::isfinite(fps) || fps < 0) throw std::invalid_argument("Replay invalid fps");
        if(fps > 0) fixedInterval = playbackPeriod(fps);
    }

    template <typename Running>
    std::optional<Time> waitToSend(std::optional<Duration> recordedInterval, Running running, std::optional<Time> notBefore = std::nullopt) {
        return waitToSend(
            recordedInterval, running, [] { return PlaybackClock::now(); }, [](Duration delay) { std::this_thread::sleep_for(delay); }, notBefore);
    }

    template <typename Running, typename Now, typename Sleep>
    std::optional<Time> waitToSend(
        std::optional<Duration> recordedInterval, Running running, Now now, Sleep sleep, std::optional<Time> notBefore = std::nullopt) {
        const auto interval = fixedInterval.value_or(recordedInterval && *recordedInterval > Duration::zero() ? *recordedInterval : playbackPeriod(30));
        if(!haveOrigin) return now();
        scheduled = addBounded(scheduled, interval);
        if(notBefore.has_value() && *notBefore > dueAt()) scheduled = addBounded(scheduled, *notBefore - dueAt());
        const auto target = dueAt();
        while(running()) {
            const auto at = now();
            if(at >= target) return at;
            sleep(std::min(target - at, std::chrono::duration_cast<Duration>(std::chrono::milliseconds(50))));
        }
        return std::nullopt;
    }

    void sent(Time completed = PlaybackClock::now()) {
        if(haveOrigin) return;
        origin = completed;
        haveOrigin = true;
    }

   private:
    static Duration addBounded(Duration base, Duration span) {
        if(span <= Duration::zero()) return base;
        if(base > Duration::max() - span) return Duration::max();
        return base + span;
    }

    Time dueAt() const {
        if(origin > Time::max() - scheduled) return Time::max();
        return origin + scheduled;
    }

    std::optional<Duration> fixedInterval;
    bool haveOrigin = false;
    Duration scheduled{};
    Time origin{};
};

using PlaybackTime = PlaybackClock::time_point;
using PlaybackDuration = PlaybackClock::duration;

std::int32_t datatypeFromSchema(const std::string& schema);

std::shared_ptr<Buffer> nextRecordedBuffer(utility::BytePlayer& player, std::int32_t datatypeValue);

struct RecordedTime {
    std::int64_t sequence = 0;
    PlaybackTime timestamp{};
    PlaybackTime timestampDevice{};
    std::optional<std::chrono::system_clock::time_point> timestampSystem;

    static RecordedTime of(const Buffer& message);
};

struct RecordedRange {
    int count = 0;
    std::int64_t seqFirst = 0;
    std::int64_t seqLast = 0;
    PlaybackTime deviceFirst{};
    PlaybackTime deviceLast{};
    PlaybackDuration nominal{};

    void add(const Buffer& message, const char* owner);
    void setNominal(bool fpsSet, float fps);
    PlaybackDuration span() const;
    std::int64_t seqStride() const;
};

struct McapScan {
    RecordedRange range;
    DatatypeEnum datatype = DatatypeEnum::Buffer;
    std::vector<std::shared_ptr<ImgFrame>> frames;  // Only with imgFramesOnly
};

McapScan scanMcap(const std::filesystem::path& path, bool imgFramesOnly, const char* owner);

std::vector<std::shared_ptr<ImgFrame>> alignMetadata(const std::vector<std::shared_ptr<ImgFrame>>& messages,
                                                     int frameCount,
                                                     const std::vector<std::int64_t>& frameSequences);

class LoopClock {
   public:
    struct Shift {
        std::int64_t pass = 0;
        PlaybackDuration span{};
        std::int64_t seqStride = 1;
    };

    static std::shared_ptr<LoopClock> of(const void* pipeline);

    std::uint64_t token() const {
        return id;
    }
    void join(const RecordedRange& range);
    Shift shift(std::int64_t playedPass) const;
    std::optional<PlaybackTime> notBefore(std::int64_t playedPass) const;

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

class StopVote {
   public:
    void arm(const std::shared_ptr<LoopClock>& clock, bool stopAtEnd);
    void abandon();
    bool finish(bool natural, bool stopAtEnd);
    ~StopVote() {
        abandon();
    }

   private:
    std::shared_ptr<LoopClock> clock;
    bool joined = false;
};

void applyRecorded(Buffer& message, const RecordedTime& recorded, const LoopClock::Shift& shift);

std::optional<PlaybackDuration> pacedInterval(std::optional<PlaybackDuration> recorded, PlaybackDuration nominal);

std::int64_t playedPass(int sent, int count);

struct PlaybackItem {
    std::shared_ptr<Buffer> message;
    std::optional<RecordedTime> recorded;
};

struct PlaybackStream {
    int count = 0;  // Messages in one pass; 0 while the source does not know it
    bool loop = true;
    float fps = 0.f;  // 0: recorded timing
    PlaybackDuration nominal{};
    std::shared_ptr<LoopClock> clock;
    std::function<std::optional<PlaybackItem>(int index, int sent)> next;
    std::function<void()> rewind;
    std::function<void(int sent)> ended;
};

bool play(ThreadedNode& node, Node::Output& out, PlaybackStream& stream, const std::function<bool()>& alive);

void playToEnd(ThreadedNode& node, Node::Output& out, PlaybackStream& stream, const std::function<bool()>& alive, StopVote& vote, bool stopAtEnd);

}  // namespace replay
}  // namespace dai
