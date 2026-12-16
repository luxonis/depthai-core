#include "utility/ReplayPlayback.hpp"

#include <algorithm>
#include <atomic>
#include <map>
#include <stdexcept>

#include "depthai/pipeline/ThreadedNode.hpp"
#include "depthai/pipeline/datatype/RGBDData.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/RecordReplayImpl.hpp"

#ifdef DEPTHAI_ENABLE_PROTOBUF
    #include "depthai/pipeline/datatype/EncodedFrame.hpp"
    #include "depthai/pipeline/datatype/IMUData.hpp"
    #include "depthai/pipeline/datatype/ImgAnnotations.hpp"
    #include "depthai/pipeline/datatype/ImgDetections.hpp"
    #include "depthai/pipeline/datatype/NNData.hpp"
    #include "depthai/pipeline/datatype/PointCloudData.hpp"
    #include "depthai/pipeline/datatype/SegmentationMask.hpp"
    #include "depthai/pipeline/datatype/SpatialImgDetections.hpp"
    #include "depthai/schemas/EncodedFrame.pb.h"
    #include "depthai/schemas/IMUData.pb.h"
    #include "depthai/schemas/ImageAnnotations.pb.h"
    #include "depthai/schemas/ImgDetections.pb.h"
    #include "depthai/schemas/ImgFrame.pb.h"
    #include "depthai/schemas/NNData.pb.h"
    #include "depthai/schemas/PointCloudData.pb.h"
    #include "depthai/schemas/RGBDData.pb.h"
    #include "depthai/schemas/SegmentationMask.pb.h"
    #include "depthai/schemas/SpatialImgDetections.pb.h"
    #include "utility/ProtoSerialize.hpp"
#endif

namespace dai {
namespace replay {
namespace {

#ifdef DEPTHAI_ENABLE_PROTOBUF
template <typename Message, typename Proto>
std::shared_ptr<Buffer> readNext(utility::BytePlayer& player) {
    auto proto = player.next<Proto>();
    if(!proto.has_value()) return nullptr;
    auto message = std::make_shared<Message>();
    utility::setProtoMessage(*message, &proto.value(), false);
    return message;
}

using Reader = std::shared_ptr<Buffer> (*)(utility::BytePlayer&);

Reader readerFor(DatatypeEnum datatype) {
    static const std::map<DatatypeEnum, Reader> readers{
        {DatatypeEnum::ImgFrame, &readNext<ImgFrame, proto::img_frame::ImgFrame>},
        {DatatypeEnum::EncodedFrame, &readNext<EncodedFrame, proto::encoded_frame::EncodedFrame>},
        {DatatypeEnum::NNData, &readNext<NNData, proto::nn_data::NNData>},
        {DatatypeEnum::IMUData, &readNext<IMUData, proto::imu_data::IMUData>},
        {DatatypeEnum::PointCloudData, &readNext<PointCloudData, proto::point_cloud_data::PointCloudData>},
        {DatatypeEnum::ImgAnnotations, &readNext<ImgAnnotations, proto::image_annotations::ImageAnnotations>},
        {DatatypeEnum::ImgDetections, &readNext<ImgDetections, proto::img_detections::ImgDetections>},
        {DatatypeEnum::SpatialImgDetections, &readNext<SpatialImgDetections, proto::spatial_img_detections::SpatialImgDetections>},
        {DatatypeEnum::SegmentationMask, &readNext<SegmentationMask, proto::segmentation_mask::SegmentationMask>},
        {DatatypeEnum::RGBDData, &readNext<RGBDData, proto::rgbd_data::RGBDData>},
    };
    const auto found = readers.find(datatype);
    if(found == readers.end()) throw std::runtime_error("Cannot replay message type: " + std::to_string(static_cast<int>(datatype)));
    return found->second;
}
#endif

void shiftChildren(Buffer& message, std::int64_t sequenceOffset, PlaybackDuration timestampOffset, PlaybackDuration deviceOffset) {
    auto* rgbd = dynamic_cast<RGBDData*>(&message);
    if(rgbd == nullptr) return;
    const auto shift = [&](const std::optional<RGBDData::FrameVariant>& frame) {
        if(!frame.has_value()) return;
        std::visit(
            [&](const auto& typedFrame) {
                if(typedFrame == nullptr) return;
                typedFrame->setSequenceNum(typedFrame->getSequenceNum() + sequenceOffset);
                typedFrame->setTimestamp(typedFrame->getTimestamp() + timestampOffset);
                typedFrame->setTimestampDevice(typedFrame->getTimestampDevice() + deviceOffset);
                if(typedFrame->getTimestampSystem().has_value()) {
                    typedFrame->setTimestampSystem(*typedFrame->getTimestampSystem()
                                                   + std::chrono::duration_cast<std::chrono::system_clock::duration>(deviceOffset));
                }
            },
            frame.value());
    };
    shift(rgbd->getRGBFrame());
    shift(rgbd->getDepthFrame());
}

}  // namespace

std::int32_t datatypeFromSchema(const std::string& schema) {
#ifdef DEPTHAI_ENABLE_PROTOBUF
    const auto datatype = utility::schemaNameToDatatype(schema);
    if(!utility::deserializationSupported(datatype)) throw std::runtime_error("Cannot replay message type: " + schema);
    return static_cast<std::int32_t>(datatype);
#else
    (void)schema;
    throw std::runtime_error("Reading a recorded protobuf schema requires protobuf support");
#endif
}

std::shared_ptr<Buffer> nextRecordedBuffer(utility::BytePlayer& player, std::int32_t datatypeValue) {
#ifdef DEPTHAI_ENABLE_PROTOBUF
    return readerFor(static_cast<DatatypeEnum>(datatypeValue))(player);
#else
    (void)player;
    (void)datatypeValue;
    throw std::runtime_error("Reading a recorded protobuf message requires protobuf support");
#endif
}

RecordedTime RecordedTime::of(const Buffer& message) {
    RecordedTime time;
    time.sequence = message.getSequenceNum();
    time.timestamp = message.getTimestamp();
    time.timestampDevice = message.getTimestampDevice();
    time.timestampSystem = message.getTimestampSystem();
    return time;
}

void RecordedRange::add(const Buffer& message, const char* owner) {
    const auto sequence = message.getSequenceNum();
    const auto device = message.getTimestampDevice();
    if(count == 0) {
        seqFirst = sequence;
        deviceFirst = device;
    } else {
        if(sequence < seqLast) {
            throw std::runtime_error(std::string(owner) + " sequence numbers decrease: " + std::to_string(seqLast) + " then " + std::to_string(sequence));
        }
        if(device < deviceLast) throw std::runtime_error(std::string(owner) + " timestamps decrease");
    }
    seqLast = sequence;
    deviceLast = device;
    count++;
}

void RecordedRange::setNominal(bool fpsSet, float fps) {
    if(fpsSet && fps > 0.f) {
        nominal = playbackPeriod(fps);
        return;
    }
    if(count >= 2) {
        const auto mean = (deviceLast - deviceFirst) / (count - 1);
        if(mean.count() > 0) {
            nominal = mean;
            return;
        }
    }
    nominal = playbackPeriod(30.0);
}

PlaybackDuration RecordedRange::span() const {
    if(count < 2) return nominal;
    return (deviceLast - deviceFirst) + nominal;
}

std::int64_t RecordedRange::seqStride() const {
    return std::max<std::int64_t>(seqLast - seqFirst + 1, 1);
}

McapScan scanMcap(const std::filesystem::path& path, bool imgFramesOnly, const char* owner) {
#ifdef DEPTHAI_ENABLE_PROTOBUF
    if(!std::filesystem::exists(path)) throw std::runtime_error(std::string(owner) + " metadata file is missing: " + path.string());
    utility::BytePlayer player;
    const auto schema = player.init(path.string());
    const auto datatype = utility::schemaNameToDatatype(schema);
    if(!utility::deserializationSupported(datatype)) throw std::runtime_error(std::string(owner) + " metadata type is not supported: " + schema);
    if(imgFramesOnly && datatype != DatatypeEnum::ImgFrame) throw std::runtime_error(std::string(owner) + " metadata type is not ImgFrame: " + schema);
    McapScan scan;
    scan.datatype = datatype;
    while(auto message = nextRecordedBuffer(player, static_cast<std::int32_t>(datatype))) {
        scan.range.add(*message, owner);
        if(imgFramesOnly) scan.frames.push_back(std::dynamic_pointer_cast<ImgFrame>(message));
    }
    if(scan.range.count == 0) throw std::runtime_error(std::string(owner) + " metadata file is empty: " + path.string());
    return scan;
#else
    (void)path;
    (void)imgFramesOnly;
    throw std::runtime_error(std::string(owner) + " of .mcap metadata requires protobuf support");
#endif
}

std::vector<std::shared_ptr<ImgFrame>> alignMetadata(const std::vector<std::shared_ptr<ImgFrame>>& messages,
                                                     int frameCount,
                                                     const std::vector<std::int64_t>& frameSequences) {
    const int count = static_cast<int>(messages.size());
    if(count < frameCount) {
        throw std::runtime_error("ReplayVideo metadata count " + std::to_string(count) + " does not match frame count " + std::to_string(frameCount));
    }
    std::map<std::int64_t, int> bySequence;
    bool unique = true;
    bool anyNonZero = false;
    for(int index = 0; index < count; index++) {
        const auto sequence = messages[static_cast<std::size_t>(index)]->getSequenceNum();
        if(sequence != 0) anyNonZero = true;
        if(!bySequence.emplace(sequence, index).second) unique = false;
    }
    const auto allPresent = [&](const std::vector<std::int64_t>& sequences) {
        return std::all_of(sequences.begin(), sequences.end(), [&](std::int64_t sequence) { return bySequence.count(sequence) != 0; });
    };
    std::vector<std::int64_t> wanted;
    if(!frameSequences.empty() && static_cast<int>(frameSequences.size()) == frameCount && allPresent(frameSequences)) {
        wanted = frameSequences;
    } else if(frameSequences.empty() && unique && anyNonZero) {
        std::vector<std::int64_t> indexes(static_cast<std::size_t>(std::max(frameCount, 0)));
        for(int index = 0; index < frameCount; index++) indexes[static_cast<std::size_t>(index)] = index;
        if(allPresent(indexes)) wanted = std::move(indexes);
    }
    std::vector<std::shared_ptr<ImgFrame>> aligned;
    aligned.reserve(static_cast<std::size_t>(std::max(frameCount, 0)));
    if(!wanted.empty()) {
        for(const auto sequence : wanted) aligned.push_back(messages[static_cast<std::size_t>(bySequence.at(sequence))]);
    } else {
        for(int index = 0; index < frameCount; index++) aligned.push_back(messages[static_cast<std::size_t>(index)]);
    }
    return aligned;
}

std::shared_ptr<LoopClock> LoopClock::of(const void* pipeline) {
    static std::mutex mutex;
    static std::map<const void*, std::weak_ptr<LoopClock>> clocks;
    static std::uint64_t nextId = 1;
    std::lock_guard<std::mutex> lock(mutex);
    for(auto sweep = clocks.begin(); sweep != clocks.end();) {
        if(sweep->second.expired())
            sweep = clocks.erase(sweep);
        else
            ++sweep;
    }
    if(const auto found = clocks.find(pipeline); found != clocks.end()) {
        if(auto existing = found->second.lock()) return existing;
    }
    std::shared_ptr<LoopClock> created(new LoopClock(nextId++));
    clocks[pipeline] = created;
    return created;
}

void LoopClock::join(const RecordedRange& range) {
    std::lock_guard<std::mutex> lock(mutex);
    maxSeqStride = std::max(maxSeqStride, range.seqStride());
    if(range.count > 0) maxSpan = std::max(maxSpan, range.span());
}

LoopClock::Shift LoopClock::shift(std::int64_t playedPass) const {
    std::lock_guard<std::mutex> lock(mutex);
    Shift result;
    result.span = maxSpan;
    result.seqStride = std::max<std::int64_t>(maxSeqStride, 1);
    if(!started || maxSpan <= PlaybackDuration::zero()) return result;
    const auto elapsed = PlaybackClock::now() - startedAt;
    if(elapsed <= PlaybackDuration::zero()) return result;
    result.pass = std::min(static_cast<std::int64_t>(elapsed / maxSpan), std::max<std::int64_t>(playedPass, 0));
    return result;
}

std::optional<PlaybackTime> LoopClock::notBefore(std::int64_t playedPass) const {
    if(playedPass <= 0) return std::nullopt;
    std::lock_guard<std::mutex> lock(mutex);
    if(!started || maxSpan <= PlaybackDuration::zero()) return std::nullopt;
    const auto elapsed = PlaybackClock::now() - startedAt;
    if(elapsed > PlaybackDuration::zero() && static_cast<std::int64_t>(elapsed / maxSpan) >= playedPass) return std::nullopt;
    return startedAt + maxSpan * playedPass;
}

LoopClock::Run::Run(LoopClock& clock) : clock(clock) {
    std::lock_guard<std::mutex> lock(clock.mutex);
    if(clock.runners == 0) {
        clock.startedAt = PlaybackClock::now();
        clock.started = true;
    }
    clock.runners++;
}

LoopClock::Run::~Run() {
    std::lock_guard<std::mutex> lock(clock.mutex);
    if(clock.runners > 0) clock.runners--;
}

void StopVote::arm(const std::shared_ptr<LoopClock>& loopClock, bool stopAtEnd) {
    if(joined || !stopAtEnd || !loopClock) return;
    clock = loopClock;
    std::lock_guard<std::mutex> lock(clock->mutex);
    ++clock->stopPending;
    joined = true;
}

void StopVote::abandon() {
    if(!joined) return;
    joined = false;
    std::lock_guard<std::mutex> lock(clock->mutex);
    if(clock->stopPending > 0) --clock->stopPending;
}

bool StopVote::finish(bool natural, bool stopAtEnd) {
    if(!joined) return natural && stopAtEnd;
    joined = false;
    std::lock_guard<std::mutex> lock(clock->mutex);
    if(clock->stopPending > 0) --clock->stopPending;
    return natural && clock->stopPending == 0;
}

void applyRecorded(Buffer& message, const RecordedTime& recorded, const LoopClock::Shift& shift) {
    const auto amount = shift.span * shift.pass;
    const auto originalSequence = message.getSequenceNum();
    const auto originalTimestamp = message.getTimestamp();
    const auto originalDevice = message.getTimestampDevice();
    message.setSequenceNum(recorded.sequence + shift.seqStride * shift.pass);
    message.setTimestamp(recorded.timestamp + amount);
    message.setTimestampDevice(recorded.timestampDevice + amount);
    if(recorded.timestampSystem.has_value()) {
        message.setTimestampSystem(*recorded.timestampSystem + std::chrono::duration_cast<std::chrono::system_clock::duration>(amount));
    } else {
        message.setTimestampSystem(std::nullopt);
    }
    shiftChildren(
        message, message.getSequenceNum() - originalSequence, message.getTimestamp() - originalTimestamp, message.getTimestampDevice() - originalDevice);
}

std::optional<PlaybackDuration> pacedInterval(std::optional<PlaybackDuration> recorded, PlaybackDuration nominal) {
    if(recorded.has_value() && *recorded > nominal && *recorded - nominal > nominal) return nominal;
    return recorded;
}

std::int64_t playedPass(int sent, int count) {
    if(count <= 0 || sent <= 0) return 0;
    return static_cast<std::int64_t>(sent) / count;
}

bool play(ThreadedNode& node, Node::Output& out, PlaybackStream& stream, const std::function<bool()>& alive) {
    PlaybackPacer pacing(stream.fps);
    std::optional<PlaybackTime> previous;
    int sent = 0;
    while(alive()) {
        const int index = stream.count > 0 ? sent % stream.count : sent;
        if(sent > 0 && index == 0 && stream.count > 0) {
            if(!stream.loop) return true;
            if(stream.rewind) stream.rewind();
            previous.reset();
        }
        auto item = stream.next(index, sent);
        if(!item) {
            if(!alive()) break;
            if(stream.ended) stream.ended(sent);
            if(!stream.loop) return true;
            if(stream.rewind) stream.rewind();
            previous.reset();
            continue;
        }
        auto& message = *item->message;
        std::optional<PlaybackDuration> interval;
        std::optional<PlaybackTime> notBefore;
        if(item->recorded) {
            if(index == 0 && sent > 0)
                interval = stream.nominal;
            else if(previous)
                interval = pacedInterval(item->recorded->timestampDevice - *previous, stream.nominal);
            previous = item->recorded->timestampDevice;
            if(stream.loop && stream.clock) notBefore = stream.clock->notBefore(playedPass(sent, stream.count));
        }
        const auto sendTime = pacing.waitToSend(interval, alive, notBefore);
        if(!sendTime) break;
        if(item->recorded) {
            applyRecorded(message, *item->recorded, stream.clock ? stream.clock->shift(playedPass(sent, stream.count)) : LoopClock::Shift{});
        } else {
            message.setTimestamp(*sendTime);
            message.setTimestampDevice(*sendTime);
        }
        {
            auto blockEvent = node.outputBlockEvent();
            out.send(item->message);
        }
        pacing.sent();
        sent++;
        if(!stream.loop && stream.count > 0 && sent >= stream.count) return true;
    }
    return false;
}

void playToEnd(ThreadedNode& node, Node::Output& out, PlaybackStream& stream, const std::function<bool()>& alive, StopVote& vote, bool stopAtEnd) {
    const auto finish = [&](bool natural, bool ended) {
        const bool running = node.mainLoop();
        const bool stopNow = vote.finish(ended && running, stopAtEnd);
        if(natural && running && node.pimpl->logger) node.pimpl->logger->info("Replay finished");
        // No wait before the stop: output queues stay readable after it, and RecordVideo writes the frames it holds.
        if(stopNow) node.stopPipeline();
    };
    bool natural = false;
    try {
        natural = play(node, out, stream, alive);
    } catch(...) {
        try {
            finish(false, true);
        } catch(...) {  // The first exception is the one to report
        }
        throw;
    }
    finish(natural, natural);
}

}  // namespace replay
}  // namespace dai
