#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <memory>
#include <vector>

#include "depthai/depthai.hpp"

namespace {

using Status = dai::Tracklet::TrackingStatus;

template <class T>
std::shared_ptr<T> receive(const std::shared_ptr<dai::MessageQueue>& queue) {
    bool timedOut = false;
    auto message = queue->get<T>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(message != nullptr);
    return message;
}

void checkMetadata(const dai::Buffer& output, const dai::Buffer& input) {
    REQUIRE(output.getSequenceNum() == input.getSequenceNum());
    REQUIRE(output.getTimestamp() == input.getTimestamp());
    REQUIRE(output.getTimestampDevice() == input.getTimestampDevice());
    REQUIRE(output.getTimestampSystem() == input.getTimestampSystem());
}

std::shared_ptr<dai::ImgFrame> makeFrame(unsigned int width, unsigned int height, uint8_t value) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(dai::ImgFrame::Type::BGR888p).setSize(width, height);
    frame->setData(std::vector<uint8_t>(static_cast<size_t>(width) * height * 3, value));
    return frame;
}

void checkFrame(const dai::ImgFrame& output, const dai::ImgFrame& input) {
    checkMetadata(output, input);
    REQUIRE(dai::utility::serialize(output.transformation) == dai::utility::serialize(input.transformation));
    const auto actual = output.getData();
    const auto expected = input.getData();
    REQUIRE(std::equal(actual.begin(), actual.end(), expected.begin(), expected.end()));
}

void checkTracklets(const dai::Tracklets& result, const dai::ImgFrame& frame, Status status, int id) {
    checkMetadata(result, frame);
    REQUIRE(result.transformation.has_value());
    REQUIRE(dai::utility::serialize(result.transformation.value()) == dai::utility::serialize(frame.transformation));
    REQUIRE(result.tracklets.size() == 1);
    const auto& track = result.tracklets.front();
    REQUIRE(track.status == status);
    REQUIRE(track.id == id);
    REQUIRE(track.label == 7);
    REQUIRE(track.roi.isNormalized());
    REQUIRE(track.roi.width == Catch::Approx(0.375f));
}

std::vector<dai::Tracklet> replay(bool onHost, dai::TrackerIdAssignmentPolicy policy, dai::TrackerType type) {
    CAPTURE(onHost, policy, type);
    dai::Pipeline pipeline(!onHost);
    auto tracker = pipeline.create<dai::node::ObjectTracker>();
    tracker->setRunOnHost(onHost);
    tracker->setTrackerType(type);
    tracker->setTrackerIdAssignmentPolicy(policy);
    tracker->setTrackletBirthThreshold(2);
    tracker->setTrackletMaxLifespan(1);
    auto frames = tracker->inputTrackerFrame.createInputQueue();
    auto detectionFrames = tracker->inputDetectionFrame.createInputQueue();
    auto detections = tracker->inputDetections.createInputQueue();
    auto output = tracker->out.createOutputQueue();
    auto frameOut = tracker->passthroughTrackerFrame.createOutputQueue();
    auto detectionFrameOut = tracker->passthroughDetectionFrame.createOutputQueue();
    auto detectionsOut = tracker->passthroughDetections.createOutputQueue();
    pipeline.start();

    // Miss once and reacquire. Miss twice to expire, then start a new track.
    constexpr std::array<Status, 7> EXPECTED{Status::NEW, Status::TRACKED, Status::LOST, Status::TRACKED, Status::LOST, Status::REMOVED, Status::NEW};
    std::vector<dai::Tracklet> tracks;
    tracks.reserve(EXPECTED.size());
    for(size_t i = 0; i < EXPECTED.size(); ++i) {
        CAPTURE(i);
        const auto frame = makeFrame(128, 64, static_cast<uint8_t>(i));
        frame->transformation = dai::ImgTransformation(128, 64);
        frame->setSequenceNum(100 + static_cast<int64_t>(i));
        const auto time = std::chrono::milliseconds(1000 + 40 * i);
        frame->setTimestamp(std::chrono::steady_clock::time_point(time));
        frame->setTimestampDevice(frame->getTimestamp() + std::chrono::milliseconds(5));
        frame->setTimestampSystem(std::chrono::system_clock::time_point(time + std::chrono::seconds(10)));
        const auto detectionFrame = makeFrame(64, 32, static_cast<uint8_t>(i + 1));
        detectionFrame->setBufferMetadataFrom(frame);
        detectionFrame->transformation = frame->transformation;
        detectionFrame->transformation.addScale(0.5f, 0.5f);
        auto input = std::make_shared<dai::ImgDetections>();
        input->setBufferMetadataFrom(frame);
        if(EXPECTED[i] == Status::NEW || EXPECTED[i] == Status::TRACKED) {
            input->detections.emplace_back(dai::RotatedRect(dai::Rect(8.0f + static_cast<float>(i), 8, 24, 16, false)), 0.9f, 7);
        }
        // Only detections without their own transform consume a detection frame.
        if(i % 2 == 0) {
            input->transformation = detectionFrame->transformation;
        } else {
            detectionFrames->send(detectionFrame);
        }
        detections->send(input);
        frames->send(frame);

        const auto result = receive<dai::Tracklets>(output);
        const bool newId = i == EXPECTED.size() - 1 && policy == dai::TrackerIdAssignmentPolicy::UNIQUE_ID;
        checkTracklets(*result, *frame, EXPECTED[i], newId ? 1 : 0);
        checkFrame(*receive<dai::ImgFrame>(frameOut), *frame);
        const auto passed = receive<dai::ImgDetections>(detectionsOut);
        REQUIRE(dai::utility::serialize(*passed) == dai::utility::serialize(*input));
        if(!input->transformation) checkFrame(*receive<dai::ImgFrame>(detectionFrameOut), *detectionFrame);
        tracks.push_back(result->tracklets.front());
    }
    pipeline.stop();
    return tracks;
}

}  // namespace

TEST_CASE("ObjectTracker matches host IDs, lifecycle and frame metadata", "[object-tracker]") {
    const auto policy = GENERATE(dai::TrackerIdAssignmentPolicy::UNIQUE_ID, dai::TrackerIdAssignmentPolicy::SMALLEST_ID);
    // The other three selections use the same imageless fallback on both platforms.
    const auto type = GENERATE(dai::TrackerType::SHORT_TERM_IMAGELESS,
                               dai::TrackerType::SHORT_TERM_KCF,
                               dai::TrackerType::ZERO_TERM_IMAGELESS,
                               dai::TrackerType::ZERO_TERM_COLOR_HISTOGRAM);
    CAPTURE(policy, type);
    const auto host = replay(true, policy, dai::TrackerType::SHORT_TERM_IMAGELESS);
    const auto device = replay(false, policy, type);
    REQUIRE(device.size() == host.size());
    for(size_t i = 0; i < host.size(); ++i) {
        CAPTURE(i);
        REQUIRE(device[i].age == host[i].age);
        REQUIRE(device[i].roi.x == Catch::Approx(host[i].roi.x));
        REQUIRE(device[i].roi.y == Catch::Approx(host[i].roi.y));
        REQUIRE(device[i].roi.height == Catch::Approx(host[i].roi.height));
        REQUIRE(dai::utility::serialize(device[i].srcImgDetection) == dai::utility::serialize(host[i].srcImgDetection));
    }
}
