#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <memory>
#include <vector>

#include "depthai/depthai.hpp"
#include "depthai/utility/Serialization.hpp"

TEST_CASE("ObjectTracker releases redundant detection frames and preserves early ones", "[object-tracker]") {
    dai::Pipeline pipeline(false);
    auto tracker = pipeline.create<dai::node::ObjectTracker>();
    tracker->setRunOnHost(true);
    auto frames = tracker->inputTrackerFrame.createInputQueue();
    auto detectionFrames = tracker->inputDetectionFrame.createInputQueue();
    auto detections = tracker->inputDetections.createInputQueue();
    auto output = tracker->out.createOutputQueue();
    auto passed = tracker->passthroughDetectionFrame.createOutputQueue();
    pipeline.start();

    const auto makeFrame = [](int64_t seq) {
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setSize(128, 64);
        frame->setSequenceNum(seq);
        frame->transformation = dai::ImgTransformation(128, 64);
        return frame;
    };
    const auto firstSeq = GENERATE(0, 1);
    auto redundant = makeFrame(firstSeq);
    if(firstSeq == 0) redundant->setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::milliseconds(1)));
    std::weak_ptr<dai::ImgFrame> held = redundant;
    detectionFrames->send(redundant);
    redundant.reset();
    // A caller can queue a frame with no sequence metadata for the next missing transform.
    const auto future = makeFrame(GENERATE(0, 3));
    detectionFrames->send(future);

    for(int64_t seq = 1; seq <= 3; ++seq) {
        auto frame = makeFrame(seq);
        auto input = std::make_shared<dai::ImgDetections>();
        input->setBufferMetadataFrom(frame);
        if(seq != 3) input->transformation = frame->transformation;
        detections->send(input);
        frames->send(frame);
        bool timedOut = false;
        const auto result = output->get<dai::Tracklets>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(result != nullptr);
        REQUIRE(result->getSequenceNum() == seq);
        REQUIRE(held.expired());
        if(seq != 3) REQUIRE_FALSE(passed->has());
    }
    bool timedOut = false;
    REQUIRE(passed->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut) == future);
    pipeline.stop();
}

TEST_CASE("ObjectTracker preserves source detections", "[object-tracker]") {
    const bool spatial = GENERATE(false, true);
    const bool trackingPerClass = GENERATE(false, true);
    const bool legacyCoordinates = GENERATE(false, true);
    CAPTURE(spatial, trackingPerClass, legacyCoordinates);

    dai::Pipeline pipeline(false);
    auto tracker = pipeline.create<dai::node::ObjectTracker>();
    tracker->setRunOnHost(true);
    tracker->setTrackerType(dai::TrackerType::SHORT_TERM_IMAGELESS);
    tracker->setTrackingPerClass(trackingPerClass);
    tracker->setTrackletBirthThreshold(1);
    tracker->setTrackerThreshold(0.5f);

    auto trackerInput = tracker->inputTrackerFrame.createInputQueue();
    auto detectionFrameInput = tracker->inputDetectionFrame.createInputQueue();
    auto detectionsInput = tracker->inputDetections.createInputQueue();
    auto output = tracker->out.createOutputQueue();
    pipeline.start();

    std::array<int32_t, 2> ids{-1, -1};
    std::vector<dai::ImgDetection> expected;
    for(int frameIndex = 0; frameIndex < 4; ++frameIndex) {
        CAPTURE(frameIndex);
        auto trackerFrame = std::make_shared<dai::ImgFrame>();
        trackerFrame->setWidth(320);
        trackerFrame->setHeight(240);
        trackerFrame->setType(dai::ImgFrame::Type::BGR888p);
        trackerFrame->setData(std::vector<uint8_t>(320 * 240 * 3));
        trackerFrame->setSequenceNum(frameIndex);
        trackerFrame->setTimestamp(std::chrono::steady_clock::now());
        trackerFrame->transformation = dai::ImgTransformation(320, 240);

        auto detectionFrame = std::make_shared<dai::ImgFrame>();
        detectionFrame->setWidth(160);
        detectionFrame->setHeight(120);
        detectionFrame->setType(dai::ImgFrame::Type::BGR888p);
        detectionFrame->setData(std::vector<uint8_t>(160 * 120 * 3));
        detectionFrame->transformation = trackerFrame->transformation;
        detectionFrame->transformation.addScale(0.5f, 0.5f);

        auto detections = std::make_shared<dai::ImgDetections>();
        auto spatialDetections = std::make_shared<dai::SpatialImgDetections>();
        if(frameIndex < 3) {
            expected.clear();
            // A filtered detection verifies that source association survives filtering.
            detections->detections.emplace_back(dai::RotatedRect(dai::Rect(0.5f, 0.5f, 0.1f, 0.1f, true)), 0.1f, 99);
            spatialDetections->detections.emplace_back(detections->detections.front().getBoundingBox(), dai::Point3f(0, 0, 2000), 0.1f, 99);
            for(int i = 0; i < 2; ++i) {
                auto box = dai::RotatedRect(dai::Rect(-8.0f + 64.0f * i + 2.0f * frameIndex, 12, 32, 24, false));
                // Mix representations in each message, then switch them on the same tracks.
                if((i + frameIndex) % 2 == 0) box = box.normalize(160, 120);
                dai::ImgDetection detection(box, "object", 0.9f, i + 1);
                detection.setKeypoints(std::vector<dai::Point2f>{box.center});
                if(legacyCoordinates) detection.boundingBox.reset();
                detections->detections.push_back(detection);
                dai::SpatialImgDetection spatialDetection(box, dai::Point3f(10, 20, 2000), "object", 0.9f, i + 1);
                if(legacyCoordinates) spatialDetection.boundingBox.reset();
                spatialDetections->detections.push_back(spatialDetection);
                expected.push_back(spatial ? spatialDetection.getImgDetection() : detection);
            }
        }
        detectionFrameInput->send(detectionFrame);
        if(spatial) {
            detectionsInput->send(spatialDetections);
        } else {
            detectionsInput->send(detections);
        }
        trackerInput->send(trackerFrame);

        bool timedOut = false;
        auto result = output->get<dai::Tracklets>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(result != nullptr);
        REQUIRE(result->getSequenceNum() == frameIndex);
        REQUIRE(result->tracklets.size() == expected.size());
        for(const auto& tracklet : result->tracklets) {
            REQUIRE(tracklet.label >= 1);
            REQUIRE(tracklet.label <= 2);
            const auto index = tracklet.label - 1;
            REQUIRE(dai::utility::serialize(tracklet.srcImgDetection) == dai::utility::serialize(expected[index]));
            if(frameIndex == 0) ids[index] = tracklet.id;
            REQUIRE(tracklet.id == ids[index]);
            REQUIRE(tracklet.roi.isNormalized());
            // Tracking still uses remapped, clipped pixels, independently of the source representation.
            const float x = -16.0f + 128.0f * index + 4.0f * std::min(frameIndex, 2);
            REQUIRE(tracklet.roi.x == Catch::Approx(std::max(0.0f, x) / 320.0f));
            REQUIRE(tracklet.roi.y == Catch::Approx(0.1f));
            REQUIRE(tracklet.roi.width == Catch::Approx((x + 64.0f - std::max(0.0f, x)) / 320.0f));
            REQUIRE(tracklet.roi.height == Catch::Approx(0.2f));
            if(frameIndex == 3) REQUIRE(tracklet.status == dai::Tracklet::TrackingStatus::LOST);
            REQUIRE(tracklet.spatialCoordinates.z == (spatial ? 2000.0f : 0.0f));
        }
    }
    pipeline.stop();
}

TEST_CASE("ObjectTracker keeps IDs when the number of detections changes", "[object-tracker]") {
    using Status = dai::Tracklet::TrackingStatus;
    dai::Pipeline pipeline(false);
    const auto tracker = pipeline.create<dai::node::ObjectTracker>();
    tracker->setRunOnHost(true);
    tracker->setTrackletBirthThreshold(2);
    tracker->setSpatialAssociation(true);
    const auto frames = tracker->inputTrackerFrame.createInputQueue();
    const auto detections = tracker->inputDetections.createInputQueue();
    const auto output = tracker->out.createOutputQueue();
    pipeline.start();

    // Miss the first object, then reacquire it together with a new object.
    // Association must handle both fewer and more detections than tracks.
    const std::array<std::vector<int>, 5> order{{{0, 1}, {1, 0}, {1}, {2, 0, 1}, {1, 2, 0}}};
    for(size_t i = 0; i < order.size(); ++i) {
        CAPTURE(i);
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setSize(320, 128);
        frame->transformation = dai::ImgTransformation(320, 128);
        frame->setSequenceNum(i + 1);
        frame->setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::milliseconds(40 * (i + 1))));
        auto input = std::make_shared<dai::SpatialImgDetections>();
        input->setBufferMetadataFrom(frame);
        input->transformation = frame->transformation;
        for(int id : order[i]) {
            const dai::RotatedRect box(dai::Rect(10 + 96 * id + 2 * i, 16, 48, 48, false));
            input->detections.emplace_back(box, dai::Point3f(10 * i, 0, 1000 + 500 * id), 0.9f, 7);
        }
        detections->send(input);
        frames->send(frame);
        bool timedOut = false;
        const auto result = output->get<dai::Tracklets>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(result != nullptr);
        REQUIRE(result->tracklets.size() == (i < 3 ? 2 : 3));
        for(size_t id = 0; id < result->tracklets.size(); ++id) {
            CAPTURE(id);
            const auto& track = result->tracklets.at(id);
            REQUIRE(track.id == static_cast<int>(id));
            REQUIRE(track.spatialCoordinates.z == 1000 + 500 * id);
            const bool lost = i == 2 && id == 0;
            const bool created = i == 0 || (i == 3 && id == 2);
            REQUIRE(track.status == (created ? Status::NEW : lost ? Status::LOST : Status::TRACKED));
            if(!lost) REQUIRE(track.roi.x == Catch::Approx((10 + 96 * id + 2 * i) / 320.f));
        }
    }
    pipeline.stop();
}
