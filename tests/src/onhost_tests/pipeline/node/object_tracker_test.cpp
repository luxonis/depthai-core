#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#if defined(__APPLE__)
    #include <malloc/malloc.h>
    #define DAI_TEST_HEAP_STATS
#elif defined(__GLIBC__)
    #include <malloc.h>
    #if __GLIBC_PREREQ(2, 33)
        #define DAI_TEST_HEAP_STATS
    #endif
#endif

#include "depthai/depthai.hpp"
#include "depthai/utility/Serialization.hpp"
#include "utility/ObjectTrackerImpl.hpp"

namespace {

// Runs the OC-SORT tracker without a pipeline, one frame per step, with at most one object.
class SingleObjectTracker {
   public:
    explicit SingleObjectTracker(bool spatial = false) : tracker(properties(spatial)) {}

    // An empty box is a frame where the object is not detected.
    std::vector<dai::Tracklet> step(const std::optional<dai::Rect>& box, const dai::Point3f& spatialPoint = dai::Point3f(0, 0, 0)) {
        std::vector<dai::impl::TrackerDetection> detections;
        std::vector<dai::Point3f> spatialData;
        if(box) {
            detections.push_back({dai::ImgDetection(dai::RotatedRect(*box), 0.95f, 0), *box});
            spatialData.push_back(spatialPoint);
        }
        frame.setTimestamp(std::chrono::steady_clock::time_point{} + std::chrono::microseconds(16667LL * frameIndex));
        if(frameIndex++ == 0) {
            tracker.init(frame, detections, spatialData);
        } else {
            tracker.update(frame, detections, spatialData);
        }
        return tracker.getTracklets();
    }

   private:
    static dai::ObjectTrackerProperties properties(bool spatial) {
        dai::ObjectTrackerProperties properties;
        properties.trackerIdAssignmentPolicy = dai::TrackerIdAssignmentPolicy::UNIQUE_ID;
        properties.trackletMaxLifespan = 90;
        properties.trackletBirthThreshold = 1;
        properties.spatialAssociation = spatial;
        return properties;
    }

    dai::impl::OCSTracker tracker;
    dai::ImgFrame frame;
    int64_t frameIndex = 0;
};

#ifdef DAI_TEST_HEAP_STATS
std::size_t heapBytesInUse() {
    #if defined(__APPLE__)
    malloc_statistics_t stats{};
    malloc_zone_statistics(nullptr, &stats);
    return stats.size_in_use;
    #else
    return mallinfo2().uordblks;
    #endif
}
#endif

}  // namespace

#ifdef DAI_TEST_HEAP_STATS
// Keep this test first in the file: a pipeline starts library threads that also allocate.
TEST_CASE("ObjectTracker memory does not grow with the age of a track", "[object-tracker]") {
    SingleObjectTracker tracker;
    const dai::Rect box(40, 40, 40, 40, false);
    const auto id = tracker.step(box).at(0).id;
    int index = 1;
    // The object is lost for 5 of every 100 frames, so the Kalman filter also freezes and replays.
    const auto run = [&](int frames) {
        for(const int end = index + frames; index < end; ++index) {
            tracker.step(index % 100 >= 50 && index % 100 < 55 ? std::nullopt : std::optional<dai::Rect>(box));
        }
    };
    run(999);  // Fills the per-track buffers, which have a fixed size limit.
    const auto before = heapBytesInUse();
    run(10000);
    const auto after = heapBytesInUse();
    CAPTURE(before, after);
    REQUIRE(after <= before + 64 * 1024);

    const auto tracklets = tracker.step(box);
    REQUIRE(tracklets.size() == 1);
    REQUIRE(tracklets.front().id == id);
    REQUIRE(tracklets.front().status == dai::Tracklet::TrackingStatus::TRACKED);
}
#endif

TEST_CASE("ObjectTracker keeps the ID of a moving object across repeated losses", "[object-tracker]") {
    const bool spatial = GENERATE(false, true);
    const bool vertical = GENERATE(false, true);
    CAPTURE(spatial, vertical);

    SingleObjectTracker tracker(spatial);
    const dai::Point3f spatialPoint = spatial ? dai::Point3f(10, 20, 2000) : dai::Point3f(0, 0, 0);
    // At 16 px per frame a 40 px box overlaps its position from two frames earlier with IoU 0.11, under the 0.2 threshold.
    // A match after a loss therefore depends on the motion that the Kalman filter reconstructs for the lost frames.
    const auto boxAt = [vertical](int index) {
        const float position = 100.0f + 16.0f * static_cast<float>(index);
        return dai::Rect(vertical ? 100.0f : position, vertical ? position : 100.0f, 40, 40, false);
    };

    int32_t id = -1;
    for(int index = 0; index < 300; ++index) {
        CAPTURE(index);
        // A 10 frame loss, then single frame detections between single frame losses.
        const bool lost = (index >= 30 && index < 40) || (index >= 60 && index % 2 == 1);
        const auto tracklets = tracker.step(lost ? std::nullopt : std::optional<dai::Rect>(boxAt(index)), spatialPoint);
        REQUIRE(tracklets.size() == 1);
        const auto& tracklet = tracklets.front();
        if(index == 0) id = tracklet.id;
        REQUIRE(tracklet.id == id);
        if(index == 0) {
            REQUIRE(tracklet.status == dai::Tracklet::TrackingStatus::NEW);
        } else {
            REQUIRE(tracklet.status == (lost ? dai::Tracklet::TrackingStatus::LOST : dai::Tracklet::TrackingStatus::TRACKED));
        }
        if(!lost) REQUIRE(tracklet.spatialCoordinates.z == spatialPoint.z);
        REQUIRE(tracklet.velocity.has_value() == spatial);
        REQUIRE(tracklet.speed.has_value() == spatial);
        if(spatial) {
            REQUIRE(std::isfinite(tracklet.velocity->x));
            REQUIRE(std::isfinite(tracklet.velocity->y));
            REQUIRE(std::isfinite(tracklet.velocity->z));
            REQUIRE(std::isfinite(tracklet.speed.value()));
        }
    }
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
