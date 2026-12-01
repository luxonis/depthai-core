#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#ifdef __APPLE__
    #include <malloc/malloc.h>
#elif defined(__GLIBC__)
    #include <malloc.h>
#endif

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "utility/ObjectTrackerImpl.hpp"

namespace {

std::optional<std::size_t> allocatedHeapBytes() {
#ifdef __APPLE__
    malloc_statistics_t stats{};
    malloc_zone_statistics(nullptr, &stats);
    return stats.size_in_use;
#elif defined(__GLIBC__)
    #if __GLIBC_PREREQ(2, 33)
    return mallinfo2().uordblks;
    #else
    return std::nullopt;
    #endif
#else
    return std::nullopt;
#endif
}

std::vector<dai::impl::TrackerDetection> detections() {
    const dai::Rect box(40, 40, 40, 40, false);
    return {{dai::ImgDetection(dai::RotatedRect(box), 0.95f, 0), box}};
}

void setFrameTime(dai::ImgFrame& frame, int index) {
    frame.setTimestamp(std::chrono::steady_clock::time_point{} + std::chrono::microseconds(16667LL * index));
}

}  // namespace

TEST_CASE("ObjectTracker retained memory is independent of track age", "[object-tracker]") {
    const auto available = allocatedHeapBytes();
    if(!available || *available == 0) SKIP("Live allocator statistics are unavailable on this platform/allocator");

    dai::ObjectTrackerProperties properties;
    properties.trackerIdAssignmentPolicy = dai::TrackerIdAssignmentPolicy::UNIQUE_ID;
    properties.trackletMaxLifespan = 90;
    properties.trackletBirthThreshold = 1;
    dai::impl::OCSTracker tracker(properties);
    dai::ImgFrame frame;
    const auto boxes = detections();
    const std::vector<dai::Point3f> spatialData{dai::Point3f(0, 0, 0)};
    setFrameTime(frame, 0);
    tracker.init(frame, boxes, spatialData);

    // Warm up the bounded velocity observations map and matrix allocations.
    constexpr int warmup = 1000;
    for(int index = 1; index <= warmup; ++index) {
        setFrameTime(frame, index);
        tracker.update(frame, boxes, spatialData);
    }
    const auto id = tracker.getTracklets().at(0).id;
    const auto before = allocatedHeapBytes().value();
    for(int index = warmup + 1; index <= warmup + 200000; ++index) {
        setFrameTime(frame, index);
        tracker.update(frame, boxes, spatialData);
    }
    const auto after = allocatedHeapBytes().value();
    // The old histories retain multiple MiB for one track at this update count.
    REQUIRE(after <= before + 1024 * 1024);
    const auto result = tracker.getTracklets();
    REQUIRE(result.size() == 1);
    REQUIRE(result.front().id == id);
    REQUIRE(result.front().status == dai::Tracklet::TrackingStatus::TRACKED);
}

TEST_CASE("ObjectTracker preserves spatial state and IDs across repeated losses", "[object-tracker]") {
    const bool spatial = GENERATE(false, true);
    dai::ObjectTrackerProperties properties;
    properties.trackerIdAssignmentPolicy = dai::TrackerIdAssignmentPolicy::UNIQUE_ID;
    properties.trackletMaxLifespan = 90;
    properties.trackletBirthThreshold = 1;
    properties.spatialAssociation = spatial;
    dai::impl::OCSTracker tracker(properties);
    dai::ImgFrame frame;
    const auto boxes = detections();
    const std::vector<dai::Point3f> spatialData{spatial ? dai::Point3f(10, 20, 2000) : dai::Point3f(0, 0, 0)};
    setFrameTime(frame, 0);
    tracker.init(frame, boxes, spatialData);
    const auto id = tracker.getTracklets().at(0).id;
    for(int index = 1; index <= 500; ++index) {
        CAPTURE(spatial, index);
        setFrameTime(frame, index);
        const bool missing = (index >= 100 && index < 190) || (index >= 300 && index % 2 == 1);
        tracker.update(frame, missing ? std::vector<dai::impl::TrackerDetection>{} : boxes, missing ? std::vector<dai::Point3f>{} : spatialData);
        const auto result = tracker.getTracklets();
        REQUIRE(result.size() == 1);
        const auto& tracklet = result.front();
        REQUIRE(tracklet.id == id);
        REQUIRE(tracklet.status != dai::Tracklet::TrackingStatus::REMOVED);
        if(!missing) {
            REQUIRE(tracklet.status == dai::Tracklet::TrackingStatus::TRACKED);
            REQUIRE(tracklet.spatialCoordinates.z == (spatial ? 2000.0f : 0.0f));
        }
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
