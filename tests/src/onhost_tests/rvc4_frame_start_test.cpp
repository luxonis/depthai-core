#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "camera/FrameStart.hpp"

namespace {

using dai::gate::FrameStart;

constexpr double MS = 1e6;

struct Camera {
    int id;
    double fps;
    size_t poolFrames = 7;
    double firstMs = 1000;    // end of the exposure of its first frame
    double latencyMs = 40;    // from there to the callback
    std::vector<int> lost{};  // frames that never arrive
    bool fsync = false;
};

// A device whose cameras deliver frames from their first one to untilMs. The numbers that they get, by the time of the frame
class Board {
   public:
    explicit Board(std::vector<Camera> cameras, double plannedMs = 1000, uint32_t generation = 0) : cameras(std::move(cameras)) {
        for(const auto& cam : this->cameras) start.addCamera(cam.id, std::llround(1e9 / cam.fps), cam.fsync);
        start.plan(std::llround(plannedMs * MS), generation);
    }

    void run(double untilMs) {
        struct Arrival {
            double arrivalMs, frameMs;
            const Camera* camera;
            int number;
        };
        std::vector<Arrival> arrivals;
        for(const auto& cam : cameras) {
            for(int i = 0; cam.firstMs + i * 1000 / cam.fps + cam.latencyMs < untilMs; i++) {
                const double frameMs = cam.firstMs + i * 1000 / cam.fps;
                if(frameMs + cam.latencyMs < nowMs || std::count(cam.lost.begin(), cam.lost.end(), i) > 0) continue;
                arrivals.push_back({frameMs + cam.latencyMs, frameMs, &cam, i});
            }
        }
        std::stable_sort(arrivals.begin(), arrivals.end(), [](const auto& a, const auto& b) { return a.arrivalMs < b.arrivalMs; });
        for(const auto& a : arrivals) {
            nowMs = a.arrivalMs;
            int sent = 0;
            start.push({a.camera->id, "output", static_cast<uint32_t>(a.number), std::llround(a.frameMs * MS), a.camera->poolFrames},
                       cameras.size(),
                       [&, id = a.camera->id, frameMs = a.frameMs](uint32_t number) { numbers[id][number] = frameMs; });
            for(const auto& [id, frames] : numbers) sent += static_cast<int>(frames.size());
            CHECK(sent - totalSent <= 2);
            totalSent = sent;
        }
        nowMs = untilMs;
    }

    // Every camera's frame n is n periods after the common moment, and none is missing in between
    void checkOneCount(double fromMs) {
        for(const auto& cam : cameras) {
            CAPTURE(cam.id, cam.fps, fromMs);
            const auto& frames = numbers[cam.id];
            REQUIRE_FALSE(frames.empty());
            for(const auto& [number, frameMs] : frames) {
                if(std::abs(frameMs - fromMs - number * 1000 / cam.fps) >= 500 / cam.fps) FAIL("number " << number << " at " << frameMs << " ms");
            }
        }
    }

    std::vector<Camera> cameras;
    double nowMs = 0;
    std::vector<std::string> warnings;
    std::optional<double> reportedMs;
    double steadyMs = 0;
    double holdMs = 0;
    std::map<int, std::map<uint32_t, double>> numbers;
    int totalSent = 0;
    FrameStart start{{[this] { return std::llround(nowMs * MS); },
                      [this](uint32_t, int64_t startNs, int64_t steadyNs, int64_t holdNs) {
                          reportedMs = startNs / MS;
                          steadyMs = steadyNs / MS;
                          holdMs = holdNs / MS;
                          return true;
                      },
                      [this](const std::string& message) { warnings.push_back(message); }}};
};

}  // namespace

TEST_CASE("Cameras that begin together count from their first frame") {
    Board board({{0, 30}, {1, 30, 7, 1000.3, 45}, {2, 30}});
    board.run(3000);
    board.checkOneCount(1000);
    for(const auto& cam : board.cameras) CHECK(board.numbers[cam.id].count(0) == 1);
    CHECK(board.warnings.empty());
}

TEST_CASE("Cameras with other rates or late first frames count from a common later frame") {
    const auto cameras = GENERATE(std::vector<Camera>{{0, 60, 14}, {1, 30, 14, 1066.7}},
                                  std::vector<Camera>{{0, 60, 14}, {1, 15, 14, 1000, 120}},
                                  std::vector<Camera>{{0, 30}, {1, 20}, {2, 60, 14}},
                                  std::vector<Camera>{{0, 120, 4, 1000, 10}, {1, 120, 4, 1000, 45}});
    Board board(cameras);
    board.run(4000);
    const double fromMs = board.numbers[0].begin()->second;
    board.checkOneCount(fromMs);
    for(const auto& cam : board.cameras) CHECK(board.numbers[cam.id].count(0) == 1);
}

TEST_CASE("A lost frame does not shift the count of its camera") {
    Board board({{0, 30, 4}, {1, 30, 4, 1000, 45, {2}}});
    board.run(3000);
    REQUIRE(board.numbers[0].count(0) == 1);
    board.checkOneCount(board.numbers[0][0]);
}

TEST_CASE("A camera without frames delays the others for a time and they still have one count") {
    const size_t pool = GENERATE(4, 14);
    Board board({{0, 60, pool}, {1, 30, 7, 1000, 45}, {2, 30, 7, 9000}});
    board.run(12000);
    REQUIRE(board.warnings.size() == 1);
    REQUIRE(board.numbers[1].count(0) == 1);
    board.checkOneCount(board.numbers[1][0]);
    CHECK(board.numbers[2].begin()->first > 150);  // the late camera joins the count
}

TEST_CASE("Cameras that cannot follow the pulses start with the ones that can") {
    Board board({{0, 30, 14, 1033.3, 40, {}, true}, {1, 30, 14, 1066.7, 40, {}, true}});
    std::optional<double> firstFrameMs;
    board.start.addCamera(2, 50000000, false);
    board.start.waitForPulses({{20000, [&](int64_t firstFrameNs) { firstFrameMs = firstFrameNs / MS; }}});
    board.run(1200);
    REQUIRE(firstFrameMs.has_value());
    CHECK(std::abs(std::remainder(*firstFrameMs - 1033.3, 1000.0 / 30)) < 0.1);  // together with a frame on the pulses
    board.cameras.push_back({2, 20, 14, *firstFrameMs});
    board.run(3000);
    board.checkOneCount(*firstFrameMs);
    CHECK(board.warnings.empty());
}

TEST_CASE("Cameras that cannot follow the pulses start when no camera on the pulses sends frames") {
    Board board({{0, 30, 7, 1e9, 40, {}, true}});
    std::optional<double> firstFrameMs;
    board.start.addCamera(1, 50000000, false);
    board.start.waitForPulses({{20000, [&](int64_t firstFrameNs) { firstFrameMs = firstFrameNs / MS; }}});
    board.nowMs = 3000;
    board.start.startWithoutPulses();
    REQUIRE(firstFrameMs.has_value());
    CHECK(*firstFrameMs > 3000);
    CHECK(board.warnings.size() == 1);
}

TEST_CASE("The host learns how long the frames that wait already can still wait") {
    Board board({{0, 30, 14}, {1, 30, 14, 1066.7}}, 1000, 5);
    board.run(1110);
    REQUIRE(board.reportedMs.has_value());
    CHECK(board.steadyMs == Catch::Approx(*board.reportedMs));
    CHECK(board.holdMs == Catch::Approx(1106.7 + 7 * 1000.0 / 30).margin(1));  // 10 can wait, 3 do
}

TEST_CASE("With several devices the frames wait for the start of the host") {
    Board board({{0, 30, 14}, {1, 30, 14}}, 1000, 5);
    board.run(1100);
    REQUIRE(board.reportedMs.has_value());
    CHECK(*board.reportedMs == Catch::Approx(1000));
    CHECK(board.steadyMs == Catch::Approx(1050));  // the second frame can be missing
    CHECK(board.holdMs == Catch::Approx(1040 + 9 * 1000.0 / 30).margin(1));
    CHECK(board.numbers.empty());
    CHECK(board.start.countFrom(4, 0) == FrameStart::CountFrom::STALE);

    SECTION("in time") {
        CHECK(board.start.countFrom(5, std::llround(1066.7 * MS)) == FrameStart::CountFrom::OK);
        board.run(3000);
        board.checkOneCount(1066.7);
        CHECK(board.numbers[0].count(0) == 1);
    }
    SECTION("after a frame of the count was dropped") {
        board.run(1600);
        CHECK(board.start.countFrom(5, std::llround(1000 * MS)) == FrameStart::CountFrom::LATE);
        board.run(3000);
        board.checkOneCount(1000);
    }
    SECTION("never") {
        board.run(8000);
        CHECK(board.warnings.size() == 1);
        CHECK(board.start.countFrom(5, 0) == FrameStart::CountFrom::STALE);
        board.checkOneCount(1000);
    }
}
