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
    std::vector<int> unrequested{};  // pictures without a free buffer: the camera gives them no number
    double sensorFps = 0;            // 0 = fps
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
            const double periodMs = 1000 / (cam.sensorFps > 0 ? cam.sensorFps : cam.fps);
            int number = 0;
            for(int i = 0; cam.firstMs + i * periodMs + cam.latencyMs < untilMs; i++) {
                const double frameMs = cam.firstMs + i * periodMs;
                if(std::count(cam.unrequested.begin(), cam.unrequested.end(), i) > 0) continue;
                const int request = number++;
                if(frameMs + cam.latencyMs < nowMs || std::count(cam.lost.begin(), cam.lost.end(), i) > 0) continue;
                arrivals.push_back({frameMs + cam.latencyMs, frameMs, &cam, request});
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

TEST_CASE("A picture without a free buffer leaves a gap in the count of its camera") {
    const auto unrequested = GENERATE(std::vector<int>{1}, std::vector<int>{20}, std::vector<int>{20, 21, 22, 40}, [] {
        std::vector<int> everySecond;
        for(int i = 11; i < 150; i += 2) everySecond.push_back(i);
        return everySecond;
    }());
    CAPTURE(unrequested);
    Board board({{0, 30}, {1, 30, 7, 1000, 45, {}, false, unrequested}});
    board.run(6000);
    REQUIRE(board.numbers[0].count(0) == 1);
    board.checkOneCount(board.numbers[0][0]);
    CHECK(board.numbers[1].rbegin()->first >= 145);
}

// One camera with 100 fps, alone on its device: its frames, and the numbers that each output gets
struct SingleCamera {
    void push(const std::string& output, uint32_t request, int64_t endMs) {
        start.push({0, output, request, endMs * 1000000, 7}, 1, [this, output](uint32_t number) { numbers[output].push_back(number); });
    }

    SingleCamera() {
        start.addCamera(0, 10000000, false);
    }

    FrameStart start{{[] { return int64_t{0}; }, [](uint32_t, int64_t, int64_t, int64_t) { return true; }, [](const std::string&) {}}};
    std::map<std::string, std::vector<uint32_t>> numbers;
};

TEST_CASE("All outputs of a camera have the same number for a frame") {
    SingleCamera camera;
    camera.push("a", 0, 1000);
    camera.push("a", 1, 1030);  // two pictures before it had no buffer
    camera.push("b", 0, 1000);  // later than the next frame of the other output
    camera.push("a", 2, 1050);
    camera.push("b", 1, 1030);
    camera.push("b", 2, 1050);
    CHECK(camera.numbers["a"] == std::vector<uint32_t>{0, 3, 5});
    CHECK(camera.numbers["b"] == camera.numbers["a"]);
}

TEST_CASE("A frame with a wrong or unknown time does not move the count") {
    const int64_t wrongMs = GENERATE(0, 5);
    CAPTURE(wrongMs);
    SingleCamera camera;
    camera.push("a", 0, 100000);
    camera.push("a", 1, 100010);
    camera.push("a", 2, wrongMs);
    camera.push("a", 3, 100030);
    camera.push("a", 4, 100060);  // two pictures before it had no buffer
    CHECK(camera.numbers["a"] == std::vector<uint32_t>{0, 1, 2, 3, 6});
}

TEST_CASE("A first frame with an unknown time is not the start of the count") {
    SingleCamera camera;
    camera.push("a", 0, 0);
    camera.push("a", 1, 100010);
    camera.push("a", 2, 100020);
    CHECK(camera.numbers["a"] == std::vector<uint32_t>{0, 1});
}

TEST_CASE("Pictures without a free buffer before the common start do not move the count") {
    Board board({{0, 30, 14, 1000, 40, {}, false, {2, 3, 5}}, {1, 30, 14, 1266.7}});
    board.run(4000);
    REQUIRE(board.numbers[1].count(0) == 1);
    board.checkOneCount(board.numbers[1][0]);
}

TEST_CASE("A sensor that runs faster than requested counts every frame") {
    Board board({{0, 200, 14, 1000, 40, {30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41}, false, {}, 240}});
    board.run(2000);
    const auto& frames = board.numbers[0];
    CHECK(frames.begin()->first == 0);
    CHECK(frames.count(29) == 1);
    CHECK(frames.count(42) == 1);
    CHECK(frames.count(30) + frames.count(41) == 0);
}

TEST_CASE("A camera with an earlier first frame that arrives later begins with number 0") {
    const bool fsync = GENERATE(true, false);
    CAPTURE(fsync);
    Board board({{0, 30, 14, 1033.333, 40, {1}, fsync}, {1, 30, 14, 1000, 90, {1}, fsync}});
    board.run(3000);
    for(const auto& cam : board.cameras) CHECK(board.numbers[cam.id].count(0) == 1);
    board.checkOneCount(board.numbers[0][0]);
}

TEST_CASE("At 120 fps a camera can lose four frames after its first one and still begins with number 0") {
    const bool fsync = GENERATE(true, false);
    const auto lost = GENERATE(std::vector<int>{1, 2}, std::vector<int>{1, 2, 3, 4});
    CAPTURE(fsync, lost);
    Board board({{0, 120, 14, 991.667, 40, {1}, fsync}, {1, 120, 14, 1000, 40, lost, fsync}}, 991.667);
    board.run(2000);
    for(const auto& cam : board.cameras) CHECK(board.numbers[cam.id].count(0) == 1);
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
