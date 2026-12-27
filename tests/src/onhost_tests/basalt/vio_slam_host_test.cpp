#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "depthai/basalt/BasaltVIO.hpp"
#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/log/LogCallback.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/MapData.hpp"
#include "depthai/pipeline/datatype/Odometry.hpp"
#include "depthai/rtabmap/RTABMapSLAM.hpp"
#include "opencv2/imgproc.hpp"
#include "sqlite3.h"

// BasaltVIO and RTABMapSLAM without a device, on a synthetic wall fed in real time.

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Status = dai::Odometry::TrackingStatus;

constexpr int WIDTH = 640;
constexpr int HEIGHT = 400;
constexpr float FOCAL = 400;
constexpr float BASELINE_CM = 7.5f;
constexpr float DEPTH_MM = 2000;

dai::CalibrationHandler calibration() {
    dai::CalibrationHandler result;
    for(const auto socket : {dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C}) {
        result.setCameraIntrinsics(socket, {{FOCAL, 0, WIDTH / 2.0f}, {0, FOCAL, HEIGHT / 2.0f}, {0, 0, 1}}, WIDTH, HEIGHT);
        result.setDistortionCoefficients(socket, std::vector<float>(14, 0.0f));
    }
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    result.setCameraExtrinsics(dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C, identity, {-BASELINE_CM, 0, 0}, {-BASELINE_CM, 0, 0});
    return result;
}

// Fronto-parallel textured wall at DEPTH_MM, seen from offsetMm to the right.
cv::Mat wall(dai::CameraBoardSocket socket, float offsetMm = 0) {
    static const cv::Mat texture = [] {
        std::mt19937 random(7);
        cv::Mat noise(HEIGHT, WIDTH + 200, CV_8U), out;
        for(auto it = noise.begin<uint8_t>(); it != noise.end<uint8_t>(); ++it) *it = static_cast<uint8_t>(random());
        cv::GaussianBlur(noise, out, {}, 2.0);
        cv::normalize(out, out, 0, 255, cv::NORM_MINMAX);
        return out;
    }();
    const float baselineMm = socket == dai::CameraBoardSocket::CAM_C ? BASELINE_CM * 10 : 0;
    const float shift = 50 + FOCAL * (baselineMm + offsetMm) / DEPTH_MM;
    cv::Mat out;
    cv::warpAffine(texture, out, cv::Matx23f(1, 0, shift, 0, 1, 0), {WIDTH, HEIGHT}, cv::INTER_CUBIC | cv::WARP_INVERSE_MAP);
    return out;
}

std::shared_ptr<dai::ImgFrame> frame(const cv::Mat& image, dai::ImgFrame::Type type, dai::CameraBoardSocket socket, Clock::time_point stamp, int64_t seq) {
    auto out = std::make_shared<dai::ImgFrame>();
    out->setType(type);
    out->setSize(WIDTH, HEIGHT);
    out->setStride(static_cast<unsigned>(image.step));
    out->setSourceSize(WIDTH, HEIGHT);  // a transformation with a size but no intrinsics
    out->setData(std::vector<uint8_t>(image.datastart, image.dataend));
    out->setInstanceNum(static_cast<unsigned>(socket));
    out->setSequenceNum(seq);
    out->setTimestamp(stamp);
    out->setTimestampDevice(stamp);
    return out;
}

class LogCounter {
   public:
    explicit LogCounter(std::string text) : text(std::move(text)) {
        id = dai::addLogCallback([this](dai::LogMessage msg) {
            if(msg.payload.find(this->text) == std::string::npos) return;
            std::lock_guard<std::mutex> lock(mtx);
            messages.push_back(msg.payload);
        });
    }
    ~LogCounter() {
        dai::removeLogCallback(id);
    }
    std::vector<std::string> get() {
        std::lock_guard<std::mutex> lock(mtx);
        return messages;
    }

   private:
    std::string text;
    int id = -1;
    std::mutex mtx;
    std::vector<std::string> messages;
};

struct SlamPipeline {
    dai::Pipeline pipeline{false};
    std::shared_ptr<dai::node::RTABMapSLAM> slam = pipeline.create<dai::node::RTABMapSLAM>();
    std::shared_ptr<dai::InputQueue> rect = slam->rect.createInputQueue(), depth = slam->depth.createInputQueue(), odom = slam->odom.createInputQueue();
    std::shared_ptr<dai::MessageQueue> grid = slam->occupancyGridMap.createOutputQueue(100, false);

    SlamPipeline() {
        pipeline.setCalibrationData(calibration());
        slam->setFreq(5);
        slam->setParams({{"RGBD/CreateOccupancyGrid", "true"}, {"Grid/3D", "false"}});
    }
    // Images and odometry at 20 Hz; odometry(stamp) makes the message.
    void feed(std::chrono::milliseconds duration, const std::function<std::shared_ptr<dai::TransformData>(Clock::time_point)>& odometry) {
        const cv::Mat image = wall(dai::CameraBoardSocket::CAM_B), depthMap(HEIGHT, WIDTH, CV_16U, cv::Scalar(DEPTH_MM));
        for(const auto end = Clock::now() + duration; Clock::now() < end; ++seq) {
            const auto now = Clock::now();
            rect->send(frame(image, dai::ImgFrame::Type::GRAY8, dai::CameraBoardSocket::CAM_B, now, seq));
            depth->send(frame(depthMap, dai::ImgFrame::Type::RAW16, dai::CameraBoardSocket::CAM_B, now, seq));
            odom->send(odometry(now));
            std::this_thread::sleep_for(50ms);
        }
    }
    int64_t seq = 0;
};

std::shared_ptr<dai::TransformData> stillPose(Clock::time_point stamp, Status status) {
    auto out = std::make_shared<dai::Odometry>();
    out->status = status;
    out->setTimestamp(stamp);
    return out;
}

struct VioPipeline {
    dai::Pipeline pipeline{false};
    std::shared_ptr<dai::node::BasaltVIO> vio = pipeline.create<dai::node::BasaltVIO>();
    std::shared_ptr<dai::InputQueue> left = vio->left.createInputQueue(), right = vio->right.createInputQueue(), imu = vio->imu.createInputQueue();
    std::shared_ptr<dai::MessageQueue> transform = vio->transform.createOutputQueue(400, false), imuOdom = vio->imuOdom.createOutputQueue(5000, false);

    VioPipeline() {
        pipeline.setCalibrationData(calibration());
        vio->runSyncOnHost(true);
        vio->setUseImuCalibration(false);
        vio->setImuExtrinsics(std::make_shared<dai::TransformData>());
    }
    // IMU at 200 Hz, stereo pairs at 40 Hz unless withFrames is false; the camera slides right at speedMmPerS.
    void feed(std::chrono::milliseconds duration, bool withFrames, float speedMmPerS = 0) {
        const auto start = Clock::now();
        for(auto now = start; now < start + duration; now = Clock::now(), ++tick) {
            const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
            dai::IMUPacket packet;
            packet.acceleroMeter.y = -9.81f;
            packet.acceleroMeter.timestamp = {ns / 1000000000, ns % 1000000000};
            packet.gyroscope.timestamp = packet.acceleroMeter.timestamp;
            auto data = std::make_shared<dai::IMUData>();
            data->packets.push_back(packet);
            imu->send(data);
            if(withFrames && tick % 5 == 0) {
                const float offsetMm = speedMmPerS * std::chrono::duration<float>(now - start).count();
                left->send(frame(wall(dai::CameraBoardSocket::CAM_B, offsetMm), dai::ImgFrame::Type::GRAY8, dai::CameraBoardSocket::CAM_B, now, tick));
                right->send(frame(wall(dai::CameraBoardSocket::CAM_C, offsetMm), dai::ImgFrame::Type::GRAY8, dai::CameraBoardSocket::CAM_C, now, tick));
            }
            std::this_thread::sleep_for(5ms);
        }
    }
    int64_t tick = 0;
};

}  // namespace

TEST_CASE("RTABMapSLAM warns when no odometry matches the image timestamps") {
    LogCounter warnings("nothing is mapped");
    SlamPipeline p;
    p.pipeline.start();
    p.feed(7s, [](Clock::time_point) { return std::make_shared<dai::TransformData>(); });
    CHECK(p.grid->tryGetAll<dai::MapData>().empty());
    p.pipeline.stop();
    REQUIRE(warnings.get().size() == 1);
}

TEST_CASE("RTABMapSLAM keeps publishing the map while the camera is still") {
    LogCounter warnings("nothing is mapped");
    SlamPipeline p;
    p.pipeline.start();
    p.feed(6s, [](Clock::time_point stamp) { return stillPose(stamp, Status::OK); });
    const auto maps = p.grid->tryGetAll<dai::MapData>();
    p.pipeline.stop();
    CAPTURE(maps.size());
    REQUIRE(maps.size() >= 15);  // 5 Hz
    REQUIRE(warnings.get().empty());
}

TEST_CASE("RTABMapSLAM does not map with a LOST pose") {
    SlamPipeline p;
    p.pipeline.start();
    p.feed(2s, [](Clock::time_point stamp) { return stillPose(stamp, Status::LOST); });
    REQUIRE(p.grid->tryGetAll<dai::MapData>().empty());
    p.feed(2s, [](Clock::time_point stamp) { return stillPose(stamp, Status::OK); });
    REQUIRE_FALSE(p.grid->tryGetAll<dai::MapData>().empty());
    p.pipeline.stop();
}

TEST_CASE("RTABMapSLAM saves periodically while the camera is still") {
    const std::string path = "vio_slam_host_test.db";
    std::remove(path.c_str());
    LogCounter saves("Database saved at");
    {
        SlamPipeline p;
        p.slam->setLogLevel(dai::LogLevel::INFO);
        p.slam->setDatabasePath(path);
        p.slam->setSaveDatabasePeriodically(true);
        p.slam->setSaveDatabasePeriod(1.0);
        p.pipeline.start();
        // A save waits for the disk, which can take seconds on a busy machine
        for(int i = 0; i < 30 && saves.get().size() < 3; ++i) p.feed(1s, [](Clock::time_point stamp) { return stillPose(stamp, Status::OK); });
        p.pipeline.stop();
    }
    std::remove(path.c_str());
    CAPTURE(saves.get().size());
    REQUIRE(saves.get().size() >= 3);
}

TEST_CASE("RTABMapSLAM saves the links of the newest map nodes in both directions") {
    const std::string path = "vio_slam_links_test.db";
    std::remove(path.c_str());
    SlamPipeline p;
    p.slam->setDatabasePath(path);
    p.pipeline.start();
    const auto start = Clock::now();
    auto slidingPose = [start](Clock::time_point stamp) {
        auto pose = std::make_shared<dai::Odometry>(0.2 * std::chrono::duration<double>(stamp - start).count(), 0, 0, 0, 0, 0, 1, dai::Point3d());
        pose->setTimestamp(stamp);
        return pose;
    };
    // The first map waits for the disk, which can take seconds on a busy machine
    size_t maps = 0;
    for(int i = 0; i < 30 && maps < 5; ++i) {
        p.feed(1s, slidingPose);
        maps += p.grid->tryGetAll<dai::MapData>().size();
    }
    std::this_thread::sleep_for(1s);  // the last frame is processed
    p.slam->saveDatabase();

    sqlite3* db = nullptr;
    REQUIRE(sqlite3_open_v2(path.c_str(), &db, SQLITE_OPEN_READONLY, nullptr) == SQLITE_OK);
    auto count = [db](const char* query) {
        sqlite3_stmt* statement = nullptr;
        const bool found = sqlite3_prepare_v2(db, query, -1, &statement, nullptr) == SQLITE_OK && sqlite3_step(statement) == SQLITE_ROW;
        const int result = found ? sqlite3_column_int(statement, 0) : -1;
        sqlite3_finalize(statement);
        return result;
    };
    const int nodes = count("SELECT COUNT(*) FROM Node");
    const int toOlder = count("SELECT COUNT(*) FROM Link WHERE type = 0 AND from_id > to_id");
    const int toNewer = count("SELECT COUNT(*) FROM Link WHERE type = 0 AND from_id < to_id");
    sqlite3_close(db);
    p.pipeline.stop();
    std::remove(path.c_str());
    CAPTURE(nodes);
    REQUIRE(nodes >= 5);
    CHECK(toOlder == nodes - 1);
    CHECK(toNewer == nodes - 1);
}

TEST_CASE("BasaltVIO uses the calibration for a frame without intrinsics") {
    LogCounter cameras("BasaltVIO camera");
    VioPipeline p;
    p.vio->setLogLevel(dai::LogLevel::DEBUG);
    p.pipeline.start();
    p.feed(1s, true);
    p.pipeline.stop();
    REQUIRE(cameras.get().size() == 2);
    REQUIRE(cameras.get().front().find("fx=400") != std::string::npos);
}

TEST_CASE("BasaltVIO keeps imuOdom running and stops when no frames arrive") {
    auto p = std::make_unique<VioPipeline>();
    p->pipeline.start();
    p->feed(2s, true);
    REQUIRE_FALSE(p->transform->tryGetAll<dai::Odometry>().empty());
    p->feed(4s, false);  // Basalt's IMU queue holds 1.5 s
    p->imuOdom->tryGetAll<dai::Odometry>();
    p->feed(1s, false);
    const auto held = p->imuOdom->tryGetAll<dai::Odometry>();
    CHECK(held.size() > 100);
    CHECK((held.empty() || held.back()->status == Status::LOST));

    auto stopped = std::async(std::launch::async, [&] { p->pipeline.stop(); });
    if(stopped.wait_for(10s) != std::future_status::ready) {
        std::fprintf(stderr, "BasaltVIO: stop() hangs\n");
        std::_Exit(1);
    }
}

TEST_CASE("BasaltVIO measures slow motion at constant speed") {
    VioPipeline p;
    p.pipeline.start();
    p.feed(2s, true);
    p.feed(6s, true, 40);
    std::this_thread::sleep_for(500ms);
    const auto poses = p.transform->tryGetAll<dai::TransformData>();
    p.pipeline.stop();
    REQUIRE(poses.size() > 100);
    const auto last = poses.back()->getTranslation();
    CHECK(std::hypot(last.x, last.y, last.z) == Catch::Approx(0.24).margin(0.04));
}
