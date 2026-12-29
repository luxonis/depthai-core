#include <catch2/catch_all.hpp>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <random>

#include "depthai/depthai.hpp"
#include "depthai/utility/Compression.hpp"

TEST_CASE("getConnectedIMU reports a device without an IMU as an empty string") {
    dai::Device device;
    INFO("device " << device.getDeviceName() << " IMU '" << device.getConnectedIMU() << "'");
    REQUIRE(device.getConnectedIMU() != "NONE");

    device.overrideCameraFeatures(device.getConnectedCameraFeatures(), "NONE");  // the firmware then reports no IMU, as on a device without one
    REQUIRE(device.getConnectedIMU().empty());
}

#ifdef HOLISTIC_RECORDING_PATH
struct TempFolder {  // Its own for each run: this test can run for two devices of one host at the same time
    const std::filesystem::path path = std::filesystem::temp_directory_path() / ("connected_imu_test_" + std::to_string(std::random_device{}()));
    TempFolder() {
        std::filesystem::create_directories(path);
    }
    ~TempFolder() {
        std::error_code error;
        std::filesystem::remove_all(path, error);
    }
};

static std::filesystem::path extractRecording(const TempFolder& folder) {
    const auto recording = folder.path / "recording";
    std::filesystem::create_directories(recording);
    auto files = dai::utility::filenamesInArchive(HOLISTIC_RECORDING_PATH);
    std::vector<std::filesystem::path> outFiles;
    for(const auto& file : files) outFiles.push_back(recording / std::filesystem::path(file).filename());
    dai::utility::extractFiles(HOLISTIC_RECORDING_PATH, files, outFiles);
    return recording;
}

TEST_CASE("Holistic replay keeps the IMU when camera_info has no IMU name but the recording has IMU data") {
    const TempFolder folder;
    const auto recording = extractRecording(folder);

    nlohmann::json cameraInfo;
    std::ifstream(recording / "camera_info.json") >> cameraInfo;
    cameraInfo["imu"] = "";  // what an RVC2 whose IMU probe missed at boot records
    std::ofstream(recording / "camera_info.json") << cameraInfo.dump();

    dai::Pipeline pipeline;
    auto imu = pipeline.create<dai::node::IMU>();
    imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER_RAW, 100);
    auto queue = imu->out.createOutputQueue();
    pipeline.enableHolisticReplay(recording.string());
    pipeline.start();

    bool timedOut = false;
    auto imuData = queue->get<dai::IMUData>(std::chrono::seconds(10), timedOut);
    pipeline.stop();
    REQUIRE(!timedOut);
    REQUIRE(imuData != nullptr);
}

static void setTempDirectory(const std::filesystem::path& path) {
    #ifdef _WIN32
    _putenv_s("TMP", path.string().c_str());
    #else
    setenv("TMPDIR", path.c_str(), 1);
    #endif
}

TEST_CASE("Holistic replay removes its temporary files and keeps the recording") {
    const bool fromFolder = GENERATE(false, true);
    CAPTURE(fromFolder);
    const auto countFiles = [](const std::filesystem::path& path) { return std::distance(std::filesystem::recursive_directory_iterator(path), {}); };
    const TempFolder folder;
    const auto recording = extractRecording(folder);
    const auto recordedFiles = countFiles(recording);
    const auto systemTemp = std::filesystem::temp_directory_path();
    const auto temporary = folder.path / "tmp";
    std::filesystem::create_directories(temporary);
    setTempDirectory(temporary);
    {
        dai::Pipeline pipeline;
        auto imu = pipeline.create<dai::node::IMU>();
        imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER_RAW, 100);
        auto queue = imu->out.createOutputQueue();
        pipeline.enableHolisticReplay(fromFolder ? recording.string() : HOLISTIC_RECORDING_PATH);
        pipeline.start();
        bool timedOut = false;
        CHECK(queue->get<dai::IMUData>(std::chrono::seconds(10), timedOut) != nullptr);
        const bool readsInPlace = fromFolder && pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2;
        CHECK((countFiles(temporary) > 0) != readsInPlace);
    }
    setTempDirectory(systemTemp);
    CHECK(countFiles(temporary) == 0);
    CHECK(countFiles(recording) == recordedFiles);
}
#endif
