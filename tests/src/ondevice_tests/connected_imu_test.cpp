#include <catch2/catch_all.hpp>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>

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
TEST_CASE("Holistic replay keeps the IMU when camera_info has no IMU name but the recording has IMU data") {
    const std::filesystem::path recording = std::filesystem::temp_directory_path() / "connected_imu_test_replay";
    std::filesystem::remove_all(recording);
    std::filesystem::create_directories(recording);
    auto files = dai::utility::filenamesInArchive(HOLISTIC_RECORDING_PATH);
    std::vector<std::filesystem::path> outFiles;
    for(const auto& file : files) outFiles.push_back(recording / std::filesystem::path(file).filename());
    dai::utility::extractFiles(HOLISTIC_RECORDING_PATH, files, outFiles);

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
#endif
