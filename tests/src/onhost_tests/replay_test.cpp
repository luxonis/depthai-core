#include "depthai/pipeline/node/host/Replay.hpp"

#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <chrono>
#include <cstdlib>
#include <exception>
#include <filesystem>

#include "../../src/utility/Platform.hpp"
#include "depthai/depthai.hpp"
#include "depthai/utility/Compression.hpp"

constexpr unsigned int NUM_MSGS = 100;

class TestHelper {
   public:
    TestHelper() {
        testFolder = dai::platform::getTempPath();
        std::filesystem::create_directories(testFolder);
        std::filesystem::create_directories(std::filesystem::path(testFolder).append("extracted"));

        auto recordingFilenames = dai::utility::filenamesInArchive(RECORDING_PATH);
        std::vector<std::filesystem::path> recordingExtFiles;
        recordingExtFiles.reserve(recordingFilenames.size());
        for(const auto& filename : recordingFilenames) {
            recordingExtFiles.push_back(std::filesystem::path(testFolder).append("extracted").append(filename));
        }
        dai::utility::extractFiles(RECORDING_PATH, recordingFilenames, recordingExtFiles);
    }

    ~TestHelper() {
        try {
            std::filesystem::remove_all(testFolder);
        } catch(const std::exception& e) {
            std::cerr << "Failed to remove test folder: " << e.what() << std::endl;
        }
    }

    std::filesystem::path testFolder;
};

TEST_CASE("ReplayVideo and ReplayMetadataOnly play the recording of an earlier release") {
    {
        TestHelper helper;

        dai::Pipeline p(false);

        auto replayNode = p.create<dai::node::ReplayVideo>();
        replayNode->setReplayMetadataFile(std::filesystem::path(helper.testFolder).append("extracted").append("CameraCAM_A.mcap"));
        replayNode->setReplayVideoFile(std::filesystem::path(helper.testFolder).append("extracted").append("CameraCAM_A.mp4"));
        replayNode->setLoop(true);

        auto q = replayNode->out.createOutputQueue();

        p.start();
        for(auto i = 0U; i < NUM_MSGS; i++) {
            auto data = q->get<dai::ImgFrame>();
            REQUIRE(data != nullptr);
            REQUIRE(data->getWidth() > 0);
            REQUIRE(data->getHeight() > 0);
        }
        p.stop();

        dai::Pipeline imuPipeline(false);
        auto imuNode = imuPipeline.create<dai::node::ReplayMetadataOnly>();
        imuNode->setReplayFile(helper.testFolder / "extracted" / "IMU.mcap");
        auto imuQueue = imuNode->out.createOutputQueue();
        imuPipeline.start();
        for(auto i = 0; i < 3; i++) {
            auto data = imuQueue->get<dai::IMUData>();
            REQUIRE(data != nullptr);
            REQUIRE_FALSE(data->packets.empty());
        }
        imuPipeline.stop();
    }
}
