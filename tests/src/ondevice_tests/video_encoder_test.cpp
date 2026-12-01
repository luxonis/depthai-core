#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <opencv2/opencv.hpp>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"
#include "depthai/pipeline/node/host/Record.hpp"
#include "depthai/pipeline/node/host/Replay.hpp"

static constexpr unsigned int NUM_FRAMES = 350;
static constexpr double PSNR_TOLERANCE_DB = 0.2;

class VideoSaver : public dai::node::CustomNode<VideoSaver> {
   public:
    VideoSaver(const std::filesystem::path& encodedPath) : fileHandle(encodedPath, std::ios::binary) {
        if(!fileHandle.is_open()) {
            throw std::runtime_error("Could not open encoded path for writing");
        }
    }
    ~VideoSaver() {
        if(fileHandle.is_open()) {
            fileHandle.close();
        }
    }

    std::shared_ptr<dai::Buffer> processGroup(std::shared_ptr<dai::MessageGroup> message) override {
        if(!fileHandle.is_open()) {
            return nullptr;
        }
        if(frameIndex == NUM_FRAMES) {
            this->stop();
            return nullptr;
        }

        // Write the frame
        auto encodedFrame = message->get<dai::EncodedFrame>("data");
        fileHandle.write(reinterpret_cast<const char*>(encodedFrame->getData().data()), encodedFrame->getData().size());
        frameIndex++;

        return nullptr;
    }

   private:
    uint64_t frameIndex = 0;
    std::ofstream fileHandle;
};

double calculateEncodedVideoPSNR(const std::filesystem::path& originalVideo, const std::filesystem::path& encodedVideo) {
    cv::VideoCapture originalCapture(originalVideo.string());
    cv::VideoCapture encodedCapture(encodedVideo.string());
    REQUIRE((originalCapture.isOpened() && encodedCapture.isOpened()));
    int frameCount = 0;
    double psnrSum = 0.0;
    cv::Mat originalFrame, encodedFrame;
    while(originalCapture.read(originalFrame) && encodedCapture.read(encodedFrame)) {
        auto widthDifference = originalFrame.cols - encodedFrame.cols;
        auto heightDifference = originalFrame.rows - encodedFrame.rows;
        cv::Rect croppedRect(widthDifference / 2, heightDifference / 2, originalFrame.cols - widthDifference, originalFrame.rows - heightDifference);
        psnrSum += cv::PSNR(originalFrame(croppedRect).clone(), encodedFrame);
        ++frameCount;
    }
    return psnrSum / frameCount;
}

void recordEncodedVideo(const std::filesystem::path& path, const std::filesystem::path& encodedPath, const dai::VideoEncoderProperties& properties) {
    std::ofstream fileHandle;
    dai::Pipeline pipeline;

    auto replayVideoNode = pipeline.create<dai::node::ReplayVideo>();
    replayVideoNode->setReplayVideoFile(path);
    replayVideoNode->setOutFrameType(dai::ImgFrame::Type::NV12);
    replayVideoNode->setLoop(false);
    replayVideoNode->setFps(properties.frameRate);

    auto imageManipNode = pipeline.create<dai::node::ImageManip>();
    imageManipNode->initialConfig->setOutputSize(1280, 640, dai::ImageManipConfig::ResizeMode::CENTER_CROP);
    imageManipNode->setMaxOutputFrameSize(1280 * 640 * 3);

    auto videoEncoderNode = pipeline.create<dai::node::VideoEncoder>();
    videoEncoderNode->setProfile(properties.profile);
    videoEncoderNode->setBitrate(properties.bitrate);
    videoEncoderNode->setQuality(properties.quality);
    videoEncoderNode->setLossless(properties.lossless);
    videoEncoderNode->setFrameRate(properties.frameRate);
    videoEncoderNode->setRateControlMode(properties.rateCtrlMode);

    auto videoSaver = pipeline.create<VideoSaver>(encodedPath);

    replayVideoNode->out.link(imageManipNode->inputImage);
    imageManipNode->out.link(videoEncoderNode->input);
    videoEncoderNode->out.link(videoSaver->inputs["data"]);

    pipeline.start();
    while(pipeline.isRunning() && videoSaver->isRunning()) {
    }
}

TEST_CASE("Test VideoEncoder node H264_HIGH") {
    std::filesystem::path path(VIDEO_PATH);
    REQUIRE(std::filesystem::exists(path));

    dai::VideoEncoderProperties properties;
    properties.profile = dai::VideoEncoderProperties::Profile::H264_HIGH;
    std::filesystem::path encodedPath = path.parent_path() / (path.stem().string() + "encoded" + path.extension().string());

    // Test bitrate setting
    properties.frameRate = 25;
    properties.bitrate = 1000000;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize1 = std::filesystem::file_size(encodedPath);
    double psnr1 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    properties.bitrate = 2500000;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize2 = std::filesystem::file_size(encodedPath);
    double psnr2 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    REQUIRE(psnr1 <= psnr2 + PSNR_TOLERANCE_DB);
    REQUIRE(encodedFileSize1 < encodedFileSize2);

    // Test VBR mode
    properties.bitrate = 0;
    properties.rateCtrlMode = dai::VideoEncoderProperties::RateControlMode::VBR;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize = std::filesystem::file_size(encodedPath);
    double psnr = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    // PSNR Bellow 30 dB indicates significant degredation
    REQUIRE(psnr > 30.0);
    REQUIRE(encodedFileSize > 0);

    // Clear the encoded video file
    std::filesystem::remove(encodedPath);
}

TEST_CASE("Test VideoEncoder node H264_MAIN") {
    std::filesystem::path path(VIDEO_PATH);
    REQUIRE(std::filesystem::exists(path));

    dai::VideoEncoderProperties properties;
    properties.profile = dai::VideoEncoderProperties::Profile::H264_MAIN;
    std::filesystem::path encodedPath = path.parent_path() / (path.stem().string() + "encoded" + path.extension().string());

    // Test bitrate setting
    properties.frameRate = 25;
    properties.bitrate = 1000000;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize1 = std::filesystem::file_size(encodedPath);
    double psnr1 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    properties.bitrate = 2500000;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize2 = std::filesystem::file_size(encodedPath);
    double psnr2 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    REQUIRE(psnr1 <= psnr2 + PSNR_TOLERANCE_DB);
    REQUIRE(encodedFileSize1 < encodedFileSize2);

    // Test VBR mode
    properties.bitrate = 0;
    properties.rateCtrlMode = dai::VideoEncoderProperties::RateControlMode::VBR;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize = std::filesystem::file_size(encodedPath);
    double psnr = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    // PSNR Bellow 30 dB indicates significant degredation
    REQUIRE(psnr > 30.0);
    REQUIRE(encodedFileSize > 0);

    // Clear the encoded video file
    std::filesystem::remove(encodedPath);
}

TEST_CASE("Test VideoEncoder node H264_BASELINE") {
    std::filesystem::path path(VIDEO_PATH);
    REQUIRE(std::filesystem::exists(path));

    dai::VideoEncoderProperties properties;
    properties.profile = dai::VideoEncoderProperties::Profile::H264_BASELINE;
    std::filesystem::path encodedPath = path.parent_path() / (path.stem().string() + "encoded" + path.extension().string());

    // Test bitrate setting
    properties.frameRate = 25;
    properties.bitrate = 1000000;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize1 = std::filesystem::file_size(encodedPath);
    double psnr1 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    properties.bitrate = 2500000;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize2 = std::filesystem::file_size(encodedPath);
    double psnr2 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    REQUIRE(psnr1 <= psnr2 + PSNR_TOLERANCE_DB);
    REQUIRE(encodedFileSize1 < encodedFileSize2);

    // Test VBR mode
    properties.bitrate = 0;
    properties.rateCtrlMode = dai::VideoEncoderProperties::RateControlMode::VBR;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize = std::filesystem::file_size(encodedPath);
    double psnr = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    // PSNR Bellow 30 dB indicates significant degredation
    REQUIRE(psnr > 30.0);
    REQUIRE(encodedFileSize > 0);

    // Clear the encoded video file
    std::filesystem::remove(encodedPath);
}

TEST_CASE("Test VideoEncoder node H265_MAIN") {
    std::filesystem::path path(VIDEO_PATH);
    REQUIRE(std::filesystem::exists(path));

    dai::VideoEncoderProperties properties;
    properties.profile = dai::VideoEncoderProperties::Profile::H265_MAIN;
    std::filesystem::path encodedPath = path.parent_path() / (path.stem().string() + "encoded" + path.extension().string());

    // Test bitrate setting
    properties.frameRate = 25;
    properties.bitrate = 1000000;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize1 = std::filesystem::file_size(encodedPath);
    double psnr1 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    properties.bitrate = 2500000;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize2 = std::filesystem::file_size(encodedPath);
    double psnr2 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    REQUIRE(psnr1 <= psnr2 + PSNR_TOLERANCE_DB);
    REQUIRE(encodedFileSize1 < encodedFileSize2);

    // Test VBR mode
    properties.bitrate = 0;
    properties.rateCtrlMode = dai::VideoEncoderProperties::RateControlMode::VBR;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize = std::filesystem::file_size(encodedPath);
    double psnr = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    // Clear the encoded video file
    std::filesystem::remove(encodedPath);
}

TEST_CASE("Test VideoEncoder node MJPEG") {
    dai::Platform platform;
    {
        std::shared_ptr<dai::Device> device = std::make_shared<dai::Device>();
        platform = device->getPlatform();
    }

    std::filesystem::path path(VIDEO_PATH);
    REQUIRE(std::filesystem::exists(path));

    dai::VideoEncoderProperties properties;
    properties.profile = dai::VideoEncoderProperties::Profile::MJPEG;
    std::filesystem::path encodedPath = path.parent_path() / (path.stem().string() + "encoded" + path.extension().string());

    // Test quality setting
    properties.frameRate = 25;
    properties.quality = 50;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize1 = std::filesystem::file_size(encodedPath);
    double psnr1 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    properties.quality = 100;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize2 = std::filesystem::file_size(encodedPath);
    double psnr2 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    // Skip the following tests when using RVC4 - TO DO: Fix this when RVC4 is updated and quality actually affects something
    if(platform == dai::Platform::RVC4) {
        return;
    }

    REQUIRE(psnr1 <= psnr2 + PSNR_TOLERANCE_DB);
    REQUIRE(encodedFileSize1 < encodedFileSize2);

    // Test lossless mode
    properties.lossless = true;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    auto encodedFileSize3 = std::filesystem::file_size(encodedPath);
    double psnr3 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    REQUIRE(psnr2 <= psnr3 + PSNR_TOLERANCE_DB);
    REQUIRE(encodedFileSize2 < encodedFileSize3);

    // Clear the encoded video file
    std::filesystem::remove(encodedPath);
}

TEST_CASE("Test VideoEncoder H264 & H265 profiles comparison") {
    std::filesystem::path path(VIDEO_PATH);
    REQUIRE(std::filesystem::exists(path));

    dai::VideoEncoderProperties properties;
    std::filesystem::path encodedPath = path.parent_path() / (path.stem().string() + "encoded" + path.extension().string());

    // Compare psnr and file sizes between different H264 & H265 profiles
    properties.frameRate = 25;
    properties.bitrate = 1000000;

    properties.profile = dai::VideoEncoderProperties::Profile::H265_MAIN;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    double psnr1 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    properties.profile = dai::VideoEncoderProperties::Profile::H264_HIGH;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    double psnr2 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    properties.profile = dai::VideoEncoderProperties::Profile::H264_MAIN;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    double psnr3 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    properties.profile = dai::VideoEncoderProperties::Profile::H264_BASELINE;
    recordEncodedVideo(path, encodedPath, properties);
    REQUIRE(std::filesystem::exists(encodedPath));
    double psnr4 = calculateEncodedVideoPSNR(VIDEO_PATH, encodedPath);

    // In general PSNR values should be in the following order: H265_MAIN > H264_HIGH > H264_MAIN > H264_BASELINE
    REQUIRE(psnr1 + PSNR_TOLERANCE_DB >= psnr2);
    REQUIRE(psnr2 + PSNR_TOLERANCE_DB >= psnr3);
    REQUIRE(psnr3 + PSNR_TOLERANCE_DB >= psnr4);

    // Clear the encoded video file
    std::filesystem::remove(encodedPath);
}

TEST_CASE("Test VideoEncoder node RVC4 4000x3000 noise frames") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) {
        SKIP("The test covers the RVC4 VideoEncoder implementation");
    }

    const auto profile = GENERATE(dai::VideoEncoderProperties::Profile::H264_MAIN, dai::VideoEncoderProperties::Profile::H265_MAIN);
    CAPTURE(profile);

    constexpr unsigned int width = 4000;
    constexpr unsigned int height = 3000;
    constexpr unsigned int numFrames = 4;

    auto encoder = pipeline.create<dai::node::VideoEncoder>();
    encoder->setDefaultProfilePreset(30.0f, profile);
    encoder->setKeyframeFrequency(2);
    encoder->input.setBlocking(true);
    encoder->input.setMaxSize(numFrames);
    auto inputQueue = encoder->input.createInputQueue(numFrames, true);
    auto outputQueue = encoder->out.createOutputQueue(numFrames, false);

    std::vector<std::uint8_t> noise(width * height * 3 / 2);
    cv::Mat noiseView(1, static_cast<int>(noise.size()), CV_8UC1, noise.data());
    cv::RNG(1).fill(noiseView, cv::RNG::UNIFORM, 0, 256);

    pipeline.start();
    const auto start = std::chrono::steady_clock::now();
    for(unsigned int i = 0; i < numFrames; ++i) {
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setType(dai::ImgFrame::Type::NV12);
        frame->setSize(width, height);
        frame->setData(noise);
        frame->setSequenceNum(i);
        frame->setTimestamp(start + std::chrono::milliseconds(33 * i));
        frame->setTimestampDevice(start + std::chrono::milliseconds(33 * i));
        inputQueue->send(frame);
    }

    unsigned int received = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
    while(received < numFrames && std::chrono::steady_clock::now() < deadline) {
        bool timedOut = false;
        auto encoded =
            outputQueue->get<dai::EncodedFrame>(std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()), timedOut);
        if(timedOut || encoded == nullptr) {
            break;
        }
        ++received;
    }
    pipeline.stop();
    pipeline.wait();

    REQUIRE(received == numFrames);
}
