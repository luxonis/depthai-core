#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <opencv2/opencv.hpp>
#include <random>
#include <string>
#include <system_error>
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

namespace {

enum class InputTimestamps : std::uint8_t { DEVICE_AND_HOST, HOST_ONLY, NONE, GO_BACK };

constexpr unsigned int TIMESTAMP_TEST_FRAMES = 100;
constexpr float TIMESTAMP_TEST_FPS = 25.0f;
constexpr auto FRAME_TIMEOUT = std::chrono::seconds(10);

const char* toString(InputTimestamps timestamps) {
    switch(timestamps) {
        case InputTimestamps::DEVICE_AND_HOST:
            return "device and host timestamps";
        case InputTimestamps::HOST_ONLY:
            return "host timestamps only";
        case InputTimestamps::NONE:
            return "no timestamps";
        case InputTimestamps::GO_BACK:
            return "timestamps that go back";
    }
    return "unknown";
}

struct EncodedStream {
    unsigned int sent = 0;
    unsigned int frames = 0;
    std::uintmax_t bytes = 0;
    double psnr = 0.0;
};

std::vector<cv::Mat> loadVideoFrames(const std::filesystem::path& path, unsigned int count, cv::Size size) {
    cv::VideoCapture capture(path.string());
    REQUIRE(capture.isOpened());
    std::vector<cv::Mat> frames;
    cv::Mat frame;
    while(frames.size() < count && capture.read(frame)) {
        cv::Mat resized;
        cv::resize(frame, resized, size);
        frames.push_back(resized);
    }
    REQUIRE(frames.size() == count);
    return frames;
}

// A frame that the host makes, as an application does that creates ImgFrames itself, with the given timestamps
std::shared_ptr<dai::ImgFrame> makeHostFrame(const cv::Mat& image,
                                             int64_t sequenceNum,
                                             std::chrono::steady_clock::time_point timestamp,
                                             InputTimestamps timestamps) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setCvFrame(image, dai::ImgFrame::Type::NV12);
    frame->setSequenceNum(sequenceNum);
    if(timestamps != InputTimestamps::NONE) {
        frame->setTimestamp(timestamp);
    }
    if(timestamps == InputTimestamps::DEVICE_AND_HOST || timestamps == InputTimestamps::GO_BACK) {
        frame->setTimestampDevice(timestamp);
    }
    return frame;
}

// A stalled encoder stops taking input: the timeout lets the test fail instead of blocking in send()
unsigned int sendFrames(dai::InputQueue& queue, const std::vector<cv::Mat>& frames, float fps, InputTimestamps timestamps) {
    const auto start = std::chrono::steady_clock::time_point(std::chrono::seconds(1000));
    const auto interval = std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(1.0 / fps));
    for(size_t i = 0; i < frames.size(); ++i) {
        // The second half of the GO_BACK frames starts again at the timestamp of the first frame
        const size_t position = timestamps == InputTimestamps::GO_BACK ? i % (frames.size() / 2) : i;
        const auto frame = makeHostFrame(frames[i], static_cast<int64_t>(i), start + interval * static_cast<int64_t>(position), timestamps);
        const auto deadline = std::chrono::steady_clock::now() + FRAME_TIMEOUT;
        while(!queue.trySend(frame)) {
            if(std::chrono::steady_clock::now() > deadline) {
                return static_cast<unsigned int>(i);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    return static_cast<unsigned int>(frames.size());
}

unsigned int receiveFrames(dai::MessageQueue& queue, unsigned int count, const std::filesystem::path& encodedPath) {
    std::ofstream file(encodedPath, std::ios::binary);
    REQUIRE(file.is_open());
    unsigned int received = 0;
    while(received < count) {
        bool timedOut = false;
        auto encoded = queue.get<dai::EncodedFrame>(FRAME_TIMEOUT, timedOut);
        if(timedOut || encoded == nullptr) {
            break;
        }
        file.write(reinterpret_cast<const char*>(encoded->getData().data()), static_cast<std::streamsize>(encoded->getData().size()));
        ++received;
    }
    return received;
}

double averagePsnr(const std::vector<cv::Mat>& frames, const std::filesystem::path& encodedPath, unsigned int count) {
    cv::VideoCapture capture(encodedPath.string());
    REQUIRE(capture.isOpened());
    double psnrSum = 0.0;
    unsigned int decoded = 0;
    cv::Mat frame;
    while(decoded < count && capture.read(frame)) {
        psnrSum += cv::PSNR(frames[decoded], frame);
        ++decoded;
    }
    REQUIRE(decoded == count);
    return decoded > 0 ? psnrSum / decoded : 0.0;
}

EncodedStream encodeHostFrames(const std::vector<cv::Mat>& frames,
                               dai::VideoEncoderProperties::Profile profile,
                               float fps,
                               InputTimestamps timestamps,
                               const std::filesystem::path& encodedPath) {
    dai::Pipeline pipeline;
    auto encoder = pipeline.create<dai::node::VideoEncoder>();
    encoder->setDefaultProfilePreset(fps, profile);
    encoder->setBitrate(1000000);
    encoder->input.setBlocking(true);
    encoder->input.setMaxSize(4);
    auto inputQueue = encoder->input.createInputQueue(4, true);
    auto outputQueue = encoder->out.createOutputQueue(static_cast<unsigned int>(frames.size()), true);
    pipeline.start();

    EncodedStream stream;
    stream.sent = sendFrames(*inputQueue, frames, fps, timestamps);
    stream.frames = receiveFrames(*outputQueue, stream.sent, encodedPath);
    pipeline.stop();
    pipeline.wait();

    stream.bytes = std::filesystem::file_size(encodedPath);
    stream.psnr = averagePsnr(frames, encodedPath, stream.frames);
    return stream;
}

// Unique per run, so that test processes that run at the same time do not write the same file
class TemporaryEncodedFile {
   public:
    explicit TemporaryEncodedFile(const std::string& extension)
        : path(std::filesystem::temp_directory_path()
               / ("video_encoder_test_timestamps_" + std::to_string(std::random_device{}()) + "_"
                  + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + extension)) {}
    TemporaryEncodedFile(const TemporaryEncodedFile&) = delete;
    TemporaryEncodedFile& operator=(const TemporaryEncodedFile&) = delete;
    TemporaryEncodedFile(TemporaryEncodedFile&&) = delete;
    TemporaryEncodedFile& operator=(TemporaryEncodedFile&&) = delete;
    ~TemporaryEncodedFile() {
        std::error_code error;
        std::filesystem::remove(path, error);
    }
    const std::filesystem::path path;
};

void checkMatchesReference(const EncodedStream& stream, const EncodedStream& reference) {
    CAPTURE(stream.sent, stream.frames, reference.bytes, stream.bytes, reference.psnr, stream.psnr);
    REQUIRE(stream.frames == reference.frames);
    CHECK(stream.psnr >= reference.psnr - 0.5);
    CHECK(static_cast<double>(stream.bytes) >= 0.8 * static_cast<double>(reference.bytes));
    CHECK(static_cast<double>(stream.bytes) <= 1.25 * static_cast<double>(reference.bytes));
}

// Smooth, so that JPEG loses little, and different for every index
cv::Mat uniqueImage(cv::Size size, int index) {
    cv::Mat colors(6, 8, CV_8UC3), image;
    cv::RNG(index + 1).fill(colors, cv::RNG::UNIFORM, 64, 192);
    cv::resize(colors, image, size, 0, 0, cv::INTER_LINEAR);
    return image;
}

// The BGR image that a JPEG decoder gives for these NV12 planes: it reads them as full range, unlike getCvFrame
cv::Mat jpegColors(const std::shared_ptr<dai::ImgFrame>& nv12, cv::Rect crop) {
    const int width = static_cast<int>(nv12->getWidth()), height = static_cast<int>(nv12->getHeight());
    const cv::Mat planes = nv12->getFrame();
    cv::Mat chroma, bgr;
    cv::resize(planes.rowRange(height, height * 3 / 2).reshape(2), chroma, cv::Size(width, height), 0, 0, cv::INTER_LINEAR);
    const std::vector<cv::Mat> inputs{planes.rowRange(0, height), chroma};
    cv::Mat yCrCb(height, width, CV_8UC3);
    cv::mixChannels(inputs, std::vector<cv::Mat>{yCrCb}, {0, 0, 2, 1, 1, 2});
    cv::cvtColor(yCrCb(crop), bgr, cv::COLOR_YCrCb2BGR);
    return bgr;
}

}  // namespace

TEST_CASE("Test VideoEncoder H264 & H265 with missing or wrong input timestamps") {
    // Without a device timestamp the RVC4 encoder used to give all frames the same presentation time: the rate control
    // then spent less than half of the bitrate and the quality dropped. Timestamps that go back stopped the encoder.
    // "No timestamps" frames still have the host timestamp of their creation, which is not a presentation time here:
    // the frames are made faster than the frame rate.
    std::filesystem::path path(VIDEO_PATH);
    REQUIRE(std::filesystem::exists(path));

    const auto profile = GENERATE(dai::VideoEncoderProperties::Profile::H264_MAIN, dai::VideoEncoderProperties::Profile::H265_MAIN);
    CAPTURE(profile);
    const auto frames = loadVideoFrames(path, TIMESTAMP_TEST_FRAMES, cv::Size(1280, 720));
    const TemporaryEncodedFile encoded(profile == dai::VideoEncoderProperties::Profile::H265_MAIN ? ".h265" : ".h264");
    const auto& encodedPath = encoded.path;

    const auto reference = encodeHostFrames(frames, profile, TIMESTAMP_TEST_FPS, InputTimestamps::DEVICE_AND_HOST, encodedPath);
    CAPTURE(reference.sent, reference.frames);
    REQUIRE(reference.frames == TIMESTAMP_TEST_FRAMES);
    REQUIRE(reference.psnr > 30.0);

    for(const auto timestamps : {InputTimestamps::HOST_ONLY, InputTimestamps::NONE, InputTimestamps::GO_BACK}) {
        CAPTURE(toString(timestamps));
        checkMatchesReference(encodeHostFrames(frames, profile, TIMESTAMP_TEST_FPS, timestamps, encodedPath), reference);
    }
}

TEST_CASE("Test VideoEncoder MJPEG frames contain the input frame with the same sequence number") {
    constexpr int numFrames = 30;
    constexpr float fps = 30.0f;
    const auto profile = GENERATE(dai::VideoEncoderProperties::Profile::MJPEG, dai::VideoEncoderProperties::Profile::JPEG_TURBO);
    const bool throughImageManip = GENERATE(false, true);
    dai::Pipeline pipeline;
    const bool isRvc4 = pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC4;
    const std::vector<cv::Size> sizes = (isRvc4 && profile == dai::VideoEncoderProperties::Profile::JPEG_TURBO)
                                            ? std::vector<cv::Size>{cv::Size(640, 480), cv::Size(644, 466), cv::Size(1920, 1080)}
                                            : std::vector<cv::Size>{cv::Size(640, 480), cv::Size(1920, 1080)};
    const auto size = GENERATE_COPY(from_range(sizes));
    CAPTURE(profile, size, throughImageManip);

    const cv::Rect crop = throughImageManip ? cv::Rect(cv::Point(32, 32), size) : cv::Rect(cv::Point(0, 0), size);
    const cv::Size inputSize(size.width + 2 * crop.x, size.height + 2 * crop.y);

    std::vector<cv::Mat> images;
    for(int i = 0; i < numFrames; ++i) images.push_back(uniqueImage(inputSize, i));

    auto encoder = pipeline.create<dai::node::VideoEncoder>();
    encoder->setDefaultProfilePreset(fps, profile);
    const bool testLosslessIgnored = (profile == dai::VideoEncoderProperties::Profile::JPEG_TURBO) && (size == cv::Size(640, 480)) && !throughImageManip;
    if(testLosslessIgnored) {
        encoder->setLossless(true);
    }
    encoder->input.setBlocking(true);
    auto* input = &encoder->input;
    if(throughImageManip) {
        auto manip = pipeline.create<dai::node::ImageManip>();
        manip->initialConfig->addCrop(crop.x, crop.y, crop.width, crop.height);
        manip->setMaxOutputFrameSize(size.area() * 3);
        manip->inputImage.setBlocking(true);
        manip->out.link(encoder->input);
        input = &manip->inputImage;
    }
    auto inputQueue = input->createInputQueue(4, true);
    auto outputQueue = encoder->out.createOutputQueue(numFrames, true);
    pipeline.start();
    if(!isRvc4 && profile == dai::VideoEncoderProperties::Profile::JPEG_TURBO) {
        CHECK(encoder->getProfile() == dai::VideoEncoderProperties::Profile::MJPEG);
        if(testLosslessIgnored) {
            CHECK_FALSE(encoder->getLossless());
        }
    }
    REQUIRE(sendFrames(*inputQueue, images, fps, InputTimestamps::DEVICE_AND_HOST) == numFrames);

    for(int i = 0; i < numFrames; ++i) {
        CAPTURE(i);
        bool timedOut = false;
        const auto encoded = outputQueue->get<dai::EncodedFrame>(FRAME_TIMEOUT, timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(encoded->getSequenceNum() == i);
        if(testLosslessIgnored) {
            CHECK_FALSE(encoded->lossless);
        }
        const auto jpeg = encoded->getData();
        const cv::Mat decoded = cv::imdecode(cv::Mat(1, static_cast<int>(jpeg.size()), CV_8UC1, jpeg.data()), cv::IMREAD_COLOR);
        REQUIRE(decoded.size() == size);
        const cv::Mat expected = jpegColors(makeHostFrame(images[i], i, {}, InputTimestamps::NONE), crop);
        CHECK(cv::PSNR(decoded, expected) > 30.0);
    }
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
