#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <vector>

#include "depthai/depthai.hpp"

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include <opencv2/imgcodecs.hpp>
#endif

namespace {
using namespace std::chrono_literals;
using Profile = dai::VideoEncoderProperties::Profile;
using FrameType = dai::EncodedFrame::FrameType;
using Type = dai::ImgFrame::Type;
constexpr unsigned width = 640, height = 360;

std::shared_ptr<dai::ImgFrame> pattern(Type type, int sequence) {
    // Tight rows, including a height not divisible by 16. The bright half changes sides every frame.
    std::vector<uint8_t> pixels(width * height * (type == Type::NV16 ? 4 : 3) / 2, 128);
    for(unsigned y = 0; y < height; ++y) {
        auto row = pixels.begin() + y * width;
        std::fill_n(row, width / 2, sequence % 2 ? 200 : 32);
        std::fill_n(row + width / 2, width / 2, sequence % 2 ? 32 : 200);
    }
    auto image = std::make_shared<dai::ImgFrame>();
    image->setType(type).setSize(width, height).setInstanceNum(3);
    image->setSequenceNum(sequence);
    image->setTimestamp(std::chrono::steady_clock::now());
    image->setData(std::move(pixels));
    return image;
}
}  // namespace

TEST_CASE("VideoEncoder frame mode survives pipeline serialization") {
    using Mode = dai::VideoEncoderProperties::FrameMode;
    const auto mode = GENERATE(Mode::AUTO, Mode::SINGLE, Mode::PAIRED);
    auto encoder = dai::node::VideoEncoder::create();
    REQUIRE(encoder->getFrameMode() == Mode::AUTO);
    encoder->setFrameMode(mode);
    encoder->setDefaultProfilePreset(50, Profile::H264_HIGH);
    REQUIRE(encoder->getFrameMode() == mode);
    std::vector<std::uint8_t> data;
    encoder->getProperties().serialize(data, dai::SerializationType::LIBNOP);
    dai::VideoEncoderProperties props;
    REQUIRE(dai::utility::deserialize(data, props));
    REQUIRE(props.frameMode == mode);
    REQUIRE(props.profile == Profile::H264_HIGH);
    REQUIRE(props.frameRate == 50);
    REQUIRE(props.keyframeFrequency == 50);
}

TEST_CASE("VideoEncoder preserves host frames on both outputs") {
    const auto profile = GENERATE(Profile::H264_HIGH, Profile::H265_MAIN, Profile::MJPEG);
    const auto type = profile == Profile::H265_MAIN ? Type::NV16 : Type::NV12;
    const auto codec = profile == Profile::H264_HIGH   ? dai::EncodedFrame::Profile::AVC
                       : profile == Profile::H265_MAIN ? dai::EncodedFrame::Profile::HEVC
                                                       : dai::EncodedFrame::Profile::JPEG;
    CAPTURE(profile, type);
    dai::Pipeline pipeline;
    auto encoder = pipeline.create<dai::node::VideoEncoder>();
    encoder->setDefaultProfilePreset(30, profile);
    encoder->setKeyframeFrequency(4);
    encoder->setNumFramesPool(2);
    auto input = encoder->input.createInputQueue();
    auto out = encoder->out.createOutputQueue();
    auto bitstream = encoder->bitstream.createOutputQueue();
    pipeline.start();
    for(int i = 0; i < 9; ++i) {
        CAPTURE(i);
        auto image = pattern(type, 100 + i);
        input->send(image);
        bool timedOut = false;
        auto packet = out->get<dai::EncodedFrame>(5s, timedOut);
        REQUIRE(packet);
        auto raw = bitstream->get<dai::ImgFrame>(5s, timedOut);
        REQUIRE(raw);
        REQUIRE(raw->getType() == Type::BITSTREAM);
        REQUIRE(packet->getProfile() == codec);
        REQUIRE(packet->getWidth() == width);
        REQUIRE(packet->getHeight() == height);
        REQUIRE(packet->getSequenceNum() == image->getSequenceNum());
        REQUIRE(packet->getTimestamp() == image->getTimestamp());
        REQUIRE(packet->getInstanceNum() == image->getInstanceNum());
        REQUIRE(raw->getSequenceNum() == image->getSequenceNum());
        REQUIRE(raw->getTimestamp() == image->getTimestamp());
        const auto bytes = packet->getData();
        const auto legacy = raw->getData();
        REQUIRE(bytes.size() > 5);
        REQUIRE(packet->frameSize == bytes.size());
        REQUIRE(std::equal(bytes.begin(), bytes.end(), legacy.begin(), legacy.end()));
        REQUIRE(packet->getFrameType() == ((profile == Profile::MJPEG || i % 4 == 0) ? FrameType::I : FrameType::P));
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
        if(profile == Profile::MJPEG) {
            auto decoded = cv::imdecode(std::vector<uint8_t>(bytes.begin(), bytes.end()), cv::IMREAD_GRAYSCALE);
            REQUIRE(decoded.cols == width);
            REQUIRE(decoded.rows == height);
            REQUIRE(std::abs(decoded.at<uint8_t>(height - 1, 16) - (i % 2 ? 200 : 32)) < 10);
            REQUIRE(std::abs(decoded.at<uint8_t>(height - 1, width - 16) - (i % 2 ? 32 : 200)) < 10);
        }
#endif
    }
}

TEST_CASE("A camera preview keeps its requested format alongside VideoEncoder") {
    dai::Pipeline pipeline;
    auto camera = pipeline.create<dai::node::Camera>()->build();
    auto image = camera->requestOutput({width, height}, Type::NV12, dai::ImgResizeMode::STRETCH, 30, false);
    auto preview = image->createOutputQueue(8, true);
    auto encoder = pipeline.create<dai::node::VideoEncoder>();
    encoder->setDefaultProfilePreset(30, Profile::H265_MAIN);
    image->link(encoder->input);
    auto out = encoder->out.createOutputQueue(8, true);
    pipeline.start();
    for(unsigned i = 0; i < 10; ++i) {
        bool timedOut = false;
        auto frame = preview->get<dai::ImgFrame>(5s, timedOut);
        REQUIRE(frame);
        auto packet = out->get<dai::EncodedFrame>(5s, timedOut);
        REQUIRE(packet);
        REQUIRE(frame->getType() == Type::NV12);
        REQUIRE(frame->getData().size() >= width * height * 3 / 2);
        REQUIRE(packet->getSequenceNum() == frame->getSequenceNum());
        REQUIRE(packet->getTimestampDevice() == frame->getTimestampDevice());
        REQUIRE(packet->getInstanceNum() == frame->getInstanceNum());
        REQUIRE(packet->getWidth() == width);
        REQUIRE(packet->getHeight() == height);
        REQUIRE(packet->getProfile() == dai::EncodedFrame::Profile::HEVC);
        REQUIRE(packet->getData().size() == packet->frameSize);
        REQUIRE(packet->frameSize > 5u);
    }
}
