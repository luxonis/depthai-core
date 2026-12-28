#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>
#include <fstream>
#include <iostream>
#include <opencv2/opencv.hpp>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/EncodedFrame.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/pipeline/node/VideoEncoder.hpp"
#include "depthai/properties/VideoEncoderProperties.hpp"

static cv::Mat nv12ToFullRangeBgr(dai::ImgFrame& nv12) {
    const int width = static_cast<int>(nv12.getWidth()), height = static_cast<int>(nv12.getHeight());
    const cv::Mat planes = nv12.getFrame();
    cv::Mat chroma, bgr;
    cv::resize(planes.rowRange(height, height * 3 / 2).reshape(2), chroma, cv::Size(width, height), 0, 0, cv::INTER_NEAREST);
    const std::vector<cv::Mat> inputs{planes.rowRange(0, height), chroma};
    cv::Mat yCrCb(height, width, CV_8UC3);
    cv::mixChannels(inputs, std::vector<cv::Mat>{yCrCb}, {0, 0, 2, 1, 1, 2});
    cv::cvtColor(yCrCb, bgr, cv::COLOR_YCrCb2BGR);
    return bgr;
}

TEST_CASE("OLD_OUTPUT") {
    dai::Pipeline pipeline;
    auto camNode = pipeline.create<dai::node::Camera>()->build();
    auto camOut = camNode->requestOutput({640, 480}, dai::ImgFrame::Type::NV12);
    auto encNode = pipeline.create<dai::node::VideoEncoder>();
    camOut->link(encNode->input);

    encNode->setProfile(dai::VideoEncoderProperties::Profile::H264_MAIN);

    auto outputQueue = encNode->bitstream.createOutputQueue();
    pipeline.start();
    for(int i = 0; i < 100; ++i) {
        REQUIRE_NOTHROW(outputQueue->get<dai::ImgFrame>());
    }
}

TEST_CASE("JPEG_ENCODING_LOSSLESS") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC4) {
        return;
    }

    auto camNode = pipeline.create<dai::node::Camera>()->build();
    auto camOut = camNode->requestOutput({640, 480}, dai::ImgFrame::Type::NV12);
    auto encNode = pipeline.create<dai::node::VideoEncoder>();
    camOut->link(encNode->input);

    dai::VideoEncoderProperties::Profile profile = dai::VideoEncoderProperties::Profile::MJPEG;
    unsigned int quality = 30;
    bool lossless = true;
    unsigned int bitrate = 0;

    encNode->setProfile(profile);
    encNode->setBitrate(bitrate);
    encNode->setQuality(quality);
    encNode->setLossless(lossless);
    encNode->setKeyframeFrequency(30);

    auto outputQueue = encNode->out.createOutputQueue();
    auto camOutputQueue = camOut->createOutputQueue();
    pipeline.start();
    const auto encodedPath = std::filesystem::temp_directory_path() / "depthai_encoded_frame_lossless_test.jpg";
    struct TempFileGuard {
        std::filesystem::path path;
        ~TempFileGuard() {
            std::error_code ec;
            std::filesystem::remove(path, ec);
        }
    } tempGuard{encodedPath};

    for(int i = 0; i < 100; ++i) {
        auto encfrm = outputQueue->get<dai::EncodedFrame>();
        auto origFrame = camOutputQueue->get<dai::ImgFrame>();
        for(int syncTries = 0; syncTries < 16 && origFrame->getSequenceNum() != encfrm->getSequenceNum(); ++syncTries) {
            if(origFrame->getSequenceNum() < encfrm->getSequenceNum()) {
                origFrame = camOutputQueue->get<dai::ImgFrame>();
            } else {
                encfrm = outputQueue->get<dai::EncodedFrame>();
            }
        }
        REQUIRE(origFrame->getSequenceNum() == encfrm->getSequenceNum());
        REQUIRE(encfrm->getProfile() == dai::EncodedFrame::Profile::JPEG);
        REQUIRE(encfrm->getLossless() == true);
        REQUIRE(encfrm->getQuality() == 30);

        {
            std::ofstream fileStream(encodedPath, std::ios::binary | std::ios::trunc);
            REQUIRE(fileStream.is_open());
            fileStream.write(reinterpret_cast<const char*>(encfrm->getData().data()), static_cast<std::streamsize>(encfrm->getData().size()));
            REQUIRE(fileStream.good());
        }

        cv::VideoCapture encodedCapture(encodedPath.string(), cv::CAP_FFMPEG);
        cv::Mat encodedFrame;
        REQUIRE(encodedCapture.read(encodedFrame));
        const cv::Mat originalFrame = nv12ToFullRangeBgr(*origFrame);
        REQUIRE(encodedFrame.size() == originalFrame.size());
        REQUIRE(encodedFrame.type() == originalFrame.type());
        REQUIRE(cv::norm(originalFrame, encodedFrame, cv::NORM_INF) <= 4.0);
    }
}

TEST_CASE("JPEG_ENCODING_LOSSY") {
    dai::Pipeline pipeline;
    auto camNode = pipeline.create<dai::node::Camera>()->build();
    auto camOut = camNode->requestOutput({640, 480}, dai::ImgFrame::Type::NV12);
    auto encNode = pipeline.create<dai::node::VideoEncoder>();
    camOut->link(encNode->input);

    dai::VideoEncoderProperties::Profile profile = dai::VideoEncoderProperties::Profile::MJPEG;
    unsigned int quality = 30;
    bool lossless = false;
    unsigned int bitrate = 0;

    encNode->setProfile(profile);
    encNode->setBitrate(bitrate);
    encNode->setQuality(quality);
    encNode->setLossless(lossless);
    encNode->setKeyframeFrequency(30);

    auto outputQueue = encNode->out.createOutputQueue();
    pipeline.start();
    for(int i = 0; i < 100; ++i) {
        auto encfrm = outputQueue->get<dai::EncodedFrame>();
        REQUIRE(encfrm->getProfile() == dai::EncodedFrame::Profile::JPEG);
        REQUIRE(encfrm->getLossless() == false);
        REQUIRE(encfrm->getQuality() == 30);
    }
}

TEST_CASE("AVC_ENCODING") {
    dai::Pipeline pipeline;
    auto camNode = pipeline.create<dai::node::Camera>()->build();
    auto camOut = camNode->requestOutput({640, 480}, dai::ImgFrame::Type::NV12);
    auto encNode = pipeline.create<dai::node::VideoEncoder>();
    camOut->link(encNode->input);

    dai::VideoEncoderProperties::Profile profile = dai::VideoEncoderProperties::Profile::H264_HIGH;
    unsigned int quality = 30;
    bool lossless = false;
    unsigned int bitrate = 8500000;

    encNode->setProfile(profile);
    encNode->setBitrate(bitrate);
    encNode->setQuality(quality);
    encNode->setLossless(lossless);
    encNode->setKeyframeFrequency(30);

    auto outputQueue = encNode->out.createOutputQueue();
    pipeline.start();
    for(int i = 0; i < 100; ++i) {
        auto encfrm = outputQueue->get<dai::EncodedFrame>();
        REQUIRE(encfrm->getProfile() == dai::EncodedFrame::Profile::AVC);
        REQUIRE(encfrm->getLossless() == false);
        if(i % 30 == 0) REQUIRE(encfrm->getFrameType() == dai::EncodedFrame::FrameType::I);
        REQUIRE(encfrm->getQuality() == 30);
        REQUIRE(encfrm->getBitrate() == 8500000);
    }
}

TEST_CASE("HEVC_ENCODING") {
    dai::Pipeline pipeline;
    auto camNode = pipeline.create<dai::node::Camera>()->build();
    auto camOut = camNode->requestOutput({640, 480}, dai::ImgFrame::Type::NV12);
    auto encNode = pipeline.create<dai::node::VideoEncoder>();
    camOut->link(encNode->input);

    dai::VideoEncoderProperties::Profile profile = dai::VideoEncoderProperties::Profile::H265_MAIN;
    unsigned int quality = 30;
    bool lossless = false;
    unsigned int bitrate = 8500000;

    encNode->setProfile(profile);
    encNode->setBitrate(bitrate);
    encNode->setQuality(quality);
    encNode->setLossless(lossless);
    encNode->setKeyframeFrequency(30);

    auto outputQueue = encNode->out.createOutputQueue();
    pipeline.start();
    for(int i = 0; i < 100; ++i) {
        auto encfrm = outputQueue->get<dai::EncodedFrame>();
        REQUIRE(encfrm->getProfile() == dai::EncodedFrame::Profile::HEVC);
        REQUIRE(encfrm->getLossless() == false);
        if(i % 30 == 0) REQUIRE(encfrm->getFrameType() == dai::EncodedFrame::FrameType::I);
        REQUIRE(encfrm->getQuality() == 30);
        REQUIRE(encfrm->getBitrate() == 8500000);
    }
}
