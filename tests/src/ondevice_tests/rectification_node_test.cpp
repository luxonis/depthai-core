#include <algorithm>
#include <array>
#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <string>
#include <thread>

#include "depthai/depthai.hpp"
#include "depthai/utility/RectificationAlpha.hpp"

#if defined(DEPTHAI_HAVE_OPENCV_SUPPORT)
    #include <opencv2/calib3d.hpp>
    #include <opencv2/core.hpp>
    #include <opencv2/imgproc.hpp>
#endif

namespace {

std::shared_ptr<dai::ImgFrame> receive(const std::shared_ptr<dai::MessageQueue>& queue) {
    bool timedOut = false;
    auto frame = queue->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(frame);
    return frame;
}

}  // namespace

#if defined(DEPTHAI_HAVE_OPENCV_SUPPORT)
TEST_CASE("Hardware warp rectification preserves affine pixel centers", "[Rectification][ondevice]") {
    const int width = GENERATE(640, 1280);
    const int height = width * 5 / 8;
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) SKIP("Requires the RVC4 hardware warp");
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setBackend(dai::Backend::HW);
    const std::array<std::shared_ptr<dai::InputQueue>, 2> inputs = {rectify->input1.createInputQueue(), rectify->input2.createInputQueue()};
    const std::array<std::shared_ptr<dai::MessageQueue>, 2> outputs = {rectify->output1.createOutputQueue(), rectify->output2.createOutputQueue()};
    const std::array<cv::Point, 3> points = {cv::Point(80, 80), cv::Point(width / 2, height / 2), cv::Point(width - 80, height - 80)};
    cv::Mat pixels(height, width, CV_8UC1, cv::Scalar(0));
    for(const auto& point : points) cv::circle(pixels, point, 5, cv::Scalar(255), -1);
    cv::GaussianBlur(pixels, pixels, cv::Size(), 2.0);
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    pipeline.start();
    for(int side = 0; side < 2; ++side) {
        const float scale = side == 0 ? 1.f : 2.5f;
        const std::array<std::array<float, 3>, 3> intrinsic = {{{500 * scale, 0, width / 2.f}, {0, 500 * scale, height / 2.f}, {0, 0, 1}}};
        const dai::Extrinsics extrinsics(identity, {side * 75.f, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        dai::ImgTransformation transformation(width, height, intrinsic, dai::CameraModel::Perspective, {1e-6f, 0, 0, 0, 0, 0, 0, 0}, extrinsics);
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(pixels, dai::ImgFrame::Type::GRAY8);
        frame->setTransformation(transformation);
        inputs[side]->send(frame);
    }
    for(int side = 0; side < 2; ++side) {
        const auto frame = receive(outputs[side]);
        const auto image = frame->getCvFrame();
        const float scale = side == 0 ? 1.f : 2.5f;
        for(const auto& point : points) {
            const int x = static_cast<int>(width / 2.f + (point.x - width / 2.f) / scale);
            const int y = static_cast<int>(height / 2.f + (point.y - height / 2.f) / scale);
            const auto moments = cv::moments(image(cv::Rect(x - 3, y - 3, 7, 7)));
            REQUIRE(moments.m00 > 0);
            REQUIRE(moments.m10 / moments.m00 == Catch::Approx(3.0).margin(0.08));
            REQUIRE(moments.m01 / moments.m00 == Catch::Approx(3.0).margin(0.08));
        }
    }
}

TEST_CASE("Host Rectification accepts live device camera streams", "[Rectification][ondevice]") {
    dai::Pipeline pipeline;
    const auto pairs = pipeline.getDefaultDevice()->getAvailableStereoPairs();
    if(pairs.empty()) SKIP("Requires a calibrated stereo pair");
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setRunOnHost(true);
    rectify->setBackend(dai::Backend::CPU).setAlphaScaling(0.5f);
    auto left = pipeline.create<dai::node::Camera>()->build(pairs.front().left);
    auto right = pipeline.create<dai::node::Camera>()->build(pairs.front().right);
    left->requestOutput({640, 400}, dai::ImgFrame::Type::GRAY8, dai::ImgResizeMode::CROP, 5.0f)->link(rectify->input1);
    right->requestOutput({640, 400}, dai::ImgFrame::Type::GRAY8, dai::ImgResizeMode::CROP, 5.0f)->link(rectify->input2);
    auto outputLeft = rectify->output1.createOutputQueue(1, false);
    auto outputRight = rectify->output2.createOutputQueue(1, false);
    pipeline.start();
    for(const auto& queue : {outputLeft, outputRight}) {
        const auto frame = receive(queue);
        REQUIRE(frame->getWidth() == 640);
        REQUIRE(frame->getHeight() == 400);
        REQUIRE(frame->validateTransformations());
    }
}

TEST_CASE("Rectification alpha scaling reaches device meshes and output intrinsics", "[Rectification][ondevice]") {
    const float alpha = GENERATE(0.f, 0.5f, 1.f);
    const auto backend = GENERATE(dai::Backend::HW, dai::Backend::CPU, dai::Backend::GPU);
    dai::Pipeline pipeline;
    // RVC2 has only the hardware warp: CPU and GPU fall back to AUTO.
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setAlphaScaling(alpha).setBackend(backend);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto outputLeft = rectify->output1.createOutputQueue();
    auto outputRight = rectify->output2.createOutputQueue();
    pipeline.start();
    const std::array<std::array<float, 3>, 3> intrinsic = {{{800, 0, 320}, {0, 800, 200}, {0, 0, 1}}};
    const std::vector<float> distortion = {-0.2f, 0, 0, 0, 0, 0, 0, 0};
    cv::Mat pixels(400, 640, CV_8UC1);
    for(int y = 0; y < pixels.rows; ++y)
        for(int x = 0; x < pixels.cols; ++x) pixels.at<uint8_t>(y, x) = x / 4;
    for(int side = 0; side < 2; ++side) {
        dai::ImgTransformation transformation(640, 400, intrinsic);
        transformation.setDistortionCoefficients(distortion);
        transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(pixels, dai::ImgFrame::Type::GRAY8);
        frame->setTransformation(transformation);
        (side == 0 ? left : right)->send(frame);
    }
    const cv::Mat camera = (cv::Mat_<float>(3, 3) << 800, 0, 320, 0, 800, 200, 0, 0, 1);
    const auto expectedIntrinsic = dai::impl::undistortionAlphaCameraMatrix(intrinsic, distortion, pixels.cols, pixels.rows, alpha);
    const cv::Mat target(3, 3, CV_32F, const_cast<float*>(expectedIntrinsic[0].data()));
    cv::Mat mapX, mapY, expected;
    cv::initUndistortRectifyMap(camera, distortion, cv::Mat::eye(3, 3, CV_32F), target, pixels.size(), CV_32FC1, mapX, mapY);
    cv::remap(pixels, expected, mapX, mapY, cv::INTER_LINEAR);
    for(auto& queue : {outputLeft, outputRight}) {
        auto output = receive(queue);
        const auto actual = output->transformation.getIntrinsicMatrix();
        for(int row = 0; row < 3; ++row)
            for(int col = 0; col < 3; ++col) REQUIRE(actual[row][col] == Catch::Approx(target.at<float>(row, col)).epsilon(0).margin(0.0002));
        const cv::Rect center(32, 32, 576, 336);
        REQUIRE(cv::norm(output->getCvFrame()(center), expected(center), cv::NORM_INF) <= 2);
    }
}
TEST_CASE("RVC4 GPU Rectification matches CPU Rectification", "[Rectification][ondevice]") {
    // 2560 -> 1280 moves sources more than 1023 px, past the 16-bit GPU maps, so the GPU uses float maps.
    // EVA does not resize, so AUTO then falls back to the GPU and must match the CPU too.
    const int inputWidth = GENERATE(640, 2560);
    const int inputHeight = inputWidth * 5 / 8;
    const int outputWidth = std::min(inputWidth, 1280);
    const int outputHeight = outputWidth * 5 / 8;
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) SKIP("Requires the RVC4 GPU");
    std::array<std::shared_ptr<dai::InputQueue>, 6> inputs;
    std::array<std::shared_ptr<dai::MessageQueue>, 6> outputs;
    const std::array<dai::Backend, 3> backends = {dai::Backend::GPU, dai::Backend::CPU, dai::Backend::AUTO};
    for(size_t node = 0; node < backends.size(); ++node) {
        auto rectify = pipeline.create<dai::node::Rectification>();
        rectify->setBackend(backends[node]).setOutputSize(outputWidth, outputHeight);
        inputs[node * 2] = rectify->input1.createInputQueue();
        inputs[node * 2 + 1] = rectify->input2.createInputQueue();
        outputs[node * 2] = rectify->output1.createOutputQueue();
        outputs[node * 2 + 1] = rectify->output2.createOutputQueue();
    }
    pipeline.start();
    cv::Mat pixels(inputHeight, inputWidth, CV_8UC1);
    for(int y = 0; y < pixels.rows; ++y)
        for(int x = 0; x < pixels.cols; ++x) pixels.at<uint8_t>(y, x) = static_cast<uint8_t>((x * 7 + y * 13) % 256);
    // The second focal length changes the maps, so the GPU uploads a new mesh.
    for(const float focalScale : {1.25f, 1.4f}) {
        const float focal = focalScale * static_cast<float>(inputWidth);
        const std::array<std::array<float, 3>, 3> intrinsic = {{{focal, 0, inputWidth / 2.f + 3}, {0, focal, inputHeight / 2.f - 2}, {0, 0, 1}}};
        for(int side = 0; side < 2; ++side) {
            dai::ImgTransformation transformation(inputWidth, inputHeight, intrinsic);
            transformation.setDistortionCoefficients({-0.25f, 0.08f, 0.001f, -0.001f, 0, 0, 0, 0});
            transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0.01f}, {0, 1, 0}, {-0.01f, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
            auto frame = std::make_shared<dai::ImgFrame>();
            frame->setCvFrame(pixels, dai::ImgFrame::Type::GRAY8);
            frame->setTransformation(transformation);
            for(int node = 0; node < 3; ++node) inputs[node * 2 + side]->send(frame);
        }
        for(int side = 0; side < 2; ++side) {
            const auto gpu = receive(outputs[side])->getCvFrame();
            const auto cpu = receive(outputs[2 + side])->getCvFrame();
            const auto automatic = receive(outputs[4 + side])->getCvFrame();
            REQUIRE(gpu.size() == cv::Size(outputWidth, outputHeight));
            // Not == 0: an OpenCV remap HAL on the device (KleidiCV, Carotene) is not bit-exact for float maps. The mean
            // still catches a systematic rounding bias.
            const auto matchesCpu = [&](const cv::Mat& image) {
                return cv::norm(image, cpu, cv::NORM_INF) <= 1 && cv::norm(image, cpu, cv::NORM_L1) / static_cast<double>(cpu.total()) < 0.01;
            };
            REQUIRE(matchesCpu(gpu));
            if(inputWidth != outputWidth) REQUIRE(matchesCpu(automatic));
        }
    }
}

TEST_CASE("RVC4 GPU, HW and CPU Rectification agree on color inputs", "[Rectification][ondevice]") {
    // YUV422i comes out as BGR888i (setCvFrame cannot encode it); BGR888i and NV12 keep their type.
    const auto [inputType, outputType] = GENERATE(std::make_pair(dai::ImgFrame::Type::YUV422i, dai::ImgFrame::Type::BGR888i),
                                                  std::make_pair(dai::ImgFrame::Type::BGR888i, dai::ImgFrame::Type::BGR888i),
                                                  std::make_pair(dai::ImgFrame::Type::NV12, dai::ImgFrame::Type::NV12));
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) SKIP("Requires the RVC4 GPU");
    std::array<std::shared_ptr<dai::InputQueue>, 6> inputs;
    std::array<std::shared_ptr<dai::MessageQueue>, 6> outputs;
    // EVA takes only 8-bit gray, so HW must fall back like AUTO and match the CPU.
    const std::array<dai::Backend, 3> backends = {dai::Backend::GPU, dai::Backend::CPU, dai::Backend::HW};
    for(size_t node = 0; node < backends.size(); ++node) {
        auto rectify = pipeline.create<dai::node::Rectification>();
        rectify->setBackend(backends[node]);
        inputs[node * 2] = rectify->input1.createInputQueue();
        inputs[node * 2 + 1] = rectify->input2.createInputQueue();
        outputs[node * 2] = rectify->output1.createOutputQueue();
        outputs[node * 2 + 1] = rectify->output2.createOutputQueue();
    }
    pipeline.start();
    std::vector<uint8_t> yuyv(640 * 400 * 2);
    cv::Mat bgr(400, 640, CV_8UC3);
    for(int y = 0; y < 400; ++y)
        for(int x = 0; x < 640; ++x) {
            yuyv[(y * 640 + x) * 2] = static_cast<uint8_t>((x * 7 + y * 13) % 256);
            yuyv[(y * 640 + x) * 2 + 1] = static_cast<uint8_t>(x % 2 ? 150 : 100);
            bgr.at<cv::Vec3b>(y, x) = {static_cast<uint8_t>((x * 7 + y * 13) % 256), static_cast<uint8_t>((x * 3) % 256), static_cast<uint8_t>((y * 5) % 256)};
        }
    const std::array<std::array<float, 3>, 3> intrinsic = {{{800, 0, 323}, {0, 800, 198}, {0, 0, 1}}};
    for(int side = 0; side < 2; ++side) {
        dai::ImgTransformation transformation(640, 400, intrinsic);
        transformation.setDistortionCoefficients({-0.25f, 0.08f, 0.001f, -0.001f, 0, 0, 0, 0});
        transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0.01f}, {0, 1, 0}, {-0.01f, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
        auto frame = std::make_shared<dai::ImgFrame>();
        if(inputType == dai::ImgFrame::Type::YUV422i) {
            frame->setType(dai::ImgFrame::Type::YUV422i);
            frame->setSize(640, 400);
            frame->fb.stride = 640 * 2;
            frame->setData(yuyv);
        } else {
            frame->setCvFrame(bgr, inputType);
        }
        frame->setTransformation(transformation);
        for(size_t node = 0; node < backends.size(); ++node) inputs[node * 2 + side]->send(frame);
    }
    const auto bytes = [](const std::shared_ptr<dai::ImgFrame>& frame) {
        return cv::Mat(1, static_cast<int>(frame->getData().size()), CV_8UC1, frame->getData().data());
    };
    for(int side = 0; side < 2; ++side) {
        const auto cpu = receive(outputs[2 + side]);
        REQUIRE(cpu->getType() == outputType);
        for(const auto& other : {receive(outputs[side]), receive(outputs[4 + side])}) {
            REQUIRE(other->getType() == outputType);
            REQUIRE(other->getData().size() == cpu->getData().size());
            REQUIRE(cv::norm(bytes(other), bytes(cpu), cv::NORM_INF) <= 1);
        }
    }
}

TEST_CASE("RVC4 GPU Rectification warns when it falls back for 16-bit input", "[Rectification][ondevice]") {
    dai::Pipeline pipeline;
    auto device = pipeline.getDefaultDevice();
    if(device->getPlatform() != dai::Platform::RVC4) SKIP("Requires the RVC4 GPU");
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setBackend(dai::Backend::GPU);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto output = rectify->output1.createOutputQueue();
    std::atomic<bool> warned{false};
    const int callback = device->addLogCallback([&](const dai::LogMessage& message) {
        if(message.payload.find("GPU backend supports only 8-bit") != std::string::npos) warned = true;
    });
    pipeline.start();
    const std::array<std::array<float, 3>, 3> intrinsic = {{{80, 0, 32}, {0, 80, 24}, {0, 0, 1}}};
    for(int side = 0; side < 2; ++side) {
        dai::ImgTransformation transformation(64, 48, intrinsic);
        transformation.setDistortionCoefficients({-0.1f, 0, 0, 0, 0});
        transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(cv::Mat(48, 64, CV_16UC1, cv::Scalar(1000)), dai::ImgFrame::Type::RAW16);
        frame->setTransformation(transformation);
        (side ? right : left)->send(frame);
    }
    REQUIRE(receive(output)->getType() == dai::ImgFrame::Type::RAW16);
    for(int retry = 0; retry < 20 && !warned; ++retry) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    device->removeLogCallback(callback);
    REQUIRE(warned);
}

TEST_CASE("RVC4 Rectification AUTO uses the hardware warp", "[Rectification][ondevice]") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) SKIP("Requires RVC4 EVA");
    std::array<std::shared_ptr<dai::InputQueue>, 6> inputs;
    std::array<std::shared_ptr<dai::MessageQueue>, 6> outputs;
    const std::array<dai::Backend, 3> backends = {dai::Backend::AUTO, dai::Backend::HW, dai::Backend::CPU};
    for(size_t node = 0; node < backends.size(); ++node) {
        auto rectify = pipeline.create<dai::node::Rectification>();
        rectify->setBackend(backends[node]);
        inputs[node * 2] = rectify->input1.createInputQueue();
        inputs[node * 2 + 1] = rectify->input2.createInputQueue();
        outputs[node * 2] = rectify->output1.createOutputQueue();
        outputs[node * 2 + 1] = rectify->output2.createOutputQueue();
    }
    pipeline.start();
    cv::Mat pixels(400, 640, CV_8UC1);
    for(int y = 0; y < pixels.rows; ++y)
        for(int x = 0; x < pixels.cols; ++x) pixels.at<uint8_t>(y, x) = static_cast<uint8_t>((x * 7 + y * 13) % 256);
    const std::array<std::array<float, 3>, 3> intrinsic = {{{800, 0, 323}, {0, 800, 198}, {0, 0, 1}}};
    for(int side = 0; side < 2; ++side) {
        dai::ImgTransformation transformation(640, 400, intrinsic);
        transformation.setDistortionCoefficients({-0.25f, 0.08f, 0.001f, -0.001f, 0, 0, 0, 0});
        transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0.01f}, {0, 1, 0}, {-0.01f, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(pixels, dai::ImgFrame::Type::GRAY8);
        frame->setTransformation(transformation);
        for(size_t node = 0; node < backends.size(); ++node) inputs[node * 2 + side]->send(frame);
    }
    // HW must differ from CPU (so it ran EVA, not a fallback), and AUTO must match HW.
    for(int side = 0; side < 2; ++side) {
        const auto automatic = receive(outputs[side])->getCvFrame();
        const auto hardware = receive(outputs[2 + side])->getCvFrame();
        const auto cpu = receive(outputs[4 + side])->getCvFrame();
        REQUIRE(cv::norm(automatic, hardware, cv::NORM_INF) == 0);
        REQUIRE(cv::norm(hardware, cpu, cv::NORM_INF) > 0);
    }
}

TEST_CASE("RVC2 Rectification preserves near-identity pixel centers", "[Rectification][ondevice]") {
    const int height = GENERATE(360, 400);
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC2) SKIP("Requires RVC2 warp hardware");
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setBackend(dai::Backend::HW);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto outputLeft = rectify->output1.createOutputQueue();
    auto outputRight = rectify->output2.createOutputQueue();
    const std::array<std::array<float, 3>, 3> intrinsic = {{{800, 0, 320}, {0, 800, height / 2.f}, {0, 0, 1}}};
    const std::array<cv::Point, 3> points = {cv::Point(80, 80), cv::Point(320, 180), cv::Point(560, 320)};
    cv::Mat pixels(height, 640, CV_8UC1, cv::Scalar(0));
    for(const auto& point : points) pixels.at<uint8_t>(point) = 255;
    pipeline.start();
    for(int side = 0; side < 2; ++side) {
        dai::ImgTransformation transformation(640, height, intrinsic);
        // A negligible distortion forces the warp path instead of the identity bypass.
        transformation.setDistortionCoefficients({1e-6f, 0, 0, 0, 0, 0, 0, 0});
        transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(pixels, dai::ImgFrame::Type::GRAY8);
        frame->setTransformation(transformation);
        (side == 0 ? left : right)->send(frame);
    }
    for(auto& queue : {outputLeft, outputRight}) {
        auto output = receive(queue);
        for(const auto& point : points) {
            const cv::Rect patch(point.x - 3, point.y - 3, 7, 7);
            const auto moments = cv::moments(output->getCvFrame()(patch));
            REQUIRE(moments.m00 > 0);
            REQUIRE(moments.m10 / moments.m00 == Catch::Approx(3.0).margin(0.05));
            REQUIRE(moments.m01 / moments.m00 == Catch::Approx(3.0).margin(0.05));
        }
    }
}

#endif

TEST_CASE("RVC2 Rectification follows changing input transformations", "[Rectification][ondevice]") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC2) SKIP("Requires RVC2");
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setBackend(dai::node::Rectification::Backend::HW);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto outputLeft = rectify->output1.createOutputQueue();
    auto outputRight = rectify->output2.createOutputQueue();
    pipeline.start();

    const std::array<std::array<float, 3>, 3> intrinsic = {{{800, 0, 640}, {0, 800, 400}, {0, 0, 1}}};
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for(int stage = 0; stage < 5; ++stage) {
        CAPTURE(stage);
        auto frame = [&](bool rightSide) {
            dai::ImgTransformation transformation(1280, 800, intrinsic);
            transformation.addCrop(!rightSide && stage > 0 ? 120 : 100, 50, 640, 400);
            dai::Extrinsics pose(identity, {rightSide ? 7.5f : 0.f, rightSide && stage == 3 ? 1.f : 0.f, 0}, dai::CameraBoardSocket::CAM_A);
            pose.specTranslation = {rightSide ? 15.f : 0.f, rightSide ? 3.f : 0.f, 0};
            pose.toDeviceId = "rectification-test-origin";
            if(rightSide && stage == 2) {
                const float angle = 0.08f;
                pose.rotationMatrix = {{std::cos(angle), -std::sin(angle), 0}, {std::sin(angle), std::cos(angle), 0}, {0, 0, 1}};
            }
            transformation.setExtrinsics(pose);
            if(stage == 4) transformation.setDistortionCoefficients({-0.1f, 0, 0, 0, 0, 0, 0, 0});
            auto image = std::make_shared<dai::ImgFrame>();
            image->setType(dai::ImgFrame::Type::RAW8);
            image->setSize(640, 400);
            image->setSourceSize(1280, 800);
            // The supplied geometry must take precedence over any calibration for these sockets.
            image->setInstanceNum(static_cast<int>(rightSide ? dai::CameraBoardSocket::CAM_E : dai::CameraBoardSocket::CAM_D));
            image->setSequenceNum(stage);
            image->setTransformation(transformation);
            std::vector<uint8_t> pixels(640 * 400);
            for(size_t index = 0; index < pixels.size(); ++index) pixels[index] = (index % 640) % 200;
            image->setData(pixels);
            return image;
        };
        auto inputLeft = frame(false);
        left->send(inputLeft);
        right->send(frame(true));
        auto actualLeft = receive(outputLeft);
        auto actualRight = receive(outputRight);
        const auto expectedIntrinsics = inputLeft->getTransformation().getIntrinsicMatrix();
        for(const auto& output : {actualLeft, actualRight}) {
            const auto actualIntrinsics = output->getTransformation().getIntrinsicMatrix();
            REQUIRE(output->getSequenceNum() == stage);
            REQUIRE(output->validateTransformations());
            for(int row = 0; row < 3; ++row)
                for(int col = 0; col < 3; ++col) {
                    REQUIRE(actualIntrinsics[row][col] == Catch::Approx(expectedIntrinsics[row][col]).margin(1e-4));
                }
            const auto expectedSourceSize = stage == 0 ? std::make_pair<size_t, size_t>(1280, 800) : std::make_pair<size_t, size_t>(640, 400);
            REQUIRE(output->getTransformation().getSourceSize() == expectedSourceSize);
        }
        if(stage < 2 || stage == 4) {
            const auto value = actualRight->getData()[100 * 640 + 100];
            float expected = stage == 0 ? 100 : 120;
            if(stage == 4) {
                const float x = (100.f - expectedIntrinsics[0][2]) / expectedIntrinsics[0][0];
                const float y = (100.f - expectedIntrinsics[1][2]) / expectedIntrinsics[1][1];
                expected = 800.f * x * (1.f - 0.1f * (x * x + y * y)) + 540.f;
            }
            REQUIRE(static_cast<int>(value) == Catch::Approx(expected).margin(2));
        }
        const auto relative = actualLeft->getTransformation().getExtrinsicsTransformationMatrixTo(actualRight->getTransformation());
        for(int row = 0; row < 3; ++row)
            for(int col = 0; col < 3; ++col) {
                REQUIRE(relative[row][col] == Catch::Approx(row == col ? 1 : 0).margin(1e-4));
            }
        REQUIRE(relative[1][3] == Catch::Approx(0).margin(1e-4));
        REQUIRE(relative[2][3] == Catch::Approx(0).margin(1e-4));
    }
}
