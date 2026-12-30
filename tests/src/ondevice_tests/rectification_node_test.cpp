#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>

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
namespace {

// A backend other than the CPU does not have to be bit-exact: mean error <= 1 gray level, 99 % of the pixels within 3.
void requireCloseToCpu(const cv::Mat& actual, const cv::Mat& cpu) {
    REQUIRE(actual.size() == cpu.size());
    REQUIRE(actual.type() == cpu.type());
    cv::Mat difference;
    cv::absdiff(actual, cpu, difference);
    REQUIRE(cv::mean(difference)[0] <= 1);
    REQUIRE(cv::countNonZero(difference > 3) <= static_cast<int>(difference.total() / 100));
}

}  // namespace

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
    CAPTURE(alpha, backend);
    dai::Pipeline pipeline;
    // RVC2 has only the hardware warp: CPU and GPU fall back to AUTO.
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setAlphaScaling(alpha).setBackend(backend);
    const std::array<std::shared_ptr<dai::InputQueue>, 2> inputs = {rectify->input1.createInputQueue(), rectify->input2.createInputQueue()};
    const std::array<std::shared_ptr<dai::MessageQueue>, 2> outputs = {rectify->output1.createOutputQueue(), rectify->output2.createOutputQueue()};
    pipeline.start();

    // The cameras differ and the right one is rotated, so the alpha bounds have to cover both sides.
    const cv::Size size(640, 400);
    const std::array<std::array<std::array<float, 3>, 3>, 2> intrinsics = {
        {{{{800, 0, 320}, {0, 800, 200}, {0, 0, 1}}}, {{{780, 0, 332}, {0, 790, 194}, {0, 0, 1}}}}};
    const std::array<std::vector<float>, 2> distortions = {{{-0.2f, 0, 0, 0, 0, 0, 0, 0}, {-0.15f, 0.03f, 0, 0, 0, 0, 0, 0}}};
    const float yaw = 0.02f;
    const std::array<std::vector<std::vector<float>>, 2> rotations = {
        {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {{std::cos(yaw), 0, std::sin(yaw)}, {0, 1, 0}, {-std::sin(yaw), 0, std::cos(yaw)}}}};

    // Dots show an error in both directions; the gray background shows where the output has no source pixel.
    constexpr int background = 48;
    std::vector<cv::Point2f> dots;
    for(int y = 60; y <= 340; y += 70)
        for(int x = 80; x <= 560; x += 80) dots.emplace_back(static_cast<float>(x), static_cast<float>(y));
    cv::Mat pixels(size, CV_8UC1, cv::Scalar(0));
    for(const auto& dot : dots) cv::circle(pixels, dot, 4, cv::Scalar(255), -1);
    cv::GaussianBlur(pixels, pixels, cv::Size(), 1.5);
    pixels.convertTo(pixels, CV_8U, 200.0 / 255.0, background);

    std::array<dai::ImgTransformation, 2> transformations;
    for(int side = 0; side < 2; ++side) {
        transformations[side] = dai::ImgTransformation(size.width, size.height, intrinsics[side]);
        transformations[side].setDistortionCoefficients(distortions[side]);
        transformations[side].setExtrinsics(dai::Extrinsics(rotations[side], {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(pixels, dai::ImgFrame::Type::GRAY8);
        frame->setTransformation(transformations[side]);
        inputs[side]->send(frame);
    }

    // The rectifying rotations come from OpenCV, not from the node.
    const auto leftToRight = transformations[0].getExtrinsicsTransformationMatrixTo(transformations[1]);
    cv::Mat rotation(3, 3, CV_64F), translation(3, 1, CV_64F);
    for(int row = 0; row < 3; ++row) {
        for(int col = 0; col < 3; ++col) rotation.at<double>(row, col) = leftToRight[row][col];
        translation.at<double>(row) = leftToRight[row][3];
    }
    std::array<cv::Mat, 2> cameras, rectifications, projections;
    for(int side = 0; side < 2; ++side) cameras[side] = cv::Mat(3, 3, CV_32F, const_cast<float*>(intrinsics[side][0].data())).clone();
    cv::Mat disparityToDepth;
    cv::stereoRectify(cameras[0],
                      distortions[0],
                      cameras[1],
                      distortions[1],
                      size,
                      rotation,
                      translation,
                      rectifications[0],
                      rectifications[1],
                      projections[0],
                      projections[1],
                      disparityToDepth);

    const std::array<std::shared_ptr<dai::ImgFrame>, 2> frames = {receive(outputs[0]), receive(outputs[1])};
    const auto reported = frames[0]->transformation.getIntrinsicMatrix();
    const cv::Mat target = cv::Mat(3, 3, CV_32F, const_cast<float*>(reported[0].data())).clone();
    const cv::TermCriteria criteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 200, 1e-10);
    cv::Point2f sourceMin(1e9f, 1e9f), sourceMax(-1e9f, -1e9f);
    int borderPixels = 0;
    for(int side = 0; side < 2; ++side) {
        CAPTURE(side);
        const auto image = frames[side]->getCvFrame();
        REQUIRE(image.size() == size);
        // Both sides share one camera matrix
        const auto intrinsic = frames[side]->transformation.getIntrinsicMatrix();
        for(int row = 0; row < 3; ++row)
            for(int col = 0; col < 3; ++col) REQUIRE(intrinsic[row][col] == Catch::Approx(reported[row][col]).margin(1e-3));
        REQUIRE(intrinsic[0][0] > 0);
        REQUIRE(intrinsic[1][1] > 0);

        // Pixels: each dot is where OpenCV projects it with the reported camera matrix
        std::vector<cv::Point2f> projected;
        cv::undistortPoints(dots, projected, cameras[side], distortions[side], rectifications[side], target, criteria);
        int checked = 0;
        for(const auto& expected : projected) {
            const cv::Rect window(cvRound(expected.x) - 7, cvRound(expected.y) - 7, 15, 15);
            if((window & cv::Rect(cv::Point(), size)) != window) continue;
            cv::Mat dot;
            cv::subtract(image(window), cv::Scalar(background + 16), dot);
            const auto moments = cv::moments(dot);
            CAPTURE(expected.x, expected.y);
            REQUIRE(moments.m00 > 0);
            REQUIRE(window.x + moments.m10 / moments.m00 == Catch::Approx(expected.x).margin(0.15));
            REQUIRE(window.y + moments.m01 / moments.m00 == Catch::Approx(expected.y).margin(0.15));
            ++checked;
        }
        REQUIRE(checked >= 9);

        // Alpha: where the reported camera matrix puts the source image in the output
        std::vector<cv::Point2f> boundary, projectedBoundary;
        for(int x = 0; x < size.width; ++x) {
            boundary.emplace_back(static_cast<float>(x), 0.f);
            boundary.emplace_back(static_cast<float>(x), static_cast<float>(size.height - 1));
        }
        for(int y = 0; y < size.height; ++y) {
            boundary.emplace_back(0.f, static_cast<float>(y));
            boundary.emplace_back(static_cast<float>(size.width - 1), static_cast<float>(y));
        }
        cv::undistortPoints(boundary, projectedBoundary, cameras[side], distortions[side], rectifications[side], target, criteria);
        for(const auto& point : projectedBoundary) {
            sourceMin.x = std::min(sourceMin.x, point.x);
            sourceMin.y = std::min(sourceMin.y, point.y);
            sourceMax.x = std::max(sourceMax.x, point.x);
            sourceMax.y = std::max(sourceMax.y, point.y);
        }
        cv::Mat mapX, mapY;
        cv::initUndistortRectifyMap(cameras[side], distortions[side], rectifications[side], target, size, CV_32FC1, mapX, mapY);
        double minX, maxX, minY, maxY;
        cv::minMaxLoc(mapX, &minX, &maxX);
        cv::minMaxLoc(mapY, &minY, &maxY);
        const cv::Rect inner(2, 2, size.width - 4, size.height - 4);  // The hardware warps blend the border pixels
        const int black = cv::countNonZero(image(inner) < background / 2.0);
        borderPixels += black;
        CAPTURE(minX, maxX, minY, maxY, black);
        if(alpha == 0) {
            // Every output pixel has a source pixel
            REQUIRE(minX >= -0.5);
            REQUIRE(minY >= -0.5);
            REQUIRE(maxX <= size.width - 0.5);
            REQUIRE(maxY <= size.height - 0.5);
            REQUIRE(black == 0);
        }
    }
    CAPTURE(sourceMin.x, sourceMin.y, sourceMax.x, sourceMax.y, borderPixels);
    if(alpha == 1) {
        // Both source images fit the output, and together they reach its four edges
        REQUIRE(sourceMin.x == Catch::Approx(0).margin(1));
        REQUIRE(sourceMin.y == Catch::Approx(0).margin(1));
        REQUIRE(sourceMax.x == Catch::Approx(size.width - 1).margin(1));
        REQUIRE(sourceMax.y == Catch::Approx(size.height - 1).margin(1));
        REQUIRE(borderPixels > 0);
    }
}

TEST_CASE("RVC4 GPU Rectification matches CPU Rectification exactly", "[Rectification][ondevice]") {
    // 2560 -> 1280 moves sources more than 1023 px, past the 16-bit GPU maps, so the GPU uses float maps.
    // EVA does not resize, so AUTO then takes another backend: its image must stay close to the CPU one.
    const int inputWidth = GENERATE(640, 2560);
    const int inputHeight = inputWidth * 5 / 8;
    const int outputWidth = std::min(inputWidth, 1280);
    const int outputHeight = outputWidth * 5 / 8;
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) SKIP("Requires the RVC4 GPU");
    // Without the GPU, the GPU backend uses the hardware warp, which is not bit-exact with the CPU.
    if(!pipeline.getDefaultDevice()->isGpuStereoSupported()) SKIP("Requires a device OS with the GPU enabled");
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
            const auto frame = [&](size_t node) {
                const auto output = receive(outputs[node * 2 + side]);
                REQUIRE(output->getType() == dai::ImgFrame::Type::GRAY8);  // The input type, on every backend
                return output->getCvFrame();
            };
            const auto gpu = frame(0);
            const auto cpu = frame(1);
            const auto automatic = frame(2);
            REQUIRE(gpu.size() == cv::Size(outputWidth, outputHeight));
            REQUIRE(cv::norm(gpu, cpu, cv::NORM_INF) == 0);
            if(inputWidth != outputWidth) requireCloseToCpu(automatic, cpu);
        }
    }
}

TEST_CASE("RVC4 GPU nodes that share a frame release its memory", "[Rectification][ondevice]") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) SKIP("Requires the RVC4 GPU");
    if(!pipeline.getDefaultDevice()->isGpuStereoSupported()) SKIP("Requires a device OS with the GPU enabled");
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->setBackend(dai::Backend::GPU);
    pipeline.create<dai::node::Camera>()
        ->build(dai::CameraBoardSocket::CAM_B)
        ->requestOutput({640, 400}, dai::ImgFrame::Type::GRAY8, dai::ImgResizeMode::CROP, 30.0f)
        ->link(rectify->input1);
    pipeline.create<dai::node::Camera>()
        ->build(dai::CameraBoardSocket::CAM_C)
        ->requestOutput({640, 400}, dai::ImgFrame::Type::GRAY8, dai::ImgResizeMode::CROP, 30.0f)
        ->link(rectify->input2);
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setBackend(dai::ImageManipProperties::Backend::GPU);
    manip->initialConfig->setOutputSize(320, 200, dai::ImageManipConfig::ResizeMode::STRETCH);
    rectify->output1.link(manip->inputImage);
    auto script = pipeline.create<dai::node::Script>();
    manip->out.link(script->inputs["in"]);
    script->setScript(R"(
import os
while True:
    for i in range(60):
        node.inputs['in'].get()
    message = Buffer(4)
    message.setData(list(len(os.listdir('/proc/self/fd')).to_bytes(4, 'little')))
    node.outputs['out'].send(message)
)");
    const auto counts = script->outputs["out"].createOutputQueue();
    pipeline.start();
    const auto openFiles = [&]() {
        bool timedOut = false;
        const auto message = counts->get<dai::Buffer>(std::chrono::seconds(20), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(message != nullptr);
        std::uint32_t count = 0;
        std::memcpy(&count, message->getData().data(), sizeof(count));
        return count;
    };
    openFiles();
    const auto first = openFiles();
    openFiles();
    CHECK(openFiles() < first + 30);
}

TEST_CASE("RVC4 Rectification AUTO uses the hardware warp", "[Rectification][ondevice]") {
    // EVA pads each output row to 128 bytes: 800 is a width where the padding is not zero.
    const int width = GENERATE(640, 800);
    const int height = width * 3 / 4;
    CAPTURE(width, height);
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
    // A smooth image: the error bound then measures the geometry, not the interpolation at an edge.
    cv::Mat pixels(height, width, CV_8UC1);
    for(int y = 0; y < pixels.rows; ++y)
        for(int x = 0; x < pixels.cols; ++x)
            pixels.at<uint8_t>(y, x) = static_cast<uint8_t>(std::lround(128 + 48 * std::sin(x / 37.0) + 35 * std::cos(y / 23.0)));
    const float focal = 1.25f * static_cast<float>(width);
    const std::array<std::array<float, 3>, 3> intrinsic = {{{focal, 0, width / 2.f + 3}, {0, focal, height / 2.f - 2}, {0, 0, 1}}};
    for(int side = 0; side < 2; ++side) {
        dai::ImgTransformation transformation(width, height, intrinsic);
        transformation.setDistortionCoefficients({-0.25f, 0.08f, 0.001f, -0.001f, 0, 0, 0, 0});
        transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0.01f}, {0, 1, 0}, {-0.01f, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(pixels, dai::ImgFrame::Type::GRAY8);
        frame->setTransformation(transformation);
        for(size_t node = 0; node < backends.size(); ++node) inputs[node * 2 + side]->send(frame);
    }
    for(int side = 0; side < 2; ++side) {
        CAPTURE(side);
        const auto automatic = receive(outputs[side])->getCvFrame();
        const auto hardware = receive(outputs[2 + side])->getCvFrame();
        const auto cpu = receive(outputs[4 + side])->getCvFrame();
        REQUIRE(cv::norm(automatic, hardware, cv::NORM_INF) == 0);
        requireCloseToCpu(hardware, cpu);
        // EVA is not bit-exact with the CPU: a difference shows that it ran, and not a fallback.
        REQUIRE(cv::norm(hardware, cpu, cv::NORM_INF) > 0);
    }
}

TEST_CASE("Rectification on the device pairs by timestamp and sends the pair on syncedOutput", "[Rectification][ondevice]") {
    const bool linkSingleOutputs = GENERATE(false, true);
    CAPTURE(linkSingleOutputs);
    dai::Pipeline pipeline;
    auto rectify = pipeline.create<dai::node::Rectification>();
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto synced = rectify->syncedOutput.createOutputQueue();
    std::shared_ptr<dai::MessageQueue> outputLeft, outputRight;
    if(linkSingleOutputs) {
        outputLeft = rectify->output1.createOutputQueue();
        outputRight = rectify->output2.createOutputQueue();
    }
    const std::array<std::array<float, 3>, 3> intrinsic = {{{800, 0, 320}, {0, 800, 200}, {0, 0, 1}}};
    cv::Mat pixels(400, 640, CV_8UC1);
    for(int y = 0; y < pixels.rows; ++y)
        for(int x = 0; x < pixels.cols; ++x) pixels.at<uint8_t>(y, x) = static_cast<uint8_t>((x + y) / 4);
    pipeline.start();
    const int pairs = 3;
    const auto now = std::chrono::steady_clock::now();
    for(int i = -1; i < pairs; ++i) {
        for(int side = 0; side < 2; ++side) {
            if(i < 0 && side == 1) continue;  // The right frame of this pair is lost: the left one must not pair with a later right frame
            dai::ImgTransformation transformation(640, 400, intrinsic);
            // A small distortion forces the warp path instead of the identity bypass.
            transformation.setDistortionCoefficients({1e-3f, 0, 0, 0, 0, 0, 0, 0});
            transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
            auto frame = std::make_shared<dai::ImgFrame>();
            frame->setCvFrame(pixels, dai::ImgFrame::Type::GRAY8);
            frame->setTransformation(transformation);
            frame->setSequenceNum(5 + i);
            frame->setTimestamp(now + std::chrono::milliseconds(33 * i));
            frame->setTimestampDevice(now + std::chrono::milliseconds(33 * i));
            (side == 0 ? left : right)->send(frame);
        }
    }
    for(int i = 0; i < pairs; ++i) {
        bool timedOut = false;
        auto group = synced->get<dai::MessageGroup>(std::chrono::seconds(10), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(group);
        auto names = group->getMessageNames();
        std::sort(names.begin(), names.end());
        REQUIRE(names == std::vector<std::string>{"output1", "output2"});
        auto frame1 = group->get<dai::ImgFrame>("output1");
        auto frame2 = group->get<dai::ImgFrame>("output2");
        REQUIRE(frame1);
        REQUIRE(frame2);
        for(const auto& frame : {frame1, frame2}) {
            REQUIRE(frame->getWidth() == 640);
            REQUIRE(frame->getHeight() == 400);
            REQUIRE(frame->getType() == dai::ImgFrame::Type::GRAY8);
            REQUIRE(frame->getSequenceNum() == 5 + i);
        }
        // The group carries the sequence number and the timestamps of 'output1'
        REQUIRE(group->getSequenceNum() == frame1->getSequenceNum());
        REQUIRE(group->getTimestamp() == frame1->getTimestamp());
        REQUIRE(group->getTimestampDevice() == frame1->getTimestampDevice());
        if(linkSingleOutputs) {
            // output1 and output2 send the same pair
            const auto single1 = receive(outputLeft);
            const auto single2 = receive(outputRight);
            REQUIRE(single1->getSequenceNum() == frame1->getSequenceNum());
            REQUIRE(single2->getSequenceNum() == frame2->getSequenceNum());
            REQUIRE(single1->getTimestampDevice() == frame1->getTimestampDevice());
            REQUIRE(single2->getTimestampDevice() == frame2->getTimestampDevice());
            REQUIRE(cv::norm(single1->getFrame(), frame1->getFrame(), cv::NORM_INF) == 0);
            REQUIRE(cv::norm(single2->getFrame(), frame2->getFrame(), cv::NORM_INF) == 0);
        }
    }
}

TEST_CASE("Rectification on the device takes a pair that a user Sync already synced", "[Rectification][ondevice]") {
    dai::Pipeline pipeline;
    auto sync = pipeline.create<dai::node::Sync>();
    auto rectify = pipeline.create<dai::node::Rectification>();
    auto left = sync->inputs["input1"].createInputQueue();
    auto right = sync->inputs["input2"].createInputQueue();
    sync->out.link(rectify->syncedInputs);
    auto synced = rectify->syncedOutput.createOutputQueue();
    const std::array<std::array<float, 3>, 3> intrinsic = {{{800, 0, 320}, {0, 800, 200}, {0, 0, 1}}};
    cv::Mat pixels(400, 640, CV_8UC1, cv::Scalar(90));
    pipeline.start();
    const auto now = std::chrono::steady_clock::now();
    for(int i = 0; i < 3; ++i) {
        for(int side = 0; side < 2; ++side) {
            dai::ImgTransformation transformation(640, 400, intrinsic);
            transformation.setDistortionCoefficients({1e-3f, 0, 0, 0, 0, 0, 0, 0});
            transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
            auto frame = std::make_shared<dai::ImgFrame>();
            frame->setCvFrame(pixels, dai::ImgFrame::Type::GRAY8);
            frame->setTransformation(transformation);
            frame->setSequenceNum(5 + i);
            frame->setTimestamp(now + std::chrono::milliseconds(33 * i));
            frame->setTimestampDevice(now + std::chrono::milliseconds(33 * i));
            (side == 0 ? left : right)->send(frame);
        }
    }
    for(int i = 0; i < 3; ++i) {
        bool timedOut = false;
        auto group = synced->get<dai::MessageGroup>(std::chrono::seconds(10), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(group->get<dai::ImgFrame>("output1")->getSequenceNum() == 5 + i);
        REQUIRE(group->get<dai::ImgFrame>("output2")->getSequenceNum() == 5 + i);
    }
}

TEST_CASE("Rectification on the device with rectification disabled sends the input pair on every output", "[Rectification][ondevice]") {
    const bool linkSingleOutputs = GENERATE(false, true);
    const bool linkSyncedOutput = GENERATE(false, true);
    if(!linkSingleOutputs && !linkSyncedOutput) return;
    CAPTURE(linkSingleOutputs, linkSyncedOutput);
    dai::Pipeline pipeline;
    auto rectify = pipeline.create<dai::node::Rectification>();
    rectify->enableRectification(false);
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto passthroughLeft = rectify->passthrough1.createOutputQueue();
    auto passthroughRight = rectify->passthrough2.createOutputQueue();
    std::shared_ptr<dai::MessageQueue> outputLeft, outputRight, synced;
    if(linkSingleOutputs) {
        outputLeft = rectify->output1.createOutputQueue();
        outputRight = rectify->output2.createOutputQueue();
    }
    if(linkSyncedOutput) synced = rectify->syncedOutput.createOutputQueue();
    const std::array<std::array<float, 3>, 3> intrinsic = {{{800, 0, 320}, {0, 800, 200}, {0, 0, 1}}};
    std::array<cv::Mat, 2> pixels = {cv::Mat(400, 640, CV_8UC1), cv::Mat(400, 640, CV_8UC1)};
    for(int y = 0; y < 400; ++y) {
        for(int x = 0; x < 640; ++x) {
            pixels[0].at<uint8_t>(y, x) = static_cast<uint8_t>((x + y) / 4);
            pixels[1].at<uint8_t>(y, x) = static_cast<uint8_t>((2 * x + y) / 8);
        }
    }
    pipeline.start();
    const int pairs = 3;
    const auto now = std::chrono::steady_clock::now();
    for(int i = 0; i < pairs; ++i) {
        for(int side = 0; side < 2; ++side) {
            dai::ImgTransformation transformation(640, 400, intrinsic);
            // A distortion that a rectifying node would remove: the pixels must come back unchanged
            transformation.setDistortionCoefficients({-0.2f, 0.05f, 0, 0, 0, 0, 0, 0});
            transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
            auto frame = std::make_shared<dai::ImgFrame>();
            frame->setCvFrame(pixels[side], dai::ImgFrame::Type::GRAY8);
            frame->setTransformation(transformation);
            frame->setSequenceNum(5 + i);
            frame->setTimestamp(now + std::chrono::milliseconds(33 * i));
            frame->setTimestampDevice(now + std::chrono::milliseconds(33 * i));
            (side == 0 ? left : right)->send(frame);
        }
    }
    const auto requireInput = [&](const std::shared_ptr<dai::ImgFrame>& frame, int side, int i) {
        REQUIRE(frame);
        REQUIRE(frame->getSequenceNum() == 5 + i);
        REQUIRE(cv::norm(frame->getFrame(), pixels[side], cv::NORM_INF) == 0);
    };
    for(int i = 0; i < pairs; ++i) {
        CAPTURE(i);
        requireInput(receive(passthroughLeft), 0, i);
        requireInput(receive(passthroughRight), 1, i);
        if(linkSingleOutputs) {
            requireInput(receive(outputLeft), 0, i);
            requireInput(receive(outputRight), 1, i);
        }
        if(linkSyncedOutput) {
            bool timedOut = false;
            auto group = synced->get<dai::MessageGroup>(std::chrono::seconds(10), timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(group);
            requireInput(group->get<dai::ImgFrame>("output1"), 0, i);
            requireInput(group->get<dai::ImgFrame>("output2"), 1, i);
            REQUIRE(group->getSequenceNum() == 5 + i);
        }
    }
}

TEST_CASE("Rectification on the device keeps forwarding the passthroughs when no rectified output is linked", "[Rectification][ondevice]") {
    dai::Pipeline pipeline;
    auto rectify = pipeline.create<dai::node::Rectification>();
    auto left = rectify->input1.createInputQueue();
    auto right = rectify->input2.createInputQueue();
    auto passthroughLeft = rectify->passthrough1.createOutputQueue();
    auto passthroughRight = rectify->passthrough2.createOutputQueue();
    const std::array<std::array<float, 3>, 3> intrinsic = {{{800, 0, 320}, {0, 800, 200}, {0, 0, 1}}};
    cv::Mat pixels(400, 640, CV_8UC1);
    for(int y = 0; y < pixels.rows; ++y)
        for(int x = 0; x < pixels.cols; ++x) pixels.at<uint8_t>(y, x) = static_cast<uint8_t>((x + y) / 4);
    pipeline.start();
    // More pairs than any output pool holds: a node that kept rectified frames nobody reads would stall
    const int pairs = 24;
    const auto now = std::chrono::steady_clock::now();
    for(int i = 0; i < pairs; ++i) {
        CAPTURE(i);
        for(int side = 0; side < 2; ++side) {
            dai::ImgTransformation transformation(640, 400, intrinsic);
            transformation.setDistortionCoefficients({1e-3f, 0, 0, 0, 0, 0, 0, 0});
            transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {side ? 7.5f : 0.f, 0, 0}, dai::CameraBoardSocket::CAM_A));
            auto frame = std::make_shared<dai::ImgFrame>();
            frame->setCvFrame(pixels, dai::ImgFrame::Type::GRAY8);
            frame->setTransformation(transformation);
            frame->setSequenceNum(i);
            frame->setTimestamp(now + std::chrono::milliseconds(33 * i));
            frame->setTimestampDevice(now + std::chrono::milliseconds(33 * i));
            (side == 0 ? left : right)->send(frame);
        }
        for(const auto& queue : {passthroughLeft, passthroughRight}) {
            const auto frame = receive(queue);
            REQUIRE(frame->getSequenceNum() == i);
            REQUIRE(cv::norm(frame->getFrame(), pixels, cv::NORM_INF) == 0);
        }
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
