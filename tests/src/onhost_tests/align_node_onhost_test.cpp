#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <random>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"
#include "pipeline/utilities/Alignment/AlignGroup.hpp"
#include "pipeline/utilities/Alignment/RectifiedBounds.hpp"

namespace {
void runRotatedCoverageTest(bool runOnHost, bool distorted = false) {
    const std::array<std::array<float, 3>, 3> depthK = {{{64.0f, 0.0f, 32.0f}, {0.0f, 64.0f, 24.0f}, {0.0f, 0.0f, 1.0f}}};
    auto imageK = depthK;
    imageK[0][2] = 64.0f;
    const std::vector<std::vector<float>> identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const dai::Extrinsics imageExtrinsics(identity, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation imageTransformation(128, 48, imageK, dai::CameraModel::Perspective, {}, imageExtrinsics);
    const std::vector<float> distortion = distorted ? std::vector<float>{-8.0f / 27.0f, 0, 0, 0, 0} : std::vector<float>{};
    for(const float sign : {-1.0f, 1.0f}) {
        CAPTURE(sign);
        const float angle = sign * 20.0f * 3.14159265f / 180.0f;
        const std::vector<std::vector<float>> rotation = {
            {std::cos(angle), 0.0f, std::sin(angle)}, {0.0f, 1.0f, 0.0f}, {-std::sin(angle), 0.0f, std::cos(angle)}};
        const dai::Extrinsics depthExtrinsics(rotation, {sign * 70.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::ImgTransformation depthTransformation(64, 48, depthK, dai::CameraModel::Perspective, distortion, depthExtrinsics);

        dai::Pipeline pipeline(!runOnHost);
        auto align = pipeline.create<dai::node::Align>();
        align->setRunOnHost(runOnHost);
        auto depthQueue = align->input.createInputQueue();
        auto imageQueue = align->inputAlignTo.createInputQueue();
        auto outputQueue = align->outputAligned.createOutputQueue();

        auto depth = std::make_shared<dai::ImgFrame>();
        depth->setType(dai::ImgFrame::Type::RAW16);
        depth->setSize(64, 48);
        depth->setInstanceNum(static_cast<unsigned int>(dai::CameraBoardSocket::CAM_B));
        depth->setTransformation(depthTransformation);
        std::vector<uint8_t> pixels(64 * 48 * 2);
        for(int y = 0; y < 48; ++y) {
            for(int x = 0; x < 64; ++x) {
                const uint16_t millimeters = 1000 + 7 * x + 11 * y;
                const size_t offset = 2 * (64 * y + x);
                pixels[offset] = static_cast<uint8_t>(millimeters);
                pixels[offset + 1] = static_cast<uint8_t>(millimeters >> 8);
            }
        }
        depth->setData(std::move(pixels));
        auto image = std::make_shared<dai::ImgFrame>();
        image->setType(dai::ImgFrame::Type::GRAY8);
        image->setSize(128, 48);
        image->setInstanceNum(static_cast<unsigned int>(dai::CameraBoardSocket::CAM_A));
        image->setTransformation(imageTransformation);
        image->setData(std::vector<uint8_t>(128 * 48));

        pipeline.start();
        imageQueue->send(image);
        depthQueue->send(depth);
        bool timedOut = false;
        auto aligned = outputQueue->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
        pipeline.stop();
        REQUIRE_FALSE(timedOut);
        REQUIRE(aligned != nullptr);
        REQUIRE(aligned->getWidth() == 128);
        REQUIRE(aligned->getHeight() == 48);
        REQUIRE(aligned->getType() == dai::ImgFrame::Type::RAW16);

        // Project an outer source point independently of the rectification maps.
        const auto r = depthTransformation.getRotationMatrixTo(imageTransformation);
        const auto t = depthTransformation.getTranslationVectorTo(imageTransformation, false, dai::LengthUnit::MILLIMETER);
        // This known ray lands exactly on an integer source pixel, with or without radial distortion.
        const float rayX = sign * 0.375f;
        const float sourceX = 32.0f + 64.0f * rayX * (1.0f + (distorted ? distortion[0] * rayX * rayX : 0.0f));
        REQUIRE(std::abs(sourceX - std::round(sourceX)) < 1e-4f);
        const float z = 1000.0f + 7.0f * sourceX + 11.0f * 24.0f;
        const float x = rayX * z;
        const float targetX = r[0][0] * x + r[0][2] * z + t[0];
        const float targetZ = r[2][0] * x + r[2][2] * z + t[2];
        const int u = static_cast<int>(std::lround(64.0f * targetX / targetZ + 64.0f));
        REQUIRE(u >= 2);
        REQUIRE(u < 126);
        const auto data = aligned->getData();
        REQUIRE(data.size() >= 128 * 48 * 2);
        for(int dx = -1; dx <= 1; ++dx) {
            const size_t offset = 2 * (24 * 128 + u + dx);
            const uint16_t millimeters = data[offset] | (static_cast<uint16_t>(data[offset + 1]) << 8);
            CAPTURE(u, dx, millimeters);
            CHECK(millimeters > 1000);
        }
    }
}
void runDepthShiftTest(bool runOnHost) {
    const std::array<std::array<float, 3>, 3> k = {{{64.0f, 0.0f, 32.0f}, {0.0f, 64.0f, 24.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::vector<std::vector<float>> identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const dai::Extrinsics targetExtrinsics(identity, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation targetTransformation(64, 48, k, dai::CameraModel::Perspective, {}, targetExtrinsics);
    constexpr uint16_t DEPTH = 2000;
    // Round the projected coordinate, not the signed shift: round(32 - 0.5) = 32.
    for(const auto& [baseline, displacement] : {std::pair<float, int>{0.0f, 0},
                                                {1.0f, 0},
                                                {-1.0f, 0},
                                                {15.3125f, 0},
                                                {-15.3125f, 0},
                                                {15.625f, 1},
                                                {-15.625f, 0},
                                                {15.9375f, 1},
                                                {-15.9375f, -1},
                                                {31.25f, 1},
                                                {-31.25f, -1},
                                                {46.875f, 2},
                                                {-46.875f, -1},
                                                {140.0f, 4},
                                                {-140.0f, -4},
                                                {141.25f, 5},
                                                {-141.25f, -5}}) {
        CAPTURE(baseline, displacement);
        const dai::Extrinsics sourceExtrinsics(identity, {baseline, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::ImgTransformation sourceTransformation(64, 48, k, dai::CameraModel::Perspective, {}, sourceExtrinsics);
        dai::Pipeline pipeline(!runOnHost);
        auto align = pipeline.create<dai::node::Align>();
        align->setRunOnHost(runOnHost);
        auto inputQueue = align->input.createInputQueue();
        auto targetQueue = align->inputAlignTo.createInputQueue();
        auto outputQueue = align->outputAligned.createOutputQueue();
        auto input = std::make_shared<dai::ImgFrame>();
        input->setType(dai::ImgFrame::Type::RAW16);
        input->setSize(64, 48);
        input->setInstanceNum(static_cast<unsigned int>(dai::CameraBoardSocket::CAM_B));
        input->setTransformation(sourceTransformation);
        std::vector<uint8_t> pixels(64 * 48 * 2, 0);
        pixels[2 * (24 * 64 + 32)] = static_cast<uint8_t>(DEPTH);
        pixels[2 * (24 * 64 + 32) + 1] = static_cast<uint8_t>(DEPTH >> 8);
        input->setData(std::move(pixels));
        auto target = std::make_shared<dai::ImgFrame>();
        target->setType(dai::ImgFrame::Type::GRAY8);
        target->setSize(64, 48);
        target->setInstanceNum(static_cast<unsigned int>(dai::CameraBoardSocket::CAM_A));
        target->setTransformation(targetTransformation);
        target->setData(std::vector<uint8_t>(64 * 48));
        pipeline.start();
        targetQueue->send(target);
        inputQueue->send(input);
        bool timedOut = false;
        auto output = outputQueue->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
        pipeline.stop();
        REQUIRE_FALSE(timedOut);
        REQUIRE(output != nullptr);
        REQUIRE(output->getWidth() == 64);
        REQUIRE(output->getHeight() == 48);
        const auto data = output->getData();
        REQUIRE(data.size() == 64 * 48 * 2);
        const int shiftedX = 32 + displacement;
        const int adjacentX = shiftedX + (baseline > 0 ? 1 : -1);
        for(int y = 0; y < 48; ++y) {
            for(int x = 0; x < 64; ++x) {
                CAPTURE(x, y);
                const size_t offset = 2 * (y * 64 + x);
                const uint16_t actual = data[offset] | (static_cast<uint16_t>(data[offset + 1]) << 8);
                const uint16_t expected = y == 24 && (x == shiftedX || (displacement != 0 && x == adjacentX)) ? DEPTH : 0;
                CHECK(actual == expected);
            }
        }
    }
}
template <typename Node>
void runFourPixelProjectionTest(bool runOnHost) {
    constexpr int width = 64, height = 64;
    const std::array<std::array<float, 3>, 3> k = {{{32, 0, 32}, {0, 32, 32}, {0, 0, 1}}};
    const cv::Matx33d cameraMatrix(32, 0, 32, 0, 32, 32, 0, 0, 1);
    const std::vector<float> distortion = {0.5f, 0, 0, 0, 0};
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const dai::Extrinsics targetExtrinsics(identity, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation targetTransformation(width, height, k, dai::CameraModel::Perspective, {}, targetExtrinsics);
    for(const float baseline : {-70.0f, 70.0f}) {
        CAPTURE(baseline);
        const dai::Extrinsics sourceExtrinsics(identity, {baseline, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::ImgTransformation sourceTransformation(width, height, k, dai::CameraModel::Perspective, distortion, sourceExtrinsics);
        auto input = std::make_shared<dai::ImgFrame>();
        input->setType(dai::ImgFrame::Type::RAW16);
        input->setSize(width, height);
        input->setInstanceNum(static_cast<unsigned int>(dai::CameraBoardSocket::CAM_B));
        input->setTransformation(sourceTransformation);
        std::vector<uint8_t> pixels(width * height * 2, 0);
        const std::array<uint16_t, 4> depths = {1000, 2000, 4000, 8000};
        size_t marker = 0;
        for(const int y : {12, 52}) {
            for(const int x : {12, 52}) {
                const size_t offset = 2 * (y * width + x);
                pixels[offset] = static_cast<uint8_t>(depths[marker]);
                pixels[offset + 1] = static_cast<uint8_t>(depths[marker++] >> 8);
            }
        }
        input->setData(std::move(pixels));

        // Independently deproject the actual depth image; do not use the node's rectification maps.
        std::vector<cv::Point2d> observed, rays;
        std::vector<uint16_t> observedDepths;
        const auto& sourceData = input->getData();
        for(int y = 0; y < height; ++y) {
            for(int x = 0; x < width; ++x) {
                const size_t offset = 2 * (y * width + x);
                const uint16_t depth = sourceData[offset] | (static_cast<uint16_t>(sourceData[offset + 1]) << 8);
                if(depth == 0) continue;
                observed.emplace_back(x, y);
                observedDepths.push_back(depth);
            }
        }
        REQUIRE(observed.size() == 4);
        cv::undistortPoints(observed,
                            rays,
                            cameraMatrix,
                            distortion,
                            cv::noArray(),
                            cv::noArray(),
                            cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, 1e-12));
        std::vector<cv::Point3d> points;
        for(size_t i = 0; i < rays.size(); ++i) {
            points.emplace_back(rays[i].x * observedDepths[i], rays[i].y * observedDepths[i], observedDepths[i]);
        }
        std::vector<cv::Point2d> projected;
        cv::projectPoints(points, cv::Vec3d(0, 0, 0), cv::Vec3d(baseline, 0, 0), cameraMatrix, cv::noArray(), projected);

        std::vector<uint16_t> expected(width * height, 0);
        for(size_t i = 0; i < projected.size(); ++i) {
            const int x = static_cast<int>(std::lround(projected[i].x));
            const int y = static_cast<int>(std::lround(projected[i].y));
            REQUIRE(x > 0);
            REQUIRE(x < width - 1);
            REQUIRE(y >= 0);
            REQUIRE(y < height);
            expected[y * width + x] = observedDepths[i];
            // Nonzero integer depth shifts retain the node's existing adjacent-pixel splat.
            const int sourceX = static_cast<int>(std::lround(32 * rays[i].x + 32));
            if(x != sourceX) expected[y * width + x + (baseline > 0 ? 1 : -1)] = observedDepths[i];
        }

        dai::Pipeline pipeline(!runOnHost);
        auto align = pipeline.create<Node>();
        align->setRunOnHost(runOnHost);
        auto inputQueue = align->input.createInputQueue();
        auto targetQueue = align->inputAlignTo.createInputQueue();
        std::shared_ptr<dai::MessageQueue> outputQueue = align->outputAligned.createOutputQueue();
        auto target = std::make_shared<dai::ImgFrame>();
        target->setType(dai::ImgFrame::Type::GRAY8);
        target->setSize(width, height);
        target->setInstanceNum(static_cast<unsigned int>(dai::CameraBoardSocket::CAM_A));
        target->setTransformation(targetTransformation);
        target->setData(std::vector<uint8_t>(width * height));
        pipeline.start();
        targetQueue->send(target);
        inputQueue->send(input);
        bool timedOut = false;
        auto output = outputQueue->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
        pipeline.stop();
        REQUIRE_FALSE(timedOut);
        REQUIRE(output != nullptr);
        REQUIRE(output->getType() == dai::ImgFrame::Type::RAW16);
        REQUIRE(output->getWidth() == width);
        REQUIRE(output->getHeight() == height);
        const auto data = output->getData();
        REQUIRE(data.size() == width * height * 2);
        std::array<double, 4> nearest;
        nearest.fill(std::numeric_limits<double>::infinity());
        for(int y = 0; y < height; ++y) {
            for(int x = 0; x < width; ++x) {
                CAPTURE(x, y);
                const size_t index = y * width + x;
                const uint16_t actual = data[2 * index] | (static_cast<uint16_t>(data[2 * index + 1]) << 8);
                CHECK(actual == expected[index]);
                for(size_t i = 0; i < projected.size(); ++i) {
                    if(actual == observedDepths[i]) nearest[i] = std::min(nearest[i], cv::norm(cv::Point2d(x, y) - projected[i]));
                }
            }
        }
        for(size_t i = 0; i < nearest.size(); ++i) {
            CAPTURE(i, observedDepths[i], projected[i].x, projected[i].y, nearest[i]);
            CHECK(nearest[i] <= std::sqrt(0.5) + 1e-6);
        }
    }
}

// A turned or flipped image (ImageManip) shows the same scene as the image before it, so Align must give the same output for both.
void runTurnedSourceTest(bool runOnHost) {
    constexpr int SIZE = 64;
    const std::array<std::array<float, 3>, 3> k = {{{48.0f, 0.0f, 32.0f}, {0.0f, 48.0f, 32.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::vector<std::vector<float>> identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const dai::Extrinsics targetExtrinsics(identity, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation targetTransformation(SIZE, SIZE, k, dai::CameraModel::Perspective, {}, targetExtrinsics);
    struct TurnCase {
        float angle;
        bool flip;
        float baseline;
        uint16_t staticDepthPlane;
        dai::ImgFrame::Type type;
    };
    for(const auto& turn : {TurnCase{20.0f, false, 0.0f, 0, dai::ImgFrame::Type::GRAY8},
                            TurnCase{20.0f, false, 50.0f, 1000, dai::ImgFrame::Type::GRAY8},
                            TurnCase{90.0f, false, 50.0f, 1000, dai::ImgFrame::Type::GRAY8},
                            TurnCase{90.0f, false, 50.0f, 0, dai::ImgFrame::Type::RAW16},
                            TurnCase{0.0f, true, 50.0f, 1000, dai::ImgFrame::Type::GRAY8},
                            TurnCase{0.0f, true, 50.0f, 0, dai::ImgFrame::Type::RAW16}}) {
        const bool isDepth = turn.type == dai::ImgFrame::Type::RAW16;
        CAPTURE(turn.angle, turn.flip, turn.baseline, turn.staticDepthPlane, isDepth);
        const dai::Extrinsics sourceExtrinsics(identity, {turn.baseline, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::ImgTransformation plainTransformation(SIZE, SIZE, k, dai::CameraModel::Perspective, {}, sourceExtrinsics);
        auto turnedTransformation = plainTransformation;
        if(turn.flip) turnedTransformation.addFlipHorizontal();
        if(turn.angle != 0.0f) turnedTransformation.addRotation(turn.angle, dai::Point2f(SIZE / 2, SIZE / 2, false));

        cv::Mat plain(SIZE, SIZE, isDepth ? CV_16UC1 : CV_8UC1);
        for(int y = 0; y < SIZE; ++y) {
            for(int x = 0; x < SIZE; ++x) {
                const double wave = std::sin(x / 6.0) * std::cos(y / 7.0);
                if(isDepth) {
                    plain.at<uint16_t>(y, x) = static_cast<uint16_t>(std::lround(1500.0 + 300.0 * wave));
                } else {
                    plain.at<uint8_t>(y, x) = static_cast<uint8_t>(std::lround(128.0 + 60.0 * wave));
                }
            }
        }
        cv::Mat turned;
        cv::warpPerspective(
            plain, turned, dai::matrix::matrix3x3ToCvMat(turnedTransformation.getMatrix()), plain.size(), isDepth ? cv::INTER_NEAREST : cv::INTER_LINEAR);

        dai::Pipeline pipeline(!runOnHost);
        auto align = pipeline.create<dai::node::Align>();
        align->setRunOnHost(runOnHost);
        align->setInterpolation(dai::Interpolation::BILINEAR);  // Depth and masks always use the nearest pixel
        align->initialConfig->staticDepthPlane = turn.staticDepthPlane;
        auto inputQueue = align->input.createInputQueue();
        auto targetQueue = align->inputAlignTo.createInputQueue();
        auto outputQueue = align->outputAligned.createOutputQueue();
        auto target = std::make_shared<dai::ImgFrame>();
        target->setType(dai::ImgFrame::Type::GRAY8);
        target->setSize(SIZE, SIZE);
        target->setTransformation(targetTransformation);
        target->setData(std::vector<uint8_t>(SIZE * SIZE));
        pipeline.start();
        std::array<cv::Mat, 2> outputs;
        for(size_t i = 0; i < outputs.size(); ++i) {
            auto input = std::make_shared<dai::ImgFrame>();
            input->setCvFrame(i == 0 ? plain : turned, turn.type);
            input->setTransformation(i == 0 ? plainTransformation : turnedTransformation);
            targetQueue->send(target);
            inputQueue->send(input);
            bool timedOut = false;
            auto output = outputQueue->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(output != nullptr);
            REQUIRE(output->getType() == turn.type);
            outputs[i] = output->getFrame(true);
        }
        pipeline.stop();

        // The plain run moves the image to the right by the disparity of the static depth plane: baseline * fx / plane
        cv::Mat expected = plain;
        if(turn.staticDepthPlane != 0) {
            const float shift = turn.baseline * k[0][0] / turn.staticDepthPlane;
            cv::warpAffine(plain, expected, cv::Matx23f(1.0f, 0.0f, shift, 0.0f, 1.0f, 0.0f), plain.size(), cv::INTER_LINEAR);
        }
        // Compare the center of the image, which the turned image shows completely
        const auto compare = [&](const cv::Mat& a, const cv::Mat& b) {
            int checked = 0, same = 0;
            double maxDifference = 0.0;
            for(int y = 0; y < SIZE; ++y) {
                for(int x = 0; x < SIZE; ++x) {
                    if((x - SIZE / 2) * (x - SIZE / 2) + (y - SIZE / 2) * (y - SIZE / 2) > 20 * 20) continue;
                    const double difference =
                        isDepth ? std::abs(a.at<uint16_t>(y, x) - b.at<uint16_t>(y, x)) : std::abs(a.at<uint8_t>(y, x) - b.at<uint8_t>(y, x));
                    ++checked;
                    same += difference == 0.0;
                    maxDifference = std::max(maxDifference, difference);
                }
            }
            return std::make_tuple(checked, same, maxDifference);
        };
        if(!isDepth) {
            const auto [checked, same, maxDifference] = compare(outputs[0], expected);
            CAPTURE(checked, same, maxDifference);
            CHECK(maxDifference <= 2.0);
        }
        const auto [checked, same, maxDifference] = compare(outputs[0], outputs[1]);
        CAPTURE(checked, same, maxDifference);
        if(isDepth) {
            CHECK(same == checked);  // A 90 deg turn and a flip move whole pixels
        } else {
            CHECK(maxDifference <= 3.0);  // The turned image goes through one more bilinear resampling
        }
    }
}

// Non-square image, fx != fy, off-centre principal point and distortion: the plain, flipped and turned sources must all match values computed
// from the camera model, for an image at two static depth planes (changed at run time) and for depth of a tilted plane.
void runTurnedDistortedSourceTest(bool runOnHost) {
    constexpr int W = 80, H = 56;
    constexpr float BASELINE = 200.0f, PLANE_Z = 1500.0f, PLANE_TILT = 0.8f;  // Depth plane in the target frame: Z = PLANE_Z + PLANE_TILT * X
    const std::array<std::array<float, 3>, 3> sourceK = {{{60.0f, 0.0f, 37.0f}, {0.0f, 36.0f, 26.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::array<std::array<float, 3>, 3> targetK = {{{58.0f, 0.0f, 40.0f}, {0.0f, 44.0f, 28.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::vector<float> distortion = {-0.12f, 0.03f, 0.002f, -0.001f, 0.0f};
    const std::vector<std::vector<float>> identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const dai::Extrinsics targetExtrinsics(identity, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::Extrinsics sourceExtrinsics(identity, {BASELINE, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation targetTransformation(W, H, targetK, dai::CameraModel::Perspective, {}, targetExtrinsics);
    const dai::ImgTransformation plainTransformation(W, H, sourceK, dai::CameraModel::Perspective, distortion, sourceExtrinsics);
    const cv::Mat sourceKMat = dai::matrix::matrix3x3ToCvMat(sourceK);
    const cv::Mat distortionMat(distortion, true);

    cv::Mat plainGray(H, W, CV_8UC1), plainDepth(H, W, CV_16UC1);
    std::vector<cv::Point2f> sourcePixels;
    for(int y = 0; y < H; ++y) {
        for(int x = 0; x < W; ++x) sourcePixels.emplace_back(x, y);
    }
    std::vector<cv::Point2f> sourceRays;
    cv::undistortPoints(sourcePixels, sourceRays, sourceKMat, distortionMat);
    for(int y = 0; y < H; ++y) {
        for(int x = 0; x < W; ++x) {
            plainGray.at<uint8_t>(y, x) = static_cast<uint8_t>(std::lround(128.0 + 60.0 * std::sin(x / 8.0) * std::cos(y / 9.0)));
            const float z = (PLANE_Z + PLANE_TILT * BASELINE) / (1.0f - PLANE_TILT * sourceRays[y * W + x].x);  // Source point X_s = X - BASELINE
            plainDepth.at<uint16_t>(y, x) = static_cast<uint16_t>(std::lround(z));
        }
    }

    // Plain source pixel seen by a target pixel at depth z, and whether the (turned) source image shows it with a 2 pixel margin
    const auto sourcePixelOf = [&](const std::vector<float>& depths, std::vector<cv::Point2f>& pixels) {
        std::vector<cv::Point3f> points;
        for(int y = 0; y < H; ++y) {
            for(int x = 0; x < W; ++x) {
                const float z = depths[y * W + x];
                points.emplace_back(((x - targetK[0][2]) / targetK[0][0]) * z - BASELINE, ((y - targetK[1][2]) / targetK[1][1]) * z, z);
            }
        }
        cv::projectPoints(points, cv::Vec3d(), cv::Vec3d(), sourceKMat, distortionMat, pixels);
    };
    const auto shown = [&](const dai::ImgTransformation& transformation, const cv::Point2f& plainPixel) {
        std::vector<cv::Point2f> turned;
        cv::perspectiveTransform(std::vector<cv::Point2f>{plainPixel}, turned, dai::matrix::matrix3x3ToCvMat(transformation.getMatrix()));
        return turned[0].x >= 2.0f && turned[0].x <= W - 3.0f && turned[0].y >= 2.0f && turned[0].y <= H - 3.0f;
    };

    struct TurnCase {
        float angle;
        bool flip;
    };
    for(const auto& turn : {TurnCase{0.0f, false}, TurnCase{30.0f, true}, TurnCase{90.0f, true}}) {
        CAPTURE(turn.angle, turn.flip);
        auto turnedTransformation = plainTransformation;
        if(turn.flip) turnedTransformation.addFlipHorizontal();
        if(turn.angle != 0.0f) turnedTransformation.addRotation(turn.angle, dai::Point2f(W / 2, H / 2, false));
        const cv::Mat toTurned = dai::matrix::matrix3x3ToCvMat(turnedTransformation.getMatrix());

        for(const bool isDepth : {false, true}) {
            CAPTURE(isDepth);
            cv::Mat turned;
            cv::warpPerspective(isDepth ? plainDepth : plainGray, turned, toTurned, {W, H}, isDepth ? cv::INTER_NEAREST : cv::INTER_LINEAR);
            const std::vector<uint16_t> planes = isDepth ? std::vector<uint16_t>{0} : std::vector<uint16_t>{1000, 600};

            dai::Pipeline pipeline(!runOnHost);
            auto align = pipeline.create<dai::node::Align>();
            align->setRunOnHost(runOnHost);
            align->setInterpolation(dai::Interpolation::BILINEAR);  // Depth always uses the nearest pixel
            align->inputConfig.setWaitForMessage(true);
            auto configQueue = align->inputConfig.createInputQueue();
            auto inputQueue = align->input.createInputQueue();
            auto targetQueue = align->inputAlignTo.createInputQueue();
            auto outputQueue = align->outputAligned.createOutputQueue();
            auto target = std::make_shared<dai::ImgFrame>();
            target->setType(dai::ImgFrame::Type::GRAY8);
            target->setSize(W, H);
            target->setTransformation(targetTransformation);
            target->setData(std::vector<uint8_t>(W * H));
            pipeline.start();
            for(const uint16_t plane : planes) {
                CAPTURE(plane);
                auto config = std::make_shared<dai::AlignConfig>();
                config->staticDepthPlane = plane;
                configQueue->send(config);
                auto input = std::make_shared<dai::ImgFrame>();
                input->setCvFrame(turned, isDepth ? dai::ImgFrame::Type::RAW16 : dai::ImgFrame::Type::GRAY8);
                input->setTransformation(turnedTransformation);
                targetQueue->send(target);
                inputQueue->send(input);
                bool timedOut = false;
                auto output = outputQueue->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
                REQUIRE_FALSE(timedOut);
                REQUIRE(output != nullptr);
                const cv::Mat aligned = output->getFrame(true);

                std::vector<float> depths(W * H);
                for(int y = 0; y < H; ++y) {
                    for(int x = 0; x < W; ++x) {
                        depths[y * W + x] = isDepth ? PLANE_Z / (1.0f - PLANE_TILT * (x - targetK[0][2]) / targetK[0][0]) : (plane == 0 ? 1e9f : plane);
                    }
                }
                std::vector<cv::Point2f> plainPixels;
                sourcePixelOf(depths, plainPixels);
                int checked = 0, matched = 0;
                double maxDifference = 0.0;
                for(int y = 0; y < H; ++y) {
                    for(int x = 0; x < W; ++x) {
                        const auto& plainPixel = plainPixels[y * W + x];
                        if(!shown(turnedTransformation, plainPixel)) continue;
                        ++checked;
                        if(isDepth) {
                            const auto planeDepth = [&](float column) { return PLANE_Z / (1.0f - PLANE_TILT * (column - targetK[0][2]) / targetK[0][0]); };
                            const float lowest = std::min(planeDepth(x - 2.0f), planeDepth(x + 2.0f));  // Nearest sampling and the splat to u + 1
                            const float highest = std::max(planeDepth(x - 2.0f), planeDepth(x + 2.0f));
                            const float depth = aligned.at<uint16_t>(y, x);
                            matched += depth >= 0.995f * lowest && depth <= 1.005f * highest;
                        } else {
                            cv::Mat sample;
                            cv::getRectSubPix(plainGray, {1, 1}, plainPixel, sample);
                            const double difference = std::abs(aligned.at<uint8_t>(y, x) - sample.at<uint8_t>(0, 0));
                            matched += difference <= 4.0;
                            maxDifference = std::max(maxDifference, difference);
                        }
                    }
                }
                CAPTURE(checked, matched, maxDifference);
                CHECK(checked > W * H / 3);
                CHECK(matched >= 0.95 * checked);
            }
            pipeline.stop();
        }
    }
}

struct UnusableBoundsGeometry {
    float focalLength;
    float yawDegrees;
    std::array<float, 3> translation;
};

// Each geometry makes the expanded rectified bounds unusable: a wide lens with a large rotation, a 90 deg rotation, or a wide lens
// with the baseline turned 45 deg in depth (a broken stereo extrinsic in the EEPROM can turn the baseline like this).
const std::array<UnusableBoundsGeometry, 3> unusableBoundsGeometries = {{
    {20.0f, 40.0f, {70.0f, 0.0f, 0.0f}},
    {64.0f, 90.0f, {70.0f, 0.0f, 0.0f}},
    {20.0f, 0.0f, {50.0f, 0.0f, -50.0f}},
}};

void runAlignUnusableBoundsTest(bool runOnHost) {
    const std::vector<std::vector<float>> identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    for(const auto& geometry : unusableBoundsGeometries) {
        CAPTURE(geometry.focalLength, geometry.yawDegrees, geometry.translation[0], geometry.translation[2]);
        const float f = geometry.focalLength;
        const std::array<std::array<float, 3>, 3> k = {{{f, 0.0f, 32.0f}, {0.0f, f, 24.0f}, {0.0f, 0.0f, 1.0f}}};
        const float angle = geometry.yawDegrees * 3.14159265f / 180.0f;
        const std::vector<std::vector<float>> rotation = {
            {std::cos(angle), 0.0f, std::sin(angle)}, {0.0f, 1.0f, 0.0f}, {-std::sin(angle), 0.0f, std::cos(angle)}};
        const dai::Point3f translation(geometry.translation[0], geometry.translation[1], geometry.translation[2]);
        const dai::Extrinsics depthExtrinsics(rotation, translation, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::Extrinsics imageExtrinsics(identity, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::ImgTransformation depthTransformation(64, 48, k, dai::CameraModel::Perspective, {}, depthExtrinsics);
        const dai::ImgTransformation imageTransformation(64, 48, k, dai::CameraModel::Perspective, {}, imageExtrinsics);

        dai::Pipeline pipeline(!runOnHost);
        auto align = pipeline.create<dai::node::Align>();
        align->setRunOnHost(runOnHost);
        auto depthQueue = align->input.createInputQueue();
        auto imageQueue = align->inputAlignTo.createInputQueue();
        auto outputQueue = align->outputAligned.createOutputQueue();

        auto depth = std::make_shared<dai::ImgFrame>();
        depth->setType(dai::ImgFrame::Type::RAW16);
        depth->setSize(64, 48);
        depth->setInstanceNum(static_cast<unsigned int>(dai::CameraBoardSocket::CAM_B));
        depth->setTransformation(depthTransformation);
        std::vector<uint8_t> pixels(64 * 48 * 2);
        for(size_t i = 0; i < pixels.size(); i += 2) {
            pixels[i] = static_cast<uint8_t>(1000 & 0xff);
            pixels[i + 1] = static_cast<uint8_t>(1000 >> 8);
        }
        depth->setData(std::move(pixels));
        auto image = std::make_shared<dai::ImgFrame>();
        image->setType(dai::ImgFrame::Type::GRAY8);
        image->setSize(64, 48);
        image->setInstanceNum(static_cast<unsigned int>(dai::CameraBoardSocket::CAM_A));
        image->setTransformation(imageTransformation);
        image->setData(std::vector<uint8_t>(64 * 48));

        pipeline.start();
        imageQueue->send(image);
        depthQueue->send(depth);
        // The node falls back to the input-size canvas and keeps running, instead of stopping the pipeline.
        bool timedOut = false;
        auto aligned = outputQueue->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
        pipeline.stop();
        REQUIRE_FALSE(timedOut);
        REQUIRE(aligned != nullptr);
        REQUIRE(aligned->getWidth() == 64);
        REQUIRE(aligned->getHeight() == 48);
    }
}
}  // namespace

TEST_CASE("Test Align falls back to the input canvas for unusable rectified bounds on host") {
    runAlignUnusableBoundsTest(true);
}

TEST_CASE("Test Align preserves rotated depth coverage on host") {
    runRotatedCoverageTest(true);
}

TEST_CASE("Test Align matches four distorted 3D projections on host") {
    runFourPixelProjectionTest<dai::node::Align>(true);
}

TEST_CASE("Test Align preserves distorted depth coverage on host") {
    runRotatedCoverageTest(true, true);
}

TEST_CASE("Test Align gives the same output for a turned source image on host") {
    runTurnedSourceTest(true);
}

TEST_CASE("Test Align matches the camera model for a distorted non-square turned source on host") {
    runTurnedDistortedSourceTest(true);
}

TEST_CASE("Test Align rounds projected coordinates and only splats nonzero displacements on host") {
    runDepthShiftTest(true);
}

TEST_CASE("Test alignment rejects unsafe rectified bounds") {
    for(const auto& geometry : {std::pair<float, float>{20.0f, 40.0f}, {64.0f, 90.0f}}) {
        const auto [focalLength, yawDegrees] = geometry;
        CAPTURE(focalLength, yawDegrees);
        const cv::Mat k = (cv::Mat_<float>(3, 3) << focalLength, 0, 32, 0, focalLength, 24, 0, 0, 1);
        const cv::Mat distortion = cv::Mat::zeros(1, 14, CV_32F);
        const double angle = yawDegrees * CV_PI / 180.0;
        const cv::Mat rotation = (cv::Mat_<double>(3, 3) << std::cos(angle), 0, std::sin(angle), 0, 1, 0, -std::sin(angle), 0, std::cos(angle));
        const cv::Mat translation = (cv::Mat_<double>(3, 1) << 70, 0, 0);
        cv::Mat r1, r2, p1, p2, q;
        cv::stereoRectify(k, distortion, k, distortion, {64, 48}, rotation, translation, r1, r2, p1, p2, q);
        REQUIRE(dai::detail::rectifiedBounds({64, 48}, k, distortion, r1, {64, 48}, k, r2) == cv::Rect(0, 0, 64, 48));
    }
    // Chroma padding can exceed the pixel budget even when the unpadded size fits.
    REQUIRE(dai::detail::isRectifiedSizeSupported(4095, 4097));
    REQUIRE_FALSE(dai::detail::isRectifiedSizeSupported(4096, 4098));
    REQUIRE_FALSE(dai::detail::isRectifiedSizeSupported(0, 48));
    REQUIRE_FALSE(dai::detail::isRectifiedSizeSupported(16385, 1));
}

TEST_CASE("Test alignment rejects rectified rays behind the camera") {
    for(const int type : {CV_32F, CV_64F}) {
        CAPTURE(type);
        cv::Mat k = (cv::Mat_<double>(3, 3) << 64, 0, 32, 0, 64, 24, 0, 0, 1);
        k.convertTo(k, type);
        const cv::Mat identity = cv::Mat::eye(3, 3, type);
        for(const double yaw : {120.0, 180.0}) {
            CAPTURE(yaw);
            const double angle = yaw * CV_PI / 180;
            cv::Mat rotation = (cv::Mat_<double>(3, 3) << std::cos(angle), 0, std::sin(angle), 0, 1, 0, -std::sin(angle), 0, std::cos(angle));
            rotation.convertTo(rotation, type);
            REQUIRE(dai::detail::rectifiedBounds({64, 48}, k, {}, rotation, {64, 48}, k, identity) == cv::Rect(0, 0, 64, 48));
            REQUIRE(dai::detail::rectifiedBounds({64, 48}, k, {}, identity, {64, 48}, k, rotation) == cv::Rect(0, 0, 64, 48));
        }
    }
}

TEST_CASE("Test alignment preserves bounds for forward rectified rays") {
    const cv::Mat k = (cv::Mat_<double>(3, 3) << 64, 0, 32, 0, 64, 24, 0, 0, 1);
    const cv::Mat identity = cv::Mat::eye(3, 3, CV_64F);
    const cv::Mat distortion = (cv::Mat_<double>(1, 5) << -0.1, 0.01, 0.001, -0.002, 0);
    std::vector<cv::Point2f> border;
    for(int x = 0; x <= 64; ++x) {
        border.emplace_back(x, 0);
        border.emplace_back(x, 48);
    }
    for(int y = 0; y <= 48; ++y) {
        border.emplace_back(0, y);
        border.emplace_back(64, y);
    }
    for(const double yaw : {-20.0, 0.0, 20.0}) {
        CAPTURE(yaw);
        const double angle = yaw * CV_PI / 180;
        const cv::Mat rotation = (cv::Mat_<double>(3, 3) << std::cos(angle), 0, std::sin(angle), 0, 1, 0, -std::sin(angle), 0, std::cos(angle));
        std::vector<cv::Point2f> projected;
        cv::undistortPoints(border, projected, k, distortion, rotation, k, cv::TermCriteria(cv::TermCriteria::COUNT, 30, 0.01));
        const cv::Rect expected = cv::boundingRect(projected) | cv::Rect(0, 0, 65, 49);
        REQUIRE(dai::detail::rectifiedBounds({64, 48}, k, distortion, rotation, {64, 48}, k, identity) == expected);
    }
}

TEST_CASE("Test alignment rejects rectified rays too close to the horizon") {
    const cv::Mat sourceK = (cv::Mat_<double>(3, 3) << 1e-6, 0, 32, 0, 1e-6, 24, 0, 0, 1);
    const cv::Mat targetK = (cv::Mat_<double>(3, 3) << 1e9, 0, 32, 0, 1e9, 24, 0, 0, 1);
    const cv::Mat identity = cv::Mat::eye(3, 3, CV_64F);
    const double angle = std::acos(5e-7);
    const cv::Mat rotation = (cv::Mat_<double>(3, 3) << std::cos(angle), 0, std::sin(angle), 0, 1, 0, -std::sin(angle), 0, std::cos(angle));
    // The tiny projection focal length keeps pixel coordinates in range despite near-zero ray depth.
    REQUIRE(dai::detail::rectifiedBounds({64, 48}, sourceK, {}, identity, {64, 48}, targetK, rotation) == cv::Rect(0, 0, 64, 48));
}

TEST_CASE("Test alignment bounds of a turned source hold the whole turned image") {
    const std::array<std::array<float, 3>, 3> k = {{{48.0f, 0.0f, 32.0f}, {0.0f, 48.0f, 32.0f}, {0.0f, 0.0f, 1.0f}}};
    const cv::Mat plainK = dai::matrix::matrix3x3ToCvMat(k);
    const cv::Mat identity = cv::Mat::eye(3, 3, CV_32F);
    for(const float angle : {20.0f, 45.0f}) {
        CAPTURE(angle);
        dai::ImgTransformation turned(64, 64, k);
        turned.addRotation(angle, dai::Point2f(32.0f, 32.0f, false));
        const cv::Mat turnedK = dai::matrix::matrix3x3ToCvMat(turned.getIntrinsicMatrix());
        // The turned image border, turned back into the plain image, on the canvas of the plain image and of the target
        std::vector<cv::Point2f> border, plainBorder;
        for(int i = 0; i <= 64; ++i) {
            border.insert(border.end(), {{float(i), 0.0f}, {float(i), 64.0f}, {0.0f, float(i)}, {64.0f, float(i)}});
        }
        cv::perspectiveTransform(border, plainBorder, dai::matrix::matrix3x3ToCvMat(turned.getMatrixInv()));
        const cv::Rect expected = cv::boundingRect(plainBorder) | cv::Rect(0, 0, 65, 65);
        const cv::Rect bounds =
            dai::detail::rectifiedBounds({64, 64}, turnedK, {}, identity, {64, 64}, plainK, identity, nullptr, dai::detail::rectifiedCameraMatrix(turnedK));
        CAPTURE(expected, bounds);
        CHECK(std::abs(bounds.x - expected.x) <= 1);
        CHECK(std::abs(bounds.y - expected.y) <= 1);
        CHECK(std::abs(bounds.br().x - expected.br().x) <= 1);
        CHECK(std::abs(bounds.br().y - expected.br().y) <= 1);
    }
}

TEST_CASE("Test alignment bounds of a turned source fall back to its footprint") {
    const std::array<std::array<float, 3>, 3> k = {{{48.0f, 0.0f, 40.0f}, {0.0f, 48.0f, 20.0f}, {0.0f, 0.0f, 1.0f}}};
    dai::ImgTransformation turned(80, 40, k);
    turned.addRotation(90.0f, dai::Point2f(40.0f, 20.0f, false));
    const cv::Mat turnedK = dai::matrix::matrix3x3ToCvMat(turned.getIntrinsicMatrix());
    const cv::Mat identity = cv::Mat::eye(3, 3, CV_32F);
    const double angle = 100.0 * CV_PI / 180.0;  // Target rays behind the rectified camera: the geometry gives no usable bounds
    const cv::Mat behind = (cv::Mat_<float>(3, 3) << std::cos(angle), 0, std::sin(angle), 0, 1, 0, -std::sin(angle), 0, std::cos(angle));
    const cv::Rect bounds = dai::detail::rectifiedBounds(
        {80, 40}, turnedK, {}, identity, {80, 40}, dai::matrix::matrix3x3ToCvMat(k), behind, nullptr, dai::detail::rectifiedCameraMatrix(turnedK));
    const cv::Rect expected(20, -20, 40, 80);  // The 80x40 image turned about its centre stands 40 wide and 80 high
    CAPTURE(bounds);
    CHECK(std::abs(bounds.x - expected.x) <= 1);
    CHECK(std::abs(bounds.y - expected.y) <= 1);
    CHECK(std::abs(bounds.br().x - expected.br().x) <= 1);
    CHECK(std::abs(bounds.br().y - expected.br().y) <= 1);
}

TEST_CASE("Test alignment bounds of a turned source throw when its footprint is larger than the canvas limit") {
    const std::array<std::array<float, 3>, 3> k = {{{3000.0f, 0.0f, 2000.0f}, {0.0f, 3000.0f, 1500.0f}, {0.0f, 0.0f, 1.0f}}};
    const cv::Mat plainK = dai::matrix::matrix3x3ToCvMat(k);
    const cv::Mat identity = cv::Mat::eye(3, 3, CV_32F);
    REQUIRE_NOTHROW(
        dai::detail::rectifiedBounds({4000, 3000}, plainK, {}, identity, {4000, 3000}, plainK, identity, nullptr, dai::detail::rectifiedCameraMatrix(plainK)));

    dai::ImgTransformation turned(4000, 3000, k);
    turned.addRotation(45.0f, dai::Point2f(2000.0f, 1500.0f, false));  // The footprint is about 4950x4950, more than the 16 M pixel limit
    const cv::Mat turnedK = dai::matrix::matrix3x3ToCvMat(turned.getIntrinsicMatrix());
    REQUIRE_THROWS_WITH(
        dai::detail::rectifiedBounds({4000, 3000}, turnedK, {}, identity, {4000, 3000}, plainK, identity, nullptr, dai::detail::rectifiedCameraMatrix(turnedK)),
        Catch::Matchers::ContainsSubstring("larger than the limit"));
}

namespace {
bool checkTurnedSourceMaps(unsigned seed) {  // Returns false when the camera model gives no bounds to check for this seed
    std::mt19937 rng(seed);
    const auto uniform = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
    const auto coin = [&]() { return std::bernoulli_distribution(0.5)(rng); };
    const int width = static_cast<int>(uniform(16, 200)), height = static_cast<int>(uniform(16, 200));
    const std::array<std::array<float, 3>, 3> k = {{{float(uniform(0.5, 1.5) * std::max(width, height)), 0.0f, float(uniform(0.2, 0.8) * width)},
                                                    {0.0f, float(uniform(0.5, 1.5) * std::max(width, height)), float(uniform(0.2, 0.8) * height)},
                                                    {0.0f, 0.0f, 1.0f}}};
    const std::vector<float> distortion = {
        float(uniform(-0.15, 0.15)), float(uniform(-0.04, 0.04)), float(uniform(-0.004, 0.004)), float(uniform(-0.004, 0.004)), 0.0f};
    dai::ImgTransformation turned(width, height, k, dai::CameraModel::Perspective, distortion);
    if(coin()) turned.addFlipHorizontal();
    if(coin()) turned.addFlipVertical();
    if(coin()) turned.addRotation(float(uniform(-180, 180)), dai::Point2f(float(uniform(0, width)), float(uniform(0, height)), false));
    if(coin()) turned.addScale(float(uniform(0.5, 2.0)), float(uniform(0.5, 2.0)));
    if(coin()) turned.addTransformation({{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {float(uniform(-1e-4, 1e-4)), float(uniform(-1e-4, 1e-4)), 1.0f}}});
    const cv::Mat plainK = dai::matrix::matrix3x3ToCvMat(k), turnedK = dai::matrix::matrix3x3ToCvMat(turned.getIntrinsicMatrix());
    const cv::Mat toTurned = dai::matrix::matrix3x3ToCvMat(turned.getMatrix());
    const cv::Mat distortionMat(distortion, true);
    const cv::Mat identity = cv::Mat::eye(3, 3, CV_32F);
    const auto plainToTurned = [&](const std::vector<cv::Point2f>& plain) {
        std::vector<cv::Point2f> result;
        cv::perspectiveTransform(plain, result, toTurned);
        return result;
    };

    const cv::Mat rectifiedK = dai::detail::rectifiedCameraMatrix(turnedK);
    REQUIRE(rectifiedK.at<float>(0, 0) > 0.0f);
    REQUIRE(rectifiedK.at<float>(1, 1) > 0.0f);

    // Map: every rectified pixel samples the turned image where the camera model projects its ray
    const cv::Size mapSize(41, 31);
    cv::Mat mapX, mapY;
    dai::detail::initRectifyMap(turnedK, distortionMat, identity, rectifiedK, mapSize, mapX, mapY);
    REQUIRE(mapX.size() == mapSize);
    REQUIRE(mapX.type() == CV_32FC1);
    std::vector<cv::Point3f> rays;
    cv::Matx33d rectifiedKInv;
    cv::Mat(rectifiedK.inv()).convertTo(rectifiedKInv, CV_64F);
    for(int y = 0; y < mapSize.height; ++y) {
        for(int x = 0; x < mapSize.width; ++x) {
            const cv::Vec3d ray = rectifiedKInv * cv::Vec3d(x, y, 1.0);
            rays.emplace_back(ray[0] / ray[2], ray[1] / ray[2], 1.0f);
        }
    }
    std::vector<cv::Point2f> plainPixels;
    cv::projectPoints(rays, cv::Vec3d(), cv::Vec3d(), plainK, distortionMat, plainPixels);
    const auto expected = plainToTurned(plainPixels);
    double maxError = 0.0;
    for(int y = 0; y < mapSize.height; ++y) {
        for(int x = 0; x < mapSize.width; ++x) {
            const auto& e = expected[y * mapSize.width + x];
            const double scale = 1.0 + std::max(std::abs(e.x), std::abs(e.y));
            maxError = std::max(maxError, std::max(std::abs(mapX.at<float>(y, x) - e.x), std::abs(mapY.at<float>(y, x) - e.y)) / scale);
        }
    }
    CAPTURE(maxError);
    CHECK(maxError < 1e-4);

    // Differential: undistorting the turned pixel gives the ray that OpenCV gives for the same point of the plain image
    const cv::TermCriteria criteria(cv::TermCriteria::COUNT, 30, 0.01);
    std::vector<cv::Point2f> plainInside;
    for(int i = 0; i < 64; ++i) plainInside.emplace_back(float(uniform(0.1, 0.9) * width), float(uniform(0.1, 0.9) * height));
    const auto turnedInside = plainToTurned(plainInside);
    std::vector<cv::Point2d> turnedPixels(turnedInside.begin(), turnedInside.end()), normalized;
    dai::detail::undistortToNormalized(turnedPixels, normalized, turnedK, distortionMat, criteria);
    std::vector<cv::Point2f> plainNormalized, plainReprojected;
    cv::undistortPoints(plainInside, plainNormalized, plainK, distortionMat, cv::noArray(), cv::noArray(), criteria);
    std::vector<cv::Point3f> plainRays;
    for(const auto& n : plainNormalized) plainRays.emplace_back(n.x, n.y, 1.0f);
    cv::projectPoints(plainRays, cv::Vec3d(), cv::Vec3d(), plainK, distortionMat, plainReprojected);
    for(size_t i = 0; i < plainInside.size(); ++i) {
        if(cv::norm(plainReprojected[i] - plainInside[i]) > 0.05) continue;  // OpenCV does not invert the lens model here either
        CAPTURE(i, plainInside[i], normalized[i], plainNormalized[i]);
        CHECK(std::abs(normalized[i].x - plainNormalized[i].x) < 1e-3);
        CHECK(std::abs(normalized[i].y - plainNormalized[i].y) < 1e-3);
    }

    // Bounds hold every pixel of the turned source, and the target on the rectified canvas
    const std::array<std::array<float, 3>, 3> smallTargetK = {{{k[0][0], 0.0f, 2.0f}, {0.0f, k[1][1], 2.0f}, {0.0f, 0.0f, 1.0f}}};
    const auto [turnedWidth, turnedHeight] = turned.getSize();
    const cv::Rect bounds = dai::detail::rectifiedBounds({int(turnedWidth), int(turnedHeight)},
                                                         turnedK,
                                                         distortionMat,
                                                         identity,
                                                         {4, 4},
                                                         dai::matrix::matrix3x3ToCvMat(smallTargetK),
                                                         identity,
                                                         nullptr,
                                                         rectifiedK);
    std::vector<cv::Point2d> allTurned, allNormalized;
    for(int y = 0; y <= int(turnedHeight); y += 2) {
        for(int x = 0; x <= int(turnedWidth); x += 2) allTurned.emplace_back(x, y);
    }
    dai::detail::undistortToNormalized(allTurned, allNormalized, turnedK, distortionMat, criteria);
    std::vector<cv::Point3f> allRays;
    for(const auto& n : allNormalized) allRays.emplace_back(float(n.x), float(n.y), 1.0f);
    std::vector<cv::Point2f> allReprojected;
    cv::projectPoints(allRays, cv::Vec3d(), cv::Vec3d(), plainK, distortionMat, allReprojected);
    const auto allReturned = plainToTurned(allReprojected);
    cv::Matx33d rectifiedKd;
    rectifiedK.convertTo(rectifiedKd, CV_64F);
    std::vector<cv::Point2f> onCanvas;
    for(size_t i = 0; i < allNormalized.size(); ++i) {
        if(cv::norm(cv::Point2d(allReturned[i]) - allTurned[i]) > 0.05) return false;  // The turned image reaches past where the lens model inverts
        const auto& n = allNormalized[i];
        const cv::Vec3d pixel = rectifiedKd * cv::Vec3d(n.x, n.y, 1.0);
        onCanvas.emplace_back(float(pixel[0] / pixel[2]), float(pixel[1] / pixel[2]));
    }
    const cv::Rect hull = cv::boundingRect(onCanvas);
    CAPTURE(bounds, hull);
    const bool lensFolds = std::any_of(allNormalized.begin(), allNormalized.end(), [&](const cv::Point2d& n) {
        const double r2 = n.dot(n);
        return 1.0 + 3.0 * distortion[0] * r2 + 5.0 * distortion[1] * r2 * r2 <= 0.0;
    });
    if(lensFolds) return false;  // The border then does not bound the image, for any camera matrix
    CHECK(bounds.x <= hull.x + 1);
    CHECK(bounds.y <= hull.y + 1);
    CHECK(bounds.br().x >= hull.br().x - 1);
    CHECK(bounds.br().y >= hull.br().y - 1);
    return true;
}
}  // namespace

TEST_CASE("Test alignment maps of a turned source match the camera model for random ImageManip transforms") {
    int boundsChecks = 0;
    for(unsigned seed = 0; seed < 200; ++seed) {  // Fixed seeds: each run tests the same 200 transforms
        CAPTURE(seed);
        if(checkTurnedSourceMaps(seed)) ++boundsChecks;
    }
    CAPTURE(boundsChecks);
    CHECK(boundsChecks >= 170);  // 185 of the 200 seeds reach the bounds check on Linux x86_64
}

TEST_CASE("Align MessageGroup validation checks the Y and UV plane spans of a padded NV12 frame") {
    const std::array<std::array<float, 3>, 3> k = {{{4, 0, 2}, {0, 4, 2}, {0, 0, 1}}};
    const dai::ImgTransformation transformation(4, 4, k);
    const auto makeFrame = [&](dai::ImgFrame::Type type, size_t bytes) {
        auto result = std::make_shared<dai::ImgFrame>();
        result->setType(type);
        result->setSize(4, 4);
        result->setData(std::vector<uint8_t>(bytes));
        result->setTransformation(transformation);
        return result;
    };
    const auto depth = makeFrame(dai::ImgFrame::Type::RAW16, 32);
    const auto groupWithNv12 = [&](size_t bytes, unsigned int chromaOffset) {
        auto color = makeFrame(dai::ImgFrame::Type::NV12, bytes);
        color->fb.stride = 4;
        color->fb.p2Offset = chromaOffset;
        dai::MessageGroup group;
        group.add("depth", depth);
        group.add("color", color);
        return group;
    };

    CHECK_NOTHROW(dai::detail::validateAlignGroup(groupWithNv12(40, 32), *depth, transformation));
    CHECK_NOTHROW(dai::detail::validateAlignGroup(groupWithNv12(24, 0), *depth, transformation));
    CHECK_THROWS_WITH(dai::detail::validateAlignGroup(groupWithNv12(39, 32), *depth, transformation), Catch::Matchers::ContainsSubstring("smaller than"));
    CHECK_THROWS_WITH(dai::detail::validateAlignGroup(groupWithNv12(40, 36), *depth, transformation), Catch::Matchers::ContainsSubstring("smaller than"));
    CHECK_THROWS_WITH(dai::detail::validateAlignGroup(groupWithNv12(23, 0), *depth, transformation), Catch::Matchers::ContainsSubstring("smaller than"));
    CHECK_THROWS_WITH(dai::detail::validateAlignGroup(groupWithNv12(40, 48), *depth, transformation), Catch::Matchers::ContainsSubstring("smaller than"));

    const auto groupWithYuv420 = [&](size_t bytes) {
        auto color = makeFrame(dai::ImgFrame::Type::YUV420p, bytes);
        color->fb.stride = 4;
        color->fb.p2Offset = 64;
        color->fb.p3Offset = 128;
        dai::MessageGroup group;
        group.add("depth", depth);
        group.add("color", color);
        return group;
    };
    CHECK_NOTHROW(dai::detail::validateAlignGroup(groupWithYuv420(132), *depth, transformation));
    CHECK_THROWS_WITH(dai::detail::validateAlignGroup(groupWithYuv420(131), *depth, transformation), Catch::Matchers::ContainsSubstring("smaller than"));
}

namespace {
std::shared_ptr<dai::ImgFrame> frame(dai::ImgFrame::Type type, const dai::ImgTransformation& transform, const std::vector<uint8_t>& data) {
    auto result = std::make_shared<dai::ImgFrame>();
    const auto [width, height] = transform.getSize();
    result->setType(type);
    result->setSize(width, height);
    result->setData(data);
    result->setTransformation(transform);
    return result;
}

std::vector<uint8_t> depthBytes(const std::vector<uint16_t>& pixels) {
    std::vector<uint8_t> bytes(pixels.size() * sizeof(uint16_t));
    std::memcpy(bytes.data(), pixels.data(), bytes.size());
    return bytes;
}

uint16_t depthAt(const dai::ImgFrame& image, size_t index) {
    uint16_t value;
    std::memcpy(&value, image.getData().data() + index * sizeof(uint16_t), sizeof(value));
    return value;
}
}  // namespace

TEST_CASE("Align MessageGroup preserves registered colors, depth and metadata", "[align][group]") {
    const std::array<std::array<float, 3>, 3> k = {{{8, 0, 4}, {0, 8, 4}, {0, 0, 1}}};
    const dai::Extrinsics extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation source(8, 8, k, dai::CameraModel::Perspective, {}, extrinsics);
    auto target = source;
    const bool downscale = GENERATE(false, true);
    if(downscale) target.addScale(0.5f, 0.5f);

    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    align->setInterpolation(dai::Interpolation::BICUBIC);
    align->initialConfig->staticDepthPlane = 42;
    auto input = align->input.createInputQueue();
    auto reference = align->inputAlignTo.createInputQueue();
    auto output = align->outputAligned.createOutputQueue();
    auto passthrough = align->passthroughInput.createOutputQueue();

    std::vector<uint16_t> depths(64, 0);
    std::vector<uint8_t> gray(64, 0);
    std::vector<uint8_t> planar(64 * 3, 0);
    // Distinct depth and color values exercise the shared remaps when scaling.
    depths[4 * 8 + 3] = 2000;
    depths[4 * 8 + 4] = 1000;
    gray[4 * 8 + 3] = 50;
    gray[4 * 8 + 4] = 200;
    for(size_t plane = 0; plane < 3; ++plane) {
        planar[plane * 64 + 4 * 8 + 3] = 10 + plane;
        planar[plane * 64 + 4 * 8 + 4] = 100 + plane;
    }
    auto group = std::make_shared<dai::MessageGroup>();
    group->setSequenceNum(123);
    group->setTimestamp(std::chrono::steady_clock::now());
    group->setTimestampSource(dai::SyncProperties::TimestampSource::HOST);
    group->add("depth", frame(dai::ImgFrame::Type::RAW16, source, depthBytes(depths)));
    group->add("gray", frame(dai::ImgFrame::Type::GRAY8, source, gray));
    group->add("rgb", frame(dai::ImgFrame::Type::RGB888p, source, planar));
    const auto [width, height] = target.getSize();
    auto targetFrame = frame(dai::ImgFrame::Type::GRAY8, target, std::vector<uint8_t>(width * height));

    pipeline.start();
    reference->send(targetFrame);
    input->send(group);
    bool timedOut = false;
    auto aligned = output->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(aligned != nullptr);
    CHECK(aligned->getSequenceNum() == 123);
    CHECK(aligned->getTimestamp() == group->getTimestamp());
    CHECK(aligned->getTimestampSource() == group->getTimestampSource());
    CHECK(aligned->getMessageNames() == group->getMessageNames());
    auto depth = aligned->get<dai::ImgFrame>("depth");
    auto color = aligned->get<dai::ImgFrame>("gray");
    auto rgb = aligned->get<dai::ImgFrame>("rgb");
    REQUIRE(depth != nullptr);
    REQUIRE(color != nullptr);
    REQUIRE(rgb != nullptr);
    CHECK(depth->getWidth() == width);
    CHECK(depth->getHeight() == height);
    CHECK(depth->transformation.isEqualTransformation(target));
    const size_t pixel = downscale ? 2 * width + 2 : 4 * width + 4;
    CHECK(depthAt(*depth, pixel) == 1000);
    CHECK(color->getData()[pixel] == 200);
    for(size_t plane = 0; plane < 3; ++plane) CHECK(rgb->getData()[plane * width * height + pixel] == 100 + plane);
    CHECK(depthAt(*depth, 0) == 0);
    CHECK(color->getData()[0] == 0);
    CHECK(passthrough->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut) == group);
    REQUIRE_FALSE(timedOut);

    // A single frame following a group must use the same rectification state.
    reference->send(frame(dai::ImgFrame::Type::GRAY8, source, std::vector<uint8_t>(64)));
    input->send(frame(dai::ImgFrame::Type::GRAY8, source, gray));
    auto single = output->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(single != nullptr);
    CHECK(std::equal(single->getData().begin(), single->getData().end(), gray.begin(), gray.end()));
    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("Align MessageGroup rejects coloring calibration mismatches", "[align][group]") {
    const bool changeIntrinsics = GENERATE(false, true);
    CAPTURE(changeIntrinsics);
    const std::array<std::array<float, 3>, 3> k = {{{8, 0, 4}, {0, 8, 4}, {0, 0, 1}}};
    const dai::Extrinsics extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation source(8, 8, k, dai::CameraModel::Perspective, {}, extrinsics);
    auto colorK = k;
    auto colorExtrinsics = extrinsics;
    if(changeIntrinsics) {
        colorK[0][0] += 1;
    } else {
        colorExtrinsics.translation.x += 1;
    }
    const dai::ImgTransformation coloring(8, 8, colorK, dai::CameraModel::Perspective, {}, colorExtrinsics);
    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    auto input = align->input.createInputQueue();
    auto reference = align->inputAlignTo.createInputQueue();
    auto output = align->outputAligned.createOutputQueue();
    auto group = std::make_shared<dai::MessageGroup>();
    group->add("depth", frame(dai::ImgFrame::Type::RAW16, source, depthBytes(std::vector<uint16_t>(64, 1000))));
    group->add("color", frame(dai::ImgFrame::Type::GRAY8, coloring, std::vector<uint8_t>(64, 100)));
    pipeline.start();
    reference->send(frame(dai::ImgFrame::Type::GRAY8, source, std::vector<uint8_t>(64)));
    input->send(group);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(align->isRunning() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const bool rejected = !align->isRunning();
    pipeline.stop();
    pipeline.wait();
    REQUIRE(rejected);
    CHECK(output->getSize() == 0);
}

TEST_CASE("Grouped depth matches standalone depth and shifts coloring with it", "[align][group]") {
    const float baseline = GENERATE(-100.0f, 0.0f, 100.0f);
    const uint16_t staticDepth = GENERATE(0, 1000);
    CAPTURE(baseline, staticDepth);
    const std::array<std::array<float, 3>, 3> k = {{{8, 0, 4}, {0, 8, 4}, {0, 0, 1}}};
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const dai::Extrinsics sourceExtrinsics(identity, {baseline, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::Extrinsics targetExtrinsics(identity, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation source(8, 8, k, dai::CameraModel::Perspective, {}, sourceExtrinsics);
    const dai::ImgTransformation target(8, 8, k, dai::CameraModel::Perspective, {}, targetExtrinsics);
    std::vector<uint16_t> depths(64);
    std::vector<uint8_t> colors(64);
    for(size_t i = 0; i < depths.size(); ++i) {
        depths[i] = i % 3 == 0 ? 0 : (i % 2 == 0 ? 1000 : 2000);
        colors[i] = depths[i] / 100;
    }
    auto depth = frame(dai::ImgFrame::Type::RAW16, source, depthBytes(depths));
    auto color = frame(dai::ImgFrame::Type::GRAY8, source, colors);
    auto reference = frame(dai::ImgFrame::Type::GRAY8, target, std::vector<uint8_t>(64));
    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    align->setInterpolation(dai::Interpolation::NEAREST_NEIGHBOR);
    align->initialConfig->staticDepthPlane = staticDepth;
    auto input = align->input.createInputQueue();
    auto targetQueue = align->inputAlignTo.createInputQueue();
    auto output = align->outputAligned.createOutputQueue();
    pipeline.start();
    targetQueue->send(reference);
    input->send(depth);
    bool timedOut = false;
    auto standalone = output->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(standalone != nullptr);
    for(bool withColor : {false, true}) {
        CAPTURE(withColor);
        auto group = std::make_shared<dai::MessageGroup>();
        group->add("depth", depth);
        if(withColor) group->add("color", color);
        targetQueue->send(reference);
        input->send(group);
        auto aligned = output->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(aligned != nullptr);
        auto groupedDepth = aligned->get<dai::ImgFrame>("depth");
        REQUIRE(groupedDepth != nullptr);
        CHECK(std::equal(groupedDepth->getData().begin(), groupedDepth->getData().end(), standalone->getData().begin(), standalone->getData().end()));
        CHECK(groupedDepth->transformation.isEqualTransformation(standalone->transformation));
        if(withColor) {
            auto groupedColor = aligned->get<dai::ImgFrame>("color");
            REQUIRE(groupedColor != nullptr);
            for(size_t i = 0; i < groupedColor->getData().size(); ++i) CHECK(groupedColor->getData()[i] == depthAt(*groupedDepth, i) / 100);
        }
    }
    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("Align MessageGroup plane bounds match a per-row reference", "[align][group]") {
    const auto naiveFits = [](const dai::detail::AlignGroupPlane& plane, size_t size) {
        if(plane.rows == 0 || plane.rowBytes == 0 || plane.stride < plane.rowBytes) return false;
        for(size_t row = 0; row < plane.rows; ++row) {
            if(plane.offset + row * plane.stride + plane.rowBytes > size) return false;
        }
        return true;
    };
    const auto seed = std::random_device{}();
    CAPTURE(seed);
    std::mt19937 rng(seed);
    const auto upTo = [&](size_t max) { return std::uniform_int_distribution<size_t>(0, max)(rng); };
    for(int i = 0; i < 20000; ++i) {
        const dai::detail::AlignGroupPlane plane{upTo(300), upTo(40), upTo(40), upTo(48)};
        const size_t size = upTo(2000);
        CAPTURE(plane.offset, plane.rows, plane.rowBytes, plane.stride, size);
        REQUIRE(dai::detail::alignGroupPlaneFits(plane, size) == naiveFits(plane, size));
    }
    constexpr size_t kMax = std::numeric_limits<size_t>::max();
    CHECK_FALSE(dai::detail::alignGroupPlaneFits({kMax, 1, 1, 1}, 16));
    CHECK_FALSE(dai::detail::alignGroupPlaneFits({0, 1, kMax, kMax}, 16));
    CHECK_FALSE(dai::detail::alignGroupPlaneFits({0, kMax, 1, kMax / 2}, kMax));
    CHECK_FALSE(dai::detail::alignGroupPlaneFits({8, 2, 8, 8}, 16));
    CHECK(dai::detail::alignGroupPlaneFits({0, 2, 8, 8}, 16));
    CHECK(dai::detail::alignGroupPlaneFits({0, 1, kMax, kMax}, kMax));
}

TEST_CASE("Align MessageGroup followers equal aligned depth for random geometries", "[align][group]") {
    const auto seed = std::random_device{}();
    CAPTURE(seed);
    std::mt19937 rng(seed);
    const auto uniform = [&](int low, int high) { return std::uniform_int_distribution<int>(low, high)(rng); };

    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    const auto interpolation = GENERATE(dai::Interpolation::NEAREST_NEIGHBOR, dai::Interpolation::BILINEAR);
    const uint16_t staticDepth = GENERATE(0, 700);
    CAPTURE(interpolation, staticDepth);
    align->setInterpolation(interpolation);
    align->initialConfig->staticDepthPlane = staticDepth;
    auto input = align->input.createInputQueue();
    auto targetQueue = align->inputAlignTo.createInputQueue();
    auto output = align->outputAligned.createOutputQueue();
    pipeline.start();

    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for(int iteration = 0; iteration < 25; ++iteration) {
        const int width = uniform(2, 48);
        const int height = uniform(2, 48);
        const int targetWidth = uniform(2, 64);
        const int targetHeight = uniform(2, 64);
        const float focal = static_cast<float>(uniform(4, 60));
        const float baseline = static_cast<float>(uniform(-150, 150));
        CAPTURE(iteration, width, height, targetWidth, targetHeight, focal, baseline);
        const auto intrinsics = [&](int w, int h) {
            const float scale = static_cast<float>(w) / static_cast<float>(width);
            return std::array<std::array<float, 3>, 3>{{{focal * scale, 0, w / 2.0f}, {0, focal * scale, h / 2.0f}, {0, 0, 1}}};
        };
        const dai::Extrinsics sourceExtrinsics(identity, {baseline, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::Extrinsics targetExtrinsics(identity, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::ImgTransformation source(width, height, intrinsics(width, height), dai::CameraModel::Perspective, {}, sourceExtrinsics);
        const dai::ImgTransformation target(
            targetWidth, targetHeight, intrinsics(targetWidth, targetHeight), dai::CameraModel::Perspective, {}, targetExtrinsics);

        std::vector<uint16_t> depths(static_cast<size_t>(width) * height);
        std::vector<uint8_t> rgb(depths.size() * 3);
        for(size_t i = 0; i < depths.size(); ++i) {
            depths[i] = uniform(0, 3) == 0 ? 0 : static_cast<uint16_t>(uniform(1, 65535));
            rgb[3 * i] = depths[i] & 0xff;
            rgb[3 * i + 1] = depths[i] >> 8;
            rgb[3 * i + 2] = depths[i] == 0 ? 0 : 7;
        }
        auto group = std::make_shared<dai::MessageGroup>();
        group->add("depth", frame(dai::ImgFrame::Type::RAW16, source, depthBytes(depths)));
        group->add("copy", frame(dai::ImgFrame::Type::RAW16, source, depthBytes(depths)));
        group->add("rgb", frame(dai::ImgFrame::Type::RGB888i, source, rgb));
        targetQueue->send(frame(dai::ImgFrame::Type::GRAY8, target, std::vector<uint8_t>(static_cast<size_t>(targetWidth) * targetHeight)));
        input->send(group);

        bool timedOut = false;
        auto aligned = output->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(aligned != nullptr);
        const auto depth = aligned->get<dai::ImgFrame>("depth");
        const auto copy = aligned->get<dai::ImgFrame>("copy");
        const auto colors = aligned->get<dai::ImgFrame>("rgb");
        REQUIRE(depth->getWidth() == static_cast<unsigned>(targetWidth));
        REQUIRE(depth->getHeight() == static_cast<unsigned>(targetHeight));
        const bool nearest = interpolation == dai::Interpolation::NEAREST_NEIGHBOR;
        size_t mismatches = 0;
        for(size_t i = 0; i < static_cast<size_t>(targetWidth) * targetHeight; ++i) {
            const uint16_t z = depthAt(*depth, i);
            const auto* color = colors->getData().data() + 3 * i;
            // Pure x translation keeps axial depth, so each nearest-sampled follower is the aligned depth itself; RAW16 is always nearest.
            const bool colorExact = color[0] == (z & 0xff) && color[1] == (z >> 8) && color[2] == (z == 0 ? 0 : 7);
            mismatches += depthAt(*copy, i) != z || (nearest && !colorExact) ? 1 : 0;
        }
        CHECK(mismatches == 0);
    }
    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("Align MessageGroup followers move by the rounded depth shift", "[align][group]") {
    const float baseline = GENERATE(-100.0f, 100.0f);
    const uint16_t z = GENERATE(400, 1333);  // 2.0 px and 0.6 px shifts at f = 8
    CAPTURE(baseline, z);
    const int shift = static_cast<int>(std::lround(8.0f * 100.0f / z)) * (baseline < 0 ? 1 : -1);
    const std::array<std::array<float, 3>, 3> k = {{{8, 0, 8}, {0, 8, 4}, {0, 0, 1}}};
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const dai::ImgTransformation source(
        16, 8, k, dai::CameraModel::Perspective, {}, dai::Extrinsics(identity, {baseline, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER));
    const dai::ImgTransformation target(
        16, 8, k, dai::CameraModel::Perspective, {}, dai::Extrinsics(identity, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER));
    std::vector<uint8_t> columns(128);
    for(size_t i = 0; i < columns.size(); ++i) columns[i] = static_cast<uint8_t>(100 + i % 16);

    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    align->setInterpolation(dai::Interpolation::NEAREST_NEIGHBOR);
    auto input = align->input.createInputQueue();
    auto targetQueue = align->inputAlignTo.createInputQueue();
    auto output = align->outputAligned.createOutputQueue();
    pipeline.start();
    auto group = std::make_shared<dai::MessageGroup>();
    group->add("depth", frame(dai::ImgFrame::Type::RAW16, source, depthBytes(std::vector<uint16_t>(128, z))));
    group->add("column", frame(dai::ImgFrame::Type::GRAY8, source, columns));
    targetQueue->send(frame(dai::ImgFrame::Type::GRAY8, target, std::vector<uint8_t>(128)));
    input->send(group);
    bool timedOut = false;
    auto aligned = output->get<dai::MessageGroup>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(aligned != nullptr);
    const auto column = aligned->get<dai::ImgFrame>("column");
    for(int x = 2; x < 14; ++x) {
        CAPTURE(x);
        CHECK(column->getData()[4 * 16 + x] - 100 - x == shift);
    }
    pipeline.stop();
    pipeline.wait();
}
