#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include "depthai/depthai.hpp"
#include "pipeline/utilities/Alignment/AlignGroup.hpp"
#include "pipeline/utilities/Alignment/RectifiedBounds.hpp"

namespace {

dai::imgproc::Mat3 mat3Of(const cv::Mat& m) {
    cv::Matx33d k;
    m.convertTo(k, CV_64F);
    return dai::imgproc::Mat3({k(0, 0), k(0, 1), k(0, 2), k(1, 0), k(1, 1), k(1, 2), k(2, 0), k(2, 1), k(2, 2)});
}

cv::Mat rectifiedCameraMatrixOf(const cv::Mat& sourceK) {
    const auto k = dai::detail::rectifiedCameraMatrix(mat3Of(sourceK));
    cv::Mat rectifiedK;
    cv::Mat(3, 3, CV_64F, const_cast<double*>(k.values().data())).convertTo(rectifiedK, sourceK.type());
    return rectifiedK;
}

std::vector<double> coefficientsOf(const cv::Mat& m) {
    if(m.empty()) return {};
    cv::Mat values;
    m.convertTo(values, CV_64F);
    return std::vector<double>(values.ptr<double>(), values.ptr<double>() + values.total());
}

void initRectifyMapOf(
    const cv::Mat& sourceK, const cv::Mat& sourceDistortion, const cv::Mat& rotation, const cv::Mat& newK, cv::Size size, cv::Mat& mapX, cv::Mat& mapY) {
    mapX.create(size, CV_32FC1);
    mapY.create(size, CV_32FC1);
    const auto view = [](cv::Mat& m) {
        return dai::imgproc::ImageView::wrap(
            m.data, m.step[0] * static_cast<size_t>(m.rows), m.cols, m.rows, static_cast<std::int64_t>(m.step[0]), dai::imgproc::Elem::F32, 1);
    };
    dai::detail::initRectifyMap(mat3Of(sourceK), coefficientsOf(sourceDistortion), mat3Of(rotation), mat3Of(newK), view(mapX), view(mapY));
}

void undistortToNormalizedOf(
    const std::vector<cv::Point2d>& pixels, std::vector<cv::Point2d>& normalized, const cv::Mat& cameraMatrix, const cv::Mat& distortion, int iterations) {
    std::vector<std::array<double, 2>> points(pixels.size());
    for(size_t i = 0; i < pixels.size(); ++i) points[i] = {pixels[i].x, pixels[i].y};
    const auto result = dai::detail::undistortToNormalized(points, mat3Of(cameraMatrix), coefficientsOf(distortion), iterations);
    normalized.resize(result.size());
    for(size_t i = 0; i < result.size(); ++i) normalized[i] = {result[i][0], result[i][1]};
}

cv::Rect rectifiedBoundsOf(cv::Size sourceSize,
                           const cv::Mat& sourceK,
                           const cv::Mat& sourceDistortion,
                           const cv::Mat& sourceRotation,
                           cv::Size targetSize,
                           const cv::Mat& targetK,
                           const cv::Mat& targetRotation,
                           const cv::Mat& rectifiedK = cv::Mat()) {
    const auto r = dai::detail::rectifiedBounds({sourceSize.width, sourceSize.height},
                                                mat3Of(sourceK),
                                                coefficientsOf(sourceDistortion),
                                                mat3Of(sourceRotation),
                                                {targetSize.width, targetSize.height},
                                                mat3Of(targetK),
                                                mat3Of(targetRotation),
                                                nullptr,
                                                rectifiedK.empty() ? std::nullopt : std::optional<dai::imgproc::Mat3>(mat3Of(rectifiedK)));
    return {r.x, r.y, r.width, r.height};
}

}  // namespace

namespace {
cv::Mat shiftAlongX(const cv::Mat& image, float shift) {
    const int origin = static_cast<int>(std::lrint(-static_cast<double>(shift) * 1024.0)) + 16;
    cv::Mat shifted(image.size(), CV_8UC1);
    for(int y = 0; y < image.rows; ++y) {
        for(int x = 0; x < image.cols; ++x) {
            const int position = (x * 1024 + origin) >> 5;
            const int left = position >> 5;
            const int weight = (position & 31) * 1024;
            const auto at = [&](int column) { return column >= 0 && column < image.cols ? image.at<uint8_t>(y, column) : 0; };
            shifted.at<uint8_t>(y, x) = static_cast<uint8_t>((at(left) * (32768 - weight) + at(left + 1) * weight + 16384) >> 15);
        }
    }
    return shifted;
}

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
        if(turn.angle != 0.0f) turnedTransformation.addRotation(turn.angle, dai::Point2f(SIZE / 2.0f, SIZE / 2.0f, false));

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
            if(!isDepth) expected = shiftAlongX(plain, shift);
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
        if(turn.angle != 0.0f) turnedTransformation.addRotation(turn.angle, dai::Point2f(W / 2.0f, H / 2.0f, false));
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

TEST_CASE("Test Align uses a new static depth plane for gray and depth frames on host") {
    constexpr int W = 320, H = 200;
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const std::array<std::array<float, 3>, 3> k = {{{200, 0, W / 2.0f}, {0, 200, H / 2.0f}, {0, 0, 1}}};
    const auto transformation = [&](float x) {
        const dai::Extrinsics extrinsics(identity, {x, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        return dai::ImgTransformation(W, H, k, dai::CameraModel::Perspective, {}, extrinsics);
    };
    const auto lastFrame = [&](dai::ImgFrame::Type type, const std::vector<uint16_t>& planes) {
        cv::Mat image(H, W, type == dai::ImgFrame::Type::RAW16 ? CV_16UC1 : CV_8UC1);
        cv::RNG(5).fill(image, cv::RNG::UNIFORM, 1, 250);
        dai::Pipeline pipeline(false);
        auto align = pipeline.create<dai::node::Align>();
        align->setRunOnHost(true);
        align->inputConfig.setWaitForMessage(true);
        auto configQueue = align->inputConfig.createInputQueue();
        auto inputQueue = align->input.createInputQueue();
        auto targetQueue = align->inputAlignTo.createInputQueue();
        auto outputQueue = align->outputAligned.createOutputQueue();
        pipeline.start();
        cv::Mat aligned;
        for(const uint16_t plane : planes) {
            auto config = std::make_shared<dai::AlignConfig>();
            config->staticDepthPlane = plane;
            configQueue->send(config);
            auto input = std::make_shared<dai::ImgFrame>();
            input->setCvFrame(image, type);
            input->setTransformation(transformation(75.0f));
            auto target = std::make_shared<dai::ImgFrame>();
            target->setType(dai::ImgFrame::Type::GRAY8);
            target->setSize(W, H);
            target->setTransformation(transformation(0.0f));
            target->setData(std::vector<uint8_t>(W * H));
            targetQueue->send(target);
            inputQueue->send(input);
            bool timedOut = false;
            auto output = outputQueue->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
            REQUIRE_FALSE(timedOut);
            aligned = output->getFrame(true);
        }
        return aligned;
    };
    for(const auto type : {dai::ImgFrame::Type::GRAY8, dai::ImgFrame::Type::RAW16}) {
        CAPTURE(static_cast<int>(type));
        const cv::Mat expected = lastFrame(type, {600});
        CHECK(cv::norm(lastFrame(type, {1000}), expected, cv::NORM_INF) > 0);
        CHECK(cv::norm(lastFrame(type, {1000, 600}), expected, cv::NORM_INF) == 0);
    }
}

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

// The splat order decides which depth wins where a near object covers the background, and a mirrored source reverses it.
TEST_CASE("Test ImageAlign gives the same output for a mirrored depth source on host") {
    constexpr int SIZE = 64;
    const std::array<std::array<float, 3>, 3> k = {{{48.0f, 0.0f, 32.0f}, {0.0f, 48.0f, 32.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::vector<std::vector<float>> identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const dai::Extrinsics targetExtrinsics(identity, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    cv::Mat plain(SIZE, SIZE, CV_16UC1, cv::Scalar(4000)), mirrored;
    plain(cv::Rect(24, 16, 16, 32)).setTo(1000);
    cv::flip(plain, mirrored, 1);

    for(const float baseline : {-100.0f, 100.0f}) {
        CAPTURE(baseline);
        const dai::Extrinsics sourceExtrinsics(identity, {baseline, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::ImgTransformation plainTransformation(SIZE, SIZE, k, dai::CameraModel::Perspective, {}, sourceExtrinsics);
        auto mirroredTransformation = plainTransformation;
        mirroredTransformation.addFlipHorizontal().addTransformation({{{1, 0, -1}, {0, 1, 0}, {0, 0, 1}}});

        std::array<cv::Mat, 2> outputs;
        for(size_t i = 0; i < outputs.size(); ++i) {
            dai::Pipeline pipeline(false);
            auto align = pipeline.create<dai::node::ImageAlign>();
            align->setRunOnHost(true);
            auto inputQueue = align->input.createInputQueue();
            auto targetQueue = align->inputAlignTo.createInputQueue();
            auto outputQueue = align->outputAligned.createOutputQueue();
            auto target = std::make_shared<dai::ImgFrame>();
            target->setType(dai::ImgFrame::Type::GRAY8);
            target->setSize(SIZE, SIZE);
            target->setInstanceNum(static_cast<unsigned int>(dai::CameraBoardSocket::CAM_A));
            target->setTransformation(dai::ImgTransformation(SIZE, SIZE, k, dai::CameraModel::Perspective, {}, targetExtrinsics));
            target->setData(std::vector<uint8_t>(SIZE * SIZE));
            auto input = std::make_shared<dai::ImgFrame>();
            input->setCvFrame(i == 0 ? plain : mirrored, dai::ImgFrame::Type::RAW16);
            input->setInstanceNum(static_cast<unsigned int>(dai::CameraBoardSocket::CAM_B));
            input->setTransformation(i == 0 ? plainTransformation : mirroredTransformation);
            pipeline.start();
            targetQueue->send(target);
            inputQueue->send(input);
            bool timedOut = false;
            auto output = outputQueue->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
            pipeline.stop();
            REQUIRE_FALSE(timedOut);
            REQUIRE(output != nullptr);
            outputs[i] = output->getFrame(true);
        }
        // The near object moves 100 * 48 / 1000 = 4.8 px, the background 1.2 px. Half pixels round the other way in a mirrored
        // image, so the object's edge columns are not compared.
        const int left = baseline > 0 ? 30 : 21;
        const cv::Rect object(left, 18, 13, 28);
        CHECK(cv::countNonZero(outputs[0](object) != 1000) == 0);
        CHECK(cv::countNonZero(outputs[1](object) != 1000) == 0);
    }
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
        REQUIRE(rectifiedBoundsOf({64, 48}, k, distortion, r1, {64, 48}, k, r2) == cv::Rect(0, 0, 64, 48));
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
            REQUIRE(rectifiedBoundsOf({64, 48}, k, {}, rotation, {64, 48}, k, identity) == cv::Rect(0, 0, 64, 48));
            REQUIRE(rectifiedBoundsOf({64, 48}, k, {}, identity, {64, 48}, k, rotation) == cv::Rect(0, 0, 64, 48));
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
        REQUIRE(rectifiedBoundsOf({64, 48}, k, distortion, rotation, {64, 48}, k, identity) == expected);
    }
}

TEST_CASE("Test alignment rejects rectified rays too close to the horizon") {
    const cv::Mat sourceK = (cv::Mat_<double>(3, 3) << 1e-6, 0, 32, 0, 1e-6, 24, 0, 0, 1);
    const cv::Mat targetK = (cv::Mat_<double>(3, 3) << 1e9, 0, 32, 0, 1e9, 24, 0, 0, 1);
    const cv::Mat identity = cv::Mat::eye(3, 3, CV_64F);
    const double angle = std::acos(5e-7);
    const cv::Mat rotation = (cv::Mat_<double>(3, 3) << std::cos(angle), 0, std::sin(angle), 0, 1, 0, -std::sin(angle), 0, std::cos(angle));
    // The tiny projection focal length keeps pixel coordinates in range despite near-zero ray depth.
    REQUIRE(rectifiedBoundsOf({64, 48}, sourceK, {}, identity, {64, 48}, targetK, rotation) == cv::Rect(0, 0, 64, 48));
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
        const cv::Rect bounds = rectifiedBoundsOf({64, 64}, turnedK, {}, identity, {64, 64}, plainK, identity, rectifiedCameraMatrixOf(turnedK));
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
    const cv::Rect bounds =
        rectifiedBoundsOf({80, 40}, turnedK, {}, identity, {80, 40}, dai::matrix::matrix3x3ToCvMat(k), behind, rectifiedCameraMatrixOf(turnedK));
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
    REQUIRE_NOTHROW(rectifiedBoundsOf({4000, 3000}, plainK, {}, identity, {4000, 3000}, plainK, identity, rectifiedCameraMatrixOf(plainK)));

    dai::ImgTransformation turned(4000, 3000, k);
    turned.addRotation(45.0f, dai::Point2f(2000.0f, 1500.0f, false));  // The footprint is about 4950x4950, more than the 16 M pixel limit
    const cv::Mat turnedK = dai::matrix::matrix3x3ToCvMat(turned.getIntrinsicMatrix());
    REQUIRE_THROWS_WITH(rectifiedBoundsOf({4000, 3000}, turnedK, {}, identity, {4000, 3000}, plainK, identity, rectifiedCameraMatrixOf(turnedK)),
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

    const cv::Mat rectifiedK = rectifiedCameraMatrixOf(turnedK);
    REQUIRE(rectifiedK.at<float>(0, 0) > 0.0f);
    REQUIRE(rectifiedK.at<float>(1, 1) > 0.0f);

    // Map: every rectified pixel samples the turned image where the camera model projects its ray
    const cv::Size mapSize(41, 31);
    cv::Mat mapX, mapY;
    initRectifyMapOf(turnedK, distortionMat, identity, rectifiedK, mapSize, mapX, mapY);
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
    undistortToNormalizedOf(turnedPixels, normalized, turnedK, distortionMat, criteria.maxCount);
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
    const cv::Rect bounds = rectifiedBoundsOf(
        {int(turnedWidth), int(turnedHeight)}, turnedK, distortionMat, identity, {4, 4}, dai::matrix::matrix3x3ToCvMat(smallTargetK), identity, rectifiedK);
    std::vector<cv::Point2d> allTurned, allNormalized;
    for(int y = 0; y <= int(turnedHeight); y += 2) {
        for(int x = 0; x <= int(turnedWidth); x += 2) allTurned.emplace_back(x, y);
    }
    undistortToNormalizedOf(allTurned, allNormalized, turnedK, distortionMat, criteria.maxCount);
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

TEST_CASE("Test Align reads a planar frame with a padded stride or with only p1Offset as the tight frame on host") {
    const std::array<std::array<float, 3>, 3> k = {{{60.0f, 0.0f, 32.0f}, {0.0f, 60.0f, 24.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::vector<std::vector<float>> identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const dai::Extrinsics sourceExtrinsics(identity, {3.0f, 1.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::CENTIMETER);
    const dai::Extrinsics targetExtrinsics(identity, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::CENTIMETER);
    const dai::ImgTransformation sourceTransformation(64, 48, k, dai::CameraModel::Perspective, {}, sourceExtrinsics);
    const dai::ImgTransformation targetTransformation(64, 48, k, dai::CameraModel::Perspective, {}, targetExtrinsics);
    const auto align = [&](unsigned int stride, unsigned int p1) {
        dai::Pipeline pipeline(false);
        auto node = pipeline.create<dai::node::Align>();
        node->setRunOnHost(true);
        node->initialConfig->staticDepthPlane = 500;
        auto inputQueue = node->input.createInputQueue();
        auto alignToQueue = node->inputAlignTo.createInputQueue();
        auto outputQueue = node->outputAligned.createOutputQueue();
        auto image = std::make_shared<dai::ImgFrame>();
        image->setType(dai::ImgFrame::Type::BGR888p);
        image->setSize(64, 48);
        image->setInstanceNum(static_cast<unsigned int>(dai::CameraBoardSocket::CAM_B));
        image->setTransformation(sourceTransformation);
        std::vector<uint8_t> data(p1 + 3 * stride * 48, 99);
        for(unsigned int plane = 0; plane < 3; ++plane)
            for(unsigned int y = 0; y < 48; ++y)
                for(unsigned int x = 0; x < 64; ++x) data[p1 + (plane * 48 + y) * stride + x] = static_cast<uint8_t>(x * 3 + y * 5 + plane * 70);
        image->setData(std::move(data));
        image->fb.stride = stride;
        image->fb.p1Offset = p1;
        auto target = std::make_shared<dai::ImgFrame>();
        target->setType(dai::ImgFrame::Type::GRAY8);
        target->setSize(64, 48);
        target->setInstanceNum(static_cast<unsigned int>(dai::CameraBoardSocket::CAM_A));
        target->setTransformation(targetTransformation);
        target->setData(std::vector<uint8_t>(64 * 48));
        pipeline.start();
        alignToQueue->send(target);
        inputQueue->send(image);
        bool timedOut = false;
        auto aligned = outputQueue->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
        pipeline.stop();
        REQUIRE_FALSE(timedOut);
        REQUIRE(aligned != nullptr);
        const auto bytes = aligned->getData();
        return std::vector<uint8_t>(bytes.begin(), bytes.end());
    };
    const auto tight = align(64, 0);
    CHECK(align(72, 0) == tight);
    CHECK(align(64, 16) == tight);
}

// The planes are remapped on their own, so luma and chroma values that no BGR color has pass through unchanged
TEST_CASE("Test Align keeps the bytes of a frame with a plane offset for an unchanged view on host") {
    constexpr int W = 64, H = 48;
    const std::array<std::array<float, 3>, 3> k = {{{48.0f, 0.0f, 32.0f}, {0.0f, 48.0f, 24.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::vector<std::vector<float>> identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const dai::Extrinsics extrinsics(identity, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation transformation(W, H, k, dai::CameraModel::Perspective, {}, extrinsics);
    using Type = dai::ImgFrame::Type;
    const auto type = GENERATE(Type::NV12, Type::YUV420p, Type::RAW8, Type::GRAY8, Type::RAW16, Type::BGR888i);
    const size_t planeOffset = GENERATE(0, 64);
    CAPTURE(static_cast<int>(type), planeOffset);

    const bool yuv = type == Type::NV12 || type == Type::YUV420p;
    std::vector<uint8_t> bytes(yuv ? W * H * 3 / 2 : W * H * dai::ImgFrame::typeToBpp(type));
    std::mt19937 random(5);
    for(auto& byte : bytes) byte = static_cast<uint8_t>(random());

    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    align->setInterpolation(dai::Interpolation::BILINEAR);
    auto inputQueue = align->input.createInputQueue();
    auto targetQueue = align->inputAlignTo.createInputQueue();
    auto outputQueue = align->outputAligned.createOutputQueue();
    const auto makeFrame = [&](dai::ImgFrame::Type frameType, std::vector<uint8_t> data) {
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setType(frameType);
        frame->setSize(W, H);
        frame->setTransformation(transformation);
        frame->setData(std::move(data));
        return frame;
    };
    std::vector<uint8_t> data(planeOffset);
    data.insert(data.end(), bytes.begin(), bytes.end());
    auto input = makeFrame(type, std::move(data));
    input->fb.p1Offset = planeOffset;
    pipeline.start();
    targetQueue->send(makeFrame(dai::ImgFrame::Type::GRAY8, std::vector<uint8_t>(W * H)));
    inputQueue->send(input);
    bool timedOut = false;
    auto output = outputQueue->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
    pipeline.stop();
    REQUIRE_FALSE(timedOut);
    REQUIRE(output != nullptr);
    REQUIRE(output->getType() == type);
    const auto aligned = output->getData();
    REQUIRE(aligned.size() == bytes.size());
    CHECK(std::equal(bytes.begin(), bytes.end(), aligned.begin()));
}

TEST_CASE("Test Align keeps depth holes black in NV12 and YUV420p frames of a MessageGroup on host") {
    constexpr int W = 64, H = 48;
    constexpr uint8_t LUMA = 120, U = 60, V = 200;
    const std::array<std::array<float, 3>, 3> k = {{{50.0f, 0.0f, 32.0f}, {0.0f, 50.0f, 24.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::vector<std::vector<float>> identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const auto transformationAt = [&](float x) {
        return dai::ImgTransformation(
            W, H, k, dai::CameraModel::Perspective, {}, dai::Extrinsics(identity, {x, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER));
    };
    const auto source = transformationAt(40.0f), target = transformationAt(0.0f);  // 2 pixels of shift at a depth of 1 m
    const auto type = GENERATE(dai::ImgFrame::Type::NV12, dai::ImgFrame::Type::YUV420p);
    CAPTURE(static_cast<int>(type));
    const bool interleaved = type == dai::ImgFrame::Type::NV12;
    const auto chromaIndex = [&](int x, int y, int channel) {
        const int pixel = y * (W / 2) + x;
        return W * H + (interleaved ? 2 * pixel + channel : channel * (W * H / 4) + pixel);
    };

    std::vector<uint8_t> color(W * H * 3 / 2, LUMA);
    for(int y = 0; y < H / 2; ++y) {
        for(int x = 0; x < W / 2; ++x) {
            color[chromaIndex(x, y, 0)] = U;
            color[chromaIndex(x, y, 1)] = V;
        }
    }
    std::vector<uint8_t> depth(W * H * 2);
    for(int y = 0; y < H; ++y) {
        for(int x = 0; x < W; ++x) {
            const uint16_t millimeters = (x >= 20 && x < 44 && y >= 12 && y < 36) ? 0 : 1000;
            depth[2 * (y * W + x)] = static_cast<uint8_t>(millimeters);
            depth[2 * (y * W + x) + 1] = static_cast<uint8_t>(millimeters >> 8);
        }
    }

    dai::Pipeline pipeline(false);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(true);
    auto inputQueue = align->input.createInputQueue();
    auto targetQueue = align->inputAlignTo.createInputQueue();
    auto outputQueue = align->outputAligned.createOutputQueue();
    const auto makeFrame = [&](dai::ImgFrame::Type frameType, std::vector<uint8_t> data, const dai::ImgTransformation& transformation) {
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setType(frameType);
        frame->setSize(W, H);
        frame->setTransformation(transformation);
        frame->setData(std::move(data));
        return frame;
    };
    auto group = std::make_shared<dai::MessageGroup>();
    group->add("depth", makeFrame(dai::ImgFrame::Type::RAW16, depth, source));
    group->add("color", makeFrame(type, color, source));
    pipeline.start();
    targetQueue->send(makeFrame(dai::ImgFrame::Type::GRAY8, std::vector<uint8_t>(W * H), target));
    inputQueue->send(group);
    bool timedOut = false;
    auto output = outputQueue->get<dai::MessageGroup>(std::chrono::seconds(10), timedOut);
    pipeline.stop();
    REQUIRE_FALSE(timedOut);
    REQUIRE(output != nullptr);
    const auto aligned = output->get<dai::ImgFrame>("color");
    REQUIRE(aligned != nullptr);
    REQUIRE(aligned->getType() == type);
    const auto data = aligned->getData();
    REQUIRE(data.size() == color.size());
    const auto checkPixel = [&](int x, int y, int luma, int u, int v) {
        CAPTURE(x, y);
        CHECK(static_cast<int>(data[y * W + x]) == luma);
        CHECK(static_cast<int>(data[chromaIndex(x / 2, y / 2, 0)]) == u);
        CHECK(static_cast<int>(data[chromaIndex(x / 2, y / 2, 1)]) == v);
    };
    for(int y = 16; y < 32; y += 2) {
        for(int x = 26; x < 38; x += 2) checkPixel(x, y, 0, 128, 128);
        for(int x = 8; x < 14; x += 2) checkPixel(x, y, LUMA, U, V);
    }
}
