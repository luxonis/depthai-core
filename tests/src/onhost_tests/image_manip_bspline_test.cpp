// The OpenCV undistortion warp of ImageManip applies the B-spline correction, on full and NV12 chroma planes.
#include <catch2/catch_all.hpp>
#include <cstdint>
#include <memory>
#include <vector>

#include "depthai/utility/ImageManipImpl.hpp"

namespace {
constexpr int WIDTH = 240;  // ramp values stay below 256
constexpr int HEIGHT = 180;
constexpr float FOCAL = 150;
constexpr double SHIFT_X = 3, SHIFT_Y = -2;  // px at full resolution

/** Correction that moves every raw pixel by (SHIFT_X, SHIFT_Y) */
dai::BsplineCameraCalibration constantShift() {
    dai::BsplineCameraCalibration c;
    c.width = WIDTH;
    c.height = HEIGHT;
    c.nx = 6;
    c.ny = 5;
    c.gridBounds = {-1, -1, 1, 1};
    for(int i = 0; i < c.nx * c.ny; ++i) {
        c.controlPoints.push_back(SHIFT_X / FOCAL);
        c.controlPoints.push_back(SHIFT_Y / FOCAL);
    }
    return c;
}

/** Remaps a plane whose channel values are x and y and returns the output */
std::vector<uint8_t> remapRamp(dai::impl::UndistortOpenCvImpl& undistort, int width, int height) {
    auto src = std::make_shared<dai::impl::_ImageManipMemory>(width * height * 2);
    auto dst = std::make_shared<dai::impl::_ImageManipMemory>(width * height * 2);
    auto data = src->getOffsetData();
    for(int y = 0; y < height; ++y) {
        for(int x = 0; x < width; ++x) {
            data[2 * (y * width + x)] = static_cast<uint8_t>(x);
            data[2 * (y * width + x) + 1] = static_cast<uint8_t>(y);
        }
    }
    const auto input = [&](std::shared_ptr<dai::impl::_ImageManipMemory> memory) {
        return dai::impl::UndistortInput{static_cast<size_t>(width), static_cast<size_t>(height), static_cast<size_t>(width * 2), 1, 2, memory};
    };
    undistort.undistort(input(src), input(dst), 0);
    auto out = dst->getOffsetData();
    return {out.begin(), out.end()};
}

void checkShift(const std::vector<uint8_t>& out, int width, int height, double shiftX, double shiftY) {
    for(int y = 10; y < height - 10; ++y) {
        for(int x = 10; x < width - 10; ++x) {
            CAPTURE(x, y);
            REQUIRE(out[2 * (y * width + x)] == Catch::Approx(x + shiftX).margin(0.6));
            REQUIRE(out[2 * (y * width + x) + 1] == Catch::Approx(y + shiftY).margin(0.6));
        }
    }
}
}  // namespace

TEST_CASE("The OpenCV undistortion warp applies the B-spline correction on full and half-resolution planes") {
    const std::array<float, 9> k = {FOCAL, 0, WIDTH / 2.f, 0, FOCAL, HEIGHT / 2.f, 0, 0, 1};
    dai::impl::UndistortOpenCvImpl undistort(nullptr);
    undistort.bsplineCorrection = constantShift();
    REQUIRE(undistort.build(k, k, std::vector<float>(14, 0.0f), dai::ImgFrame::Type::NV12, WIDTH, HEIGHT, WIDTH, HEIGHT)
            == dai::impl::Undistort::BuildStatus::ONE_SHOT);
    checkShift(remapRamp(undistort, WIDTH, HEIGHT), WIDTH, HEIGHT, SHIFT_X, SHIFT_Y);
    checkShift(remapRamp(undistort, WIDTH / 2, HEIGHT / 2), WIDTH / 2, HEIGHT / 2, SHIFT_X / 2, SHIFT_Y / 2);
}
