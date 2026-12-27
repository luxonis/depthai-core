// UndistortOpenCvImpl reuses the map of the frame while a crop moves: the pictures must stay those of cv::initUndistortRectifyMap and cv::remap
#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <memory>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

#include "depthai/utility/ImageManipImpl.hpp"
#include "depthai/utility/VectorMemory.hpp"
#include "depthai/utility/matrixOps.hpp"
#include "utility/CvMatViews.hpp"
#include "utility/UndistortMap.hpp"

namespace {

using Matrix = std::array<float, 9>;
using Status = dai::impl::Undistort::BuildStatus;

struct Step {
    float x;
    float y;
    float scale;
    int width;
    int height;
};

struct Plane {
    cv::Mat image;
    std::shared_ptr<dai::ConvertedOffsetMemory> memory;

    explicit Plane(const cv::Mat& pixels) {
        const auto data = std::make_shared<dai::VectorMemory>(std::vector<uint8_t>(pixels.datastart, pixels.dataend));
        image = cv::Mat(pixels.size(), pixels.type(), data->data());
        memory = std::make_shared<dai::ConvertedOffsetMemory>(data);
    }

    dai::impl::UndistortInput input() const {
        return {static_cast<size_t>(image.cols), static_cast<size_t>(image.rows), image.step, 1, static_cast<uint32_t>(image.channels()), memory};
    }
};

Matrix half(Matrix matrix) {
    for(const int i : {0, 2, 4, 5}) matrix[i] /= 2;
    return matrix;
}

cv::Mat noise(cv::Size size, int type) {
    cv::Mat image(size, type);
    cv::RNG rng(7);
    rng.fill(image, cv::RNG::UNIFORM, 0, 256);
    return image;
}

cv::Mat expected(const cv::Mat& src, Matrix k, Matrix newK, const std::vector<float>& distCoeffs, const dai::DistortionRefinement* refinement, cv::Size size) {
    const cv::Mat cameraMatrix(3, 3, CV_32F, k.data());
    cv::Mat mapX, mapY, map1, map2, dst;
    if(refinement != nullptr) {
        cv::initUndistortRectifyMap(cameraMatrix, distCoeffs, cv::Mat(), cv::Mat(3, 3, CV_32F, newK.data()), size, CV_32FC1, mapX, mapY);
        dai::impl::refineMaps(*refinement, dai::matrix::cvMatToMatrix3x3(cameraMatrix), dai::utility::mutableView(mapX), dai::utility::mutableView(mapY));
        cv::convertMaps(mapX, mapY, map1, map2, CV_16SC2);
    } else {
        cv::initUndistortRectifyMap(cameraMatrix, distCoeffs, cv::Mat(), cv::Mat(3, 3, CV_32F, newK.data()), size, CV_16SC2, map1, map2);
    }
    cv::remap(src, dst, map1, map2, cv::INTER_LINEAR, cv::BORDER_CONSTANT, src.channels() == 2 ? cv::Scalar(127, 127) : cv::Scalar(0));
    return dst;
}

size_t differingBytes(const cv::Mat& a, const cv::Mat& b) {
    return static_cast<size_t>(cv::countNonZero(cv::Mat(a != b).reshape(1)));
}

std::shared_ptr<const dai::DistortionRefinement> testRefinement() {
    auto refinement = std::make_shared<dai::DistortionRefinement>();
    refinement->nx = 12;
    refinement->ny = 8;
    refinement->gridBounds = {-0.8, -0.5, 0.8, 0.5};
    for(int i = 0; i < refinement->nx * refinement->ny; ++i) {
        refinement->coefficients.push_back(0.002 * std::sin(i));
        refinement->coefficients.push_back(0.002 * std::cos(i));
    }
    return refinement;
}

}  // namespace

TEST_CASE("ImageManip undistorts moving crops on the CPU exactly like OpenCV") {
    const bool refined = GENERATE(false, true);
    const auto refinement = refined ? testRefinement() : nullptr;
    const std::vector<float> lens{9.36f, 3.05f, 0.0002f, -0.0001f, 0.094f, 9.71f, 6.14f, 0.77f, 0.0004f, -0.0001f, 0.0003f, 0.0001f, 0.01f, -0.007f};
    const std::vector<float> otherLens{-0.1f, 0.02f, 0.0002f, -0.0001f};
    const cv::Size srcSize(1000, 562);
    const Plane luma(noise(srcSize, CV_8UC1));
    const Plane chroma(noise(srcSize / 2, CV_8UC2));
    const Matrix k{620.f, 0, 507.3f, 0, 618.5f, 276.1f, 0, 0, 1};
    const Matrix otherK{631.f, 0, 499.7f, 0, 630.f, 284.9f, 0, 0, 1};

    dai::impl::UndistortOpenCvImpl undistort(nullptr, refinement);
    const auto check = [&](const Matrix& cameraMatrix, const std::vector<float>& distCoeffs, const Step& step) {
        CAPTURE(refined, distCoeffs.size(), step.x, step.y, step.scale, step.width, step.height);
        Matrix newK = cameraMatrix;
        for(const int i : {0, 4}) newK[i] *= step.scale;
        newK[2] -= step.x;
        newK[5] -= step.y;
        REQUIRE(undistort.build(cameraMatrix, newK, distCoeffs, dai::ImgFrame::Type::NV12, srcSize.width, srcSize.height, step.width, step.height)
                == Status::ONE_SHOT);
        const cv::Size size(step.width, step.height);
        const Plane outLuma(cv::Mat(size, CV_8UC1, cv::Scalar(1)));
        const Plane outChroma(cv::Mat(size / 2, CV_8UC2, cv::Scalar(1, 1)));
        undistort.undistort(luma.input(), outLuma.input(), 0);
        undistort.undistort(chroma.input(), outChroma.input(), 1);
        CHECK(differingBytes(outLuma.image, expected(luma.image, cameraMatrix, newK, distCoeffs, refinement.get(), size)) == 0);
        CHECK(differingBytes(outChroma.image, expected(chroma.image, half(cameraMatrix), half(newK), distCoeffs, refinement.get(), size / 2)) == 0);
    };

    const std::vector<Step> steps{{0, 0, 1, 640, 360},
                                  {2, 2, 1, 640, 360},
                                  {131, 77, 1, 640, 360},
                                  {360, 202, 1, 640, 360},
                                  {360, 202, 1, 320, 240},
                                  {10.5f, 4, 1, 640, 360},
                                  {10, 3.25f, 1, 640, 360},
                                  {-20, -8, 1, 640, 360},
                                  {500, 300, 1, 640, 360},
                                  {40, 30, 0.75f, 640, 360},
                                  {4, 6, 1, 640, 360},
                                  {0, 0, 1, 1000, 562}};
    for(const auto& step : steps) check(k, lens, step);
    for(const auto& step : steps) check(otherK, lens, step);
    for(const auto& step : steps) check(otherK, otherLens, step);
}
