// The GPU undistortion mesh of the RVC4 ImageManip holds the values of cv::initUndistortRectifyMap at the mesh points
#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <opencv2/calib3d.hpp>

#include "pipeline/node/ImageManip/rvc4/UndistortMesh.hpp"

namespace {

float sample(const cv::Mat& map, float x, float y) {
    const int x0 = static_cast<int>(x);
    const int y0 = static_cast<int>(y);
    const int x1 = std::min(x0 + 1, map.cols - 1);
    const int y1 = std::min(y0 + 1, map.rows - 1);
    const float tx = x - static_cast<float>(x0);
    const float ty = y - static_cast<float>(y0);
    return map.at<float>(y0, x0) * (1.0f - tx) * (1.0f - ty) + map.at<float>(y0, x1) * tx * (1.0f - ty) + map.at<float>(y1, x0) * (1.0f - tx) * ty
           + map.at<float>(y1, x1) * tx * ty;
}

dai::DistortionRefinement testRefinement() {
    dai::DistortionRefinement refinement;
    refinement.nx = 12;
    refinement.ny = 8;
    refinement.gridBounds = {-0.8, -0.5, 0.8, 0.5};
    for(int i = 0; i < refinement.nx * refinement.ny; ++i) {
        refinement.coefficients.push_back(0.002 * std::sin(i));
        refinement.coefficients.push_back(0.002 * std::cos(i));
    }
    return refinement;
}

}  // namespace

TEST_CASE("RVC4 undistortion mesh matches the full undistortion maps") {
    const std::vector<float> distCoeffs =
        GENERATE(std::vector<float>{-0.1f, 0.02f, 0.0002f, -0.0001f},
                 std::vector<float>{-0.1f, 0.02f, 0.0002f, -0.0001f, 0.01f},
                 std::vector<float>{9.36f, 3.05f, 0.0002f, -0.0001f, 0.094f, 9.71f, 6.14f, 0.77f},
                 std::vector<float>{9.36f, 3.05f, 0.0002f, -0.0001f, 0.094f, 9.71f, 6.14f, 0.77f, 0.0004f, -0.0001f, 0.0003f, 0.0001f},
                 std::vector<float>{9.36f, 3.05f, 0.0002f, -0.0001f, 0.094f, 9.71f, 6.14f, 0.77f, 0.0004f, -0.0001f, 0.0003f, 0.0001f, 0.01f, -0.007f});
    const cv::Size dst = GENERATE(cv::Size(2, 2), cv::Size(5, 9), cv::Size(641, 357), cv::Size(1280, 720), cv::Size(1920, 1080));
    const bool refined = GENERATE(false, true);
    CAPTURE(distCoeffs.size(), dst.width, dst.height, refined);

    const cv::Mat cameraMatrix = (cv::Mat_<float>(3, 3) << 2380, 0, 1927, 0, 2375, 1075, 0, 0, 1);
    const cv::Mat newCameraMatrix = (cv::Mat_<float>(3, 3) << 2380, 0, 1927 - 700, 0, 2375, 1075 - 400, 0, 0, 1);
    const auto refinement = testRefinement();
    const auto mesh = dai::gate::buildUndistortMesh(cameraMatrix, newCameraMatrix, distCoeffs, dst.width, dst.height, refined ? &refinement : nullptr);

    REQUIRE(mesh.width == dai::gate::getUndistortMeshDimension(dst.width));
    REQUIRE(mesh.height == dai::gate::getUndistortMeshDimension(dst.height));
    REQUIRE(mesh.x->size() == mesh.width * mesh.height);
    REQUIRE(mesh.y->size() == mesh.width * mesh.height);

    cv::Mat mapX, mapY;
    cv::initUndistortRectifyMap(cameraMatrix, distCoeffs, cv::Mat(), newCameraMatrix, dst, CV_32FC1, mapX, mapY);
    const dai::utility::DistortionRefinementEvaluator evaluator(refinement, dai::matrix::cvMatToMatrix3x3(cameraMatrix));

    bool allFinite = true;
    double maxError = 0;
    double maxRefinement = 0;
    for(std::size_t row = 0; row < mesh.height; ++row) {
        for(std::size_t col = 0; col < mesh.width; ++col) {
            const float x = static_cast<float>(col) * static_cast<float>(dst.width - 1) / static_cast<float>(mesh.width - 1);
            const float y = static_cast<float>(row) * static_cast<float>(dst.height - 1) / static_cast<float>(mesh.height - 1);
            const std::array<double, 2> plain{{sample(mapX, x, y), sample(mapY, x, y)}};
            const auto expected = refined ? evaluator.refine(plain) : plain;
            const auto i = row * mesh.width + col;
            allFinite = allFinite && std::isfinite((*mesh.x)[i]) && std::isfinite((*mesh.y)[i]);
            maxError = std::max({maxError, std::abs((*mesh.x)[i] - expected[0]), std::abs((*mesh.y)[i] - expected[1])});
            maxRefinement = std::max(maxRefinement, std::abs(expected[0] - plain[0]));
        }
    }
    CHECK(allFinite);
    CHECK(maxError < 0.0003);
    if(refined) CHECK(maxRefinement > 0.1);
}

TEST_CASE("RVC4 undistortion mesh rejects outputs without a mesh cell and unknown lens models") {
    const cv::Mat cameraMatrix = cv::Mat::eye(3, 3, CV_32F);
    CHECK_THROWS(dai::gate::buildUndistortMesh(cameraMatrix, cameraMatrix, {0.1f, 0.f, 0.f}, 100, 100, nullptr));
    CHECK_THROWS(dai::gate::buildUndistortMesh(cameraMatrix, cameraMatrix, {0.1f, 0.f, 0.f, 0.f}, 1, 100, nullptr));
}
