#include <array>
#include <catch2/catch_all.hpp>
#include <cstring>
#include <depthai/common/Point2f.hpp>
#include <depthai/utility/RectificationAlpha.hpp>
#include <depthai/utility/matrixOps.hpp>
#include <limits>
#include <random>
#include <vector>

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include <opencv2/calib3d.hpp>
    #include <opencv2/imgproc.hpp>
#endif

TEST_CASE("Rotation matrix validation accepts proper rotations") {
    REQUIRE_NOTHROW(dai::matrix::validateRotationMatrix3x3({{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}));
    REQUIRE_NOTHROW(dai::matrix::validateRotationMatrix3x3({{0.0f, -1.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}));
}

TEST_CASE("Rotation matrix validation rejects invalid rotations") {
    REQUIRE_THROWS(dai::matrix::validateRotationMatrix3x3({{1.0f, 0.0f}, {0.0f, 1.0f}}));
    REQUIRE_THROWS(dai::matrix::validateRotationMatrix3x3({{2.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}));
    REQUIRE_THROWS(dai::matrix::validateRotationMatrix3x3({{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, -1.0f}}));
    REQUIRE_THROWS(dai::matrix::validateRotationMatrix3x3({{std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}));
}

namespace {

[[maybe_unused]] std::array<std::array<float, 3>, 3> normalizeHomography(const std::array<std::array<float, 3>, 3>& homography) {
    const float scale = homography[2][2];
    REQUIRE(scale != 0.0f);

    std::array<std::array<float, 3>, 3> normalized{};
    for(size_t row = 0; row < 3; ++row) {
        for(size_t col = 0; col < 3; ++col) {
            normalized[row][col] = homography[row][col] / scale;
        }
    }
    return normalized;
}

[[maybe_unused]] std::array<float, 2> transformPoint(const std::array<std::array<float, 3>, 3>& homography, const dai::Point2f& point) {
    const float x = homography[0][0] * point.x + homography[0][1] * point.y + homography[0][2];
    const float y = homography[1][0] * point.x + homography[1][1] * point.y + homography[1][2];
    const float z = homography[2][0] * point.x + homography[2][1] * point.y + homography[2][2];
    REQUIRE(z != 0.0f);
    return {x / z, y / z};
}

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
std::array<std::array<float, 3>, 3> cvHomographyToArray(const cv::Mat& matrix) {
    std::array<std::array<float, 3>, 3> result{};
    for(int row = 0; row < 3; ++row) {
        for(int col = 0; col < 3; ++col) {
            result[row][col] = static_cast<float>(matrix.at<double>(row, col));
        }
    }
    return result;
}

void compareWithOpenCV(const std::array<dai::Point2f, 4>& srcPoints,
                       const std::array<dai::Point2f, 4>& dstPoints,
                       float epsilonMat = 1e-6f,
                       float epsilonPt = 1e-3f) {
    const auto homography = normalizeHomography(dai::matrix::getHomographyMatrix(srcPoints, dstPoints));

    cv::Point2f cvSrcPoints[4];
    cv::Point2f cvDstPoints[4];
    for(int i = 0; i < 4; ++i) {
        cvSrcPoints[i] = cv::Point2f(srcPoints[i].x, srcPoints[i].y);
        cvDstPoints[i] = cv::Point2f(dstPoints[i].x, dstPoints[i].y);
    }

    const auto cvHomography = normalizeHomography(cvHomographyToArray(cv::getPerspectiveTransform(cvSrcPoints, cvDstPoints)));

    for(size_t row = 0; row < 3; ++row) {
        for(size_t col = 0; col < 3; ++col) {
            REQUIRE_THAT(homography[row][col], Catch::Matchers::WithinAbs(cvHomography[row][col], epsilonMat));
        }
    }

    for(size_t i = 0; i < srcPoints.size(); ++i) {
        const auto transformed = transformPoint(homography, srcPoints[i]);
        REQUIRE_THAT(transformed[0], Catch::Matchers::WithinAbs(dstPoints[i].x, epsilonPt));
        REQUIRE_THAT(transformed[1], Catch::Matchers::WithinAbs(dstPoints[i].y, epsilonPt));
    }
}
#endif

}  // namespace

TEST_CASE("radialDistortionLimit is where the distorted radius stops growing") {
    // Each coefficient alone gives a distorted radius with its maximum at 1
    const auto [index, value] = GENERATE(table<size_t, double>({{0, -1.0 / 3}, {1, -1.0 / 5}, {4, -1.0 / 7}, {5, 1.0}, {6, 1.0 / 3}, {7, 1.0 / 5}}));
    std::array<double, 14> coefficients{};
    CHECK(dai::impl::radialDistortionLimit(coefficients) == Catch::Approx(10));
    coefficients[index] = value;
    CAPTURE(index);
    CHECK(dai::impl::radialDistortionLimit(coefficients) == Catch::Approx(1).margin(0.002));
}

TEST_CASE("Small rotation conversion preserves camera center", "[rotation]") {
    const double originalVector[3] = {0, 0, 0.001};
    const auto original = dai::matrix::rvecToRotationMatrix(originalVector);
    const auto rotationVector = dai::matrix::rotationMatrixToVector(original);
    const double convertedVector[3] = {rotationVector[0], rotationVector[1], rotationVector[2]};
    const auto converted = dai::matrix::rvecToRotationMatrix(convertedVector);
    // For t = (5.134, 0, 0) cm, the camera center's Y component is (-R^T t)[1].
    const double originalCenter = -original[0][1] * 5.134;
    const double convertedCenter = -converted[0][1] * 5.134;
    REQUIRE_THAT(convertedCenter, Catch::Matchers::WithinAbs(originalCenter, 1e-7));
}

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
TEST_CASE("Homography matches OpenCV for rectangular warp") {
    const std::array<dai::Point2f, 4> srcPoints = {
        dai::Point2f{0.0f, 0.0f}, dai::Point2f{640.0f, 0.0f}, dai::Point2f{640.0f, 480.0f}, dai::Point2f{0.0f, 480.0f}};
    const std::array<dai::Point2f, 4> dstPoints = {
        dai::Point2f{24.0f, 40.0f}, dai::Point2f{612.0f, 18.0f}, dai::Point2f{590.0f, 458.0f}, dai::Point2f{52.0f, 470.0f}};

    compareWithOpenCV(srcPoints, dstPoints);
}

TEST_CASE("Homography matches OpenCV for arbitrary quadrilateral warp") {
    const std::array<dai::Point2f, 4> srcPoints = {
        dai::Point2f{112.5f, 37.25f}, dai::Point2f{504.75f, 91.0f}, dai::Point2f{468.0f, 356.5f}, dai::Point2f{86.25f, 330.75f}};
    const std::array<dai::Point2f, 4> dstPoints = {
        dai::Point2f{8.0f, 16.0f}, dai::Point2f{420.0f, 4.0f}, dai::Point2f{448.0f, 284.0f}, dai::Point2f{36.0f, 300.0f}};

    compareWithOpenCV(srcPoints, dstPoints);

    const std::array<dai::Point2f, 4> srcPoints2 = {
        dai::Point2f(1830.f / 2, 244.f / 2), dai::Point2f(1846.f / 2, 208.f / 2), dai::Point2f{1875.f / 2, 208.f / 2}, dai::Point2f{1859.f / 2, 245.f / 2}};
    const std::array<dai::Point2f, 4> dstPoints2 = {dai::Point2f{0.f, 0.f}, dai::Point2f{219.f, 0.f}, dai::Point2f{219.f, 159.f}, dai::Point2f{0.f, 159.f}};

    compareWithOpenCV(srcPoints2, dstPoints2);
}

TEST_CASE("vecToCvMat copies a float vector into a 1xN CV_32FC1 row") {
    std::vector<float> v = {1.5f, -2.0f, 3.25f};
    const cv::Mat mat = dai::matrix::vecToCvMat(v);
    REQUIRE(mat.type() == CV_32FC1);
    REQUIRE(mat.size() == cv::Size(3, 1));
    v[0] = 99.0f;  // The result owns its data.
    CHECK(mat.at<float>(0, 0) == 1.5f);
    CHECK(mat.at<float>(0, 1) == -2.0f);
    CHECK(mat.at<float>(0, 2) == 3.25f);

    CHECK(dai::matrix::vecToCvMat({}).empty());
}

TEST_CASE("vecToCvMat keeps every bit for random sizes and special values") {
    const auto seed = GENERATE(take(20, random(0u, 1000000u)));
    INFO("seed " << seed);
    std::mt19937 rng(seed);
    const std::vector<float> specials = {0.0f,
                                         -0.0f,
                                         std::numeric_limits<float>::quiet_NaN(),
                                         std::numeric_limits<float>::infinity(),
                                         -std::numeric_limits<float>::infinity(),
                                         std::numeric_limits<float>::denorm_min(),
                                         std::numeric_limits<float>::max()};
    std::vector<float> v(std::uniform_int_distribution<size_t>(1, 64)(rng));
    for(auto& x : v) x = rng() % 4 == 0 ? specials[rng() % specials.size()] : std::uniform_real_distribution<float>(-1e6f, 1e6f)(rng);

    const cv::Mat mat = dai::matrix::vecToCvMat(v);
    REQUIRE(mat.type() == CV_32FC1);
    REQUIRE(mat.size() == cv::Size(static_cast<int>(v.size()), 1));
    CHECK(std::memcmp(mat.ptr<float>(), v.data(), v.size() * sizeof(float)) == 0);
}

TEST_CASE("initUndistortRectifyMap keeps directions past the lens view outside the image") {
    // Real calibration: the distortion has a pole at radius 1.036, just past the image corner at 0.955
    const cv::Size imageSize(1280, 800);
    const cv::Matx33f camera(794.82147F, 0, 641.36786F, 0, 794.94336F, 393.01129F, 0, 0, 1);
    const std::vector<float> distortion = {32.893223F, -52.78154F, -0.00222247F, 0.00082488F, 20.100363F, 32.060272F, -50.402F, 18.364277F, 0, 0, 0, 0, 0, 0};
    const int mapType = GENERATE(CV_16SC2, CV_32FC1, CV_32FC2);
    cv::Mat map1, map2, cvMap1, cvMap2;

    SECTION("a view inside the limit is the OpenCV map") {
        dai::matrix::initUndistortRectifyMap(camera, distortion, cv::Mat(), camera, imageSize, mapType, map1, map2);
        cv::initUndistortRectifyMap(camera, distortion, cv::Mat(), camera, imageSize, mapType, cvMap1, cvMap2);
        CHECK(cv::norm(map1, cvMap1, cv::NORM_INF) == 0);
        CHECK((map2.empty() ? cvMap2.empty() : cv::norm(map2, cvMap2, cv::NORM_INF) == 0));
    }

    SECTION("letterbox padding samples nothing from the image") {
        const cv::Matx33f letterbox(397.41074F, 0, 320.68393F, 0, 397.47168F, 316.50565F, 0, 0, 1);
        const cv::Size outputSize(640, 640);
        const cv::Mat white(imageSize, CV_8UC1, cv::Scalar(255));
        const auto litPaddingPixels = [&](const cv::Mat& sourceMap1, const cv::Mat& sourceMap2) {
            cv::Mat output;
            cv::remap(white, output, sourceMap1, sourceMap2, cv::INTER_LINEAR, cv::BORDER_CONSTANT);
            return cv::countNonZero(output.rowRange(0, 100)) + cv::countNonZero(output.rowRange(540, 640));
        };
        dai::matrix::initUndistortRectifyMap(camera, distortion, cv::Mat(), letterbox, outputSize, mapType, map1, map2);
        cv::initUndistortRectifyMap(camera, distortion, cv::Mat(), letterbox, outputSize, mapType, cvMap1, cvMap2);
        CHECK(litPaddingPixels(cvMap1, cvMap2) > 1000);
        CHECK(litPaddingPixels(map1, map2) == 0);
        const cv::Range picture(125, 515);
        CHECK(cv::norm(map1.rowRange(picture), cvMap1.rowRange(picture), cv::NORM_INF) == 0);
        if(!map2.empty()) CHECK(cv::norm(map2.rowRange(picture), cvMap2.rowRange(picture), cv::NORM_INF) == 0);
    }

    SECTION("past the limit the source point moves away in a straight line") {
        // r * (1 - r^2 / 3) folds at r = 1, where the distorted radius is 2 / 3
        const std::vector<float> folding = {-1.0F / 3, 0, 0, 0};
        const cv::Matx33f rotation(0.9961947F, 0, 0.0871557F, 0, 1, 0, -0.0871557F, 0, 0.9961947F);
        const cv::Matx33f wide(50, 0, 80, 0, 60, 70, 0, 0, 1);
        const cv::Matx34f projection(50, 0, 80, 7, 0, 60, 70, 0, 0, 0, 1, 0);  // The form that cv::stereoRectify gives
        const cv::Size outputSize(160, 140);
        dai::matrix::initUndistortRectifyMap(camera, folding, rotation, projection, outputSize, mapType, map1, map2);
        cv::Mat mapX, mapY;
        cv::convertMaps(map1, map2, mapX, mapY, CV_32FC1);
        const cv::Matx33d pixelToRay = cv::Matx33d(wide * rotation).inv();
        double maxError = 0;
        for(int row = 0; row < outputSize.height; ++row) {
            for(int col = 0; col < outputSize.width; ++col) {
                const cv::Vec3d ray = pixelToRay * cv::Vec3d(col, row, 1);
                const double x = ray[0] / ray[2], y = ray[1] / ray[2];
                if(std::hypot(x, y) < 1.001) continue;
                maxError = std::max(maxError, std::abs(camera(0, 0) * x * 2 / 3 + camera(0, 2) - mapX.at<float>(row, col)));
                maxError = std::max(maxError, std::abs(camera(1, 1) * y * 2 / 3 + camera(1, 2) - mapY.at<float>(row, col)));
            }
        }
        CHECK(maxError < 0.05);  // The fixed-point map has steps of 1/32 pixel
    }

    SECTION("rays behind the camera sample nothing from the image") {
        const cv::Matx33f rotation(0.5F, 0, 0.8660254F, 0, 1, 0, -0.8660254F, 0, 0.5F);
        const cv::Matx33f wide(80, 0, 320, 0, 80, 200, 0, 0, 1);
        const cv::Size outputSize(640, 400);
        const auto imagePixelsBehindCamera = [&](const cv::Mat& sourceMap1, const cv::Mat& sourceMap2) {
            cv::Mat mapX, mapY;
            cv::convertMaps(sourceMap1, sourceMap2, mapX, mapY, CV_32FC1);
            const cv::Matx33d pixelToRay = cv::Matx33d(wide * rotation).inv();
            int count = 0;
            for(int row = 0; row < outputSize.height; ++row) {
                for(int col = 0; col < outputSize.width; ++col) {
                    const cv::Point2f source(mapX.at<float>(row, col), mapY.at<float>(row, col));
                    if((pixelToRay * cv::Vec3d(col, row, 1))[2] <= 0 && cv::Rect2f(-1, -1, 1282, 802).contains(source)) ++count;
                }
            }
            return count;
        };
        const std::vector<float> folding = {-1.0F / 3, 0, 0, 0};
        dai::matrix::initUndistortRectifyMap(camera, folding, rotation, wide, outputSize, mapType, map1, map2);
        cv::initUndistortRectifyMap(camera, folding, rotation, wide, outputSize, mapType, cvMap1, cvMap2);
        CHECK(imagePixelsBehindCamera(cvMap1, cvMap2) > 0);
        CHECK(imagePixelsBehindCamera(map1, map2) == 0);
    }
}

TEST_CASE("computeRectificationMatrices gives parallel rectified cameras with the baseline on the x axis") {
    const auto seed = GENERATE(take(50, random(0u, 1000000u)));
    INFO("seed " << seed);
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> angle(-0.1f, 0.1f), offAxis(-5.0f, 5.0f), baseline(30.0f, 150.0f), focal(300.0f, 1500.0f);
    const auto intrinsics = [&] {
        const float f = focal(rng);
        return cv::Mat(cv::Matx33f(f, 0.0f, 640.0f + offAxis(rng), 0.0f, f * 1.01f, 400.0f + offAxis(rng), 0.0f, 0.0f, 1.0f));
    };
    const cv::Mat M1 = intrinsics(), M2 = intrinsics();
    const cv::Mat d1 = dai::matrix::vecToCvMat({-0.1f, 0.02f, 0.001f, -0.002f, 0.0f});
    const cv::Mat d2;
    cv::Mat R;
    cv::Rodrigues(cv::Vec3f(angle(rng), angle(rng), angle(rng)), R);
    const float sign = rng() % 2 ? 1.0f : -1.0f;
    const cv::Mat T = dai::matrix::vecToCvMat({sign * baseline(rng), offAxis(rng), offAxis(rng)});

    const auto [R1, R2] = dai::matrix::computeRectificationMatrices(M1, d1, M2, d2, cv::Size(1280, 800), R, T);
    REQUIRE(R1.type() == CV_32FC1);
    REQUIRE(R2.type() == CV_32FC1);

    // R1 and R2 depend only on R and T: other intrinsics, size, and empty vs zero distortion change nothing.
    const auto [otherR1, otherR2] = dai::matrix::computeRectificationMatrices(M2, cv::Mat(), M1, cv::Mat::zeros(1, 14, CV_32FC1), cv::Size(640, 480), R, T);
    CHECK(cv::norm(R1, otherR1, cv::NORM_INF) < 1e-6);
    CHECK(cv::norm(R2, otherR2, cv::NORM_INF) < 1e-6);

    const cv::Mat I = cv::Mat::eye(3, 3, CV_32FC1);
    CHECK(cv::norm(R1 * R1.t(), I, cv::NORM_INF) < 1e-5);
    CHECK(cv::norm(R2 * R2.t(), I, cv::NORM_INF) < 1e-5);
    CHECK(cv::determinant(R1) == Catch::Approx(1.0).margin(1e-5));
    CHECK(cv::determinant(R2) == Catch::Approx(1.0).margin(1e-5));
    CHECK(cv::norm(R2 * R * R1.t(), I, cv::NORM_INF) < 1e-5);

    const cv::Mat rectifiedBaseline = R2 * T.t();
    CHECK(std::abs(rectifiedBaseline.at<float>(1)) < 1e-3f);
    CHECK(std::abs(rectifiedBaseline.at<float>(2)) < 1e-3f);
    CHECK(std::abs(rectifiedBaseline.at<float>(0)) == Catch::Approx(cv::norm(T)).epsilon(1e-5));
}

#else
TEST_CASE("Homography OpenCV comparison requires OpenCV support") {
    SUCCEED("OpenCV support is disabled.");
}
#endif
