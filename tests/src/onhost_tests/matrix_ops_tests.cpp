#include <catch2/catch_all.hpp>
#include <depthai/utility/matrixOps.hpp>
#include <random>
#include <vector>

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include <opencv2/calib3d.hpp>
#endif

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT

TEST_CASE("vecToCvMat copies a float vector into a 1xN CV_32FC1 row") {
    std::vector<float> v = {1.5f, -2.0f, 3.25f};
    const cv::Mat mat = dai::matrix::vecToCvMat(v);
    REQUIRE(mat.type() == CV_32FC1);
    REQUIRE(mat.size() == cv::Size(3, 1));
    v[0] = 99.0f;
    CHECK(mat.at<float>(0, 0) == 1.5f);
    CHECK(mat.at<float>(0, 1) == -2.0f);
    CHECK(mat.at<float>(0, 2) == 3.25f);

    CHECK(dai::matrix::vecToCvMat({}).empty());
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
#endif
