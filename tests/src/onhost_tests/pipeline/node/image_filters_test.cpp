#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstring>
#include <memory>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/ImageFilters.hpp"

namespace {

cv::Mat filtered(const cv::Mat& disparity, const dai::FilterParams& params) {
    dai::Pipeline pipeline(false);
    auto filters = pipeline.create<dai::node::ImageFilters>();
    filters->setRunOnHost(true);
    filters->initialConfig->insertFilter(params);
    auto input = filters->input.createInputQueue();
    auto output = filters->output.createOutputQueue();
    pipeline.start();

    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(dai::ImgFrame::Type::RAW16);
    frame->setSize(disparity.cols, disparity.rows);
    frame->setData({disparity.data, disparity.data + disparity.total() * disparity.elemSize()});
    input->send(frame);
    bool timedOut = false;
    auto result = output->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
    pipeline.stop();
    REQUIRE_FALSE(timedOut);
    REQUIRE(result != nullptr);
    REQUIRE(result->getData().size() == disparity.total() * disparity.elemSize());
    cv::Mat values(disparity.size(), CV_16UC1);
    std::memcpy(values.data, result->getData().data(), result->getData().size());
    return values;
}

// Flat areas with noise, small blobs and holes, as a disparity map has
cv::Mat disparityLike(cv::Size size) {
    cv::Mat coarse(size.height / 16 + 1, size.width / 16 + 1, CV_16UC1), disparity, noise(size, CV_16UC1), holes(size, CV_8UC1);
    cv::RNG random(11);
    random.fill(coarse, cv::RNG::UNIFORM, 100, 1500);
    cv::resize(coarse, disparity, size, 0, 0, cv::INTER_NEAREST);
    random.fill(noise, cv::RNG::UNIFORM, 0, 3);
    disparity += noise;
    random.fill(holes, cv::RNG::UNIFORM, 0, 100);
    disparity.setTo(0, holes < 20);
    return disparity;
}

}  // namespace

TEST_CASE("ImageFilters on the host gives the speckle result of OpenCV", "[ImageFilters]") {
    const cv::Size size = GENERATE(cv::Size(640, 400), cv::Size(333, 201));
    const auto range = GENERATE(1u, 50u, 200u);
    const auto difference = GENERATE(0u, 2u, 40u);
    CAPTURE(size.width, size.height, range, difference);
    const cv::Mat disparity = disparityLike(size);
    dai::filters::params::SpeckleFilter speckle;
    speckle.enable = true;
    speckle.speckleRange = range;
    speckle.differenceThreshold = difference;

    cv::Mat expected = disparity.clone();
    cv::Mat asSigned(expected.rows, expected.cols, CV_16SC1, expected.data);
    cv::filterSpeckles(asSigned, 0, static_cast<int>(range), static_cast<int>(difference));
    CHECK(cv::norm(filtered(disparity, speckle), expected, cv::NORM_INF) == 0);
}

TEST_CASE("ImageFilters on the host gives the median of OpenCV", "[ImageFilters]") {
    const cv::Size size = GENERATE(cv::Size(640, 400), cv::Size(333, 201));  // The second size has no fast path
    const auto kernel = GENERATE(dai::filters::params::MedianFilter::KERNEL_3x3, dai::filters::params::MedianFilter::KERNEL_5x5);
    CAPTURE(size.width, size.height, static_cast<int>(kernel));
    const cv::Mat disparity = disparityLike(size);
    cv::Mat expected;
    cv::medianBlur(disparity, expected, static_cast<int>(kernel));
    CHECK(cv::norm(filtered(disparity, kernel), expected, cv::NORM_INF) == 0);
}
