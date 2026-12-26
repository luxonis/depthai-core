#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <memory>
#include <opencv2/core.hpp>
#include <vector>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImageFiltersConfig.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/ImageFilters.hpp"

namespace {

cv::Mat makeDepthPattern16(int height = 32, int width = 32) {
    cv::Mat mat(height, width, CV_16UC1);
    for(int y = 0; y < height; ++y) {
        for(int x = 0; x < width; ++x) {
            uint16_t val = static_cast<uint16_t>(1000 + (x * 13) + (y * 7) + (((x + y) % 2) ? 18 : 0));
            if(x > width / 2) {
                val = static_cast<uint16_t>(val + 60);
            }
            if(y == height / 2 && x >= 8 && x <= 11) {
                val = 0;
            }
            mat.at<uint16_t>(y, x) = val;
        }
    }
    return mat;
}

cv::Mat makeDepthPattern8(int height = 32, int width = 32) {
    cv::Mat mat(height, width, CV_8UC1);
    for(int y = 0; y < height; ++y) {
        for(int x = 0; x < width; ++x) {
            int val = 40 + (x * 3) + (y * 2) + (((x + y) % 2) ? 14 : 0);
            if(x > width / 2) {
                val += 35;
            }
            if(y == height / 2 && x >= 8 && x <= 11) {
                val = 0;
            }
            mat.at<uint8_t>(y, x) = static_cast<uint8_t>(val & 0xFF);
        }
    }
    return mat;
}

std::shared_ptr<dai::ImgFrame> makeFrame(const cv::Mat& mat, dai::ImgFrame::Type type, int64_t seq) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setCvFrame(mat, type);
    frame->setSequenceNum(seq);
    return frame;
}

std::vector<uint8_t> getFrameBytes(const std::shared_ptr<dai::ImgFrame>& frame) {
    const auto span = frame->getData();
    return std::vector<uint8_t>(span.begin(), span.end());
}

std::vector<uint8_t> runStaticFilter(const dai::FilterParams& params, const cv::Mat& inputMat, dai::ImgFrame::Type type) {
    dai::Pipeline pipeline(false);
    auto node = pipeline.create<dai::node::ImageFilters>();
    node->setRunOnHost(true);
    node->initialConfig->insertFilter(params);
    auto outQueue = node->output.createOutputQueue();
    pipeline.start();

    node->input.send(makeFrame(inputMat, type, 0));
    bool timedOut = false;
    auto out = outQueue->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
    pipeline.stop();
    pipeline.wait();

    REQUIRE_FALSE(timedOut);
    REQUIRE(out != nullptr);
    return getFrameBytes(out);
}

std::vector<uint8_t> runUpdatedFilter(const dai::FilterParams& initialParams,
                                      const dai::FilterParams& updatedParams,
                                      const cv::Mat& inputMat,
                                      dai::ImgFrame::Type type,
                                      std::vector<uint8_t>* initialOutput = nullptr) {
    dai::Pipeline pipeline(false);
    auto node = pipeline.create<dai::node::ImageFilters>();
    node->setRunOnHost(true);
    node->initialConfig->insertFilter(initialParams);
    auto outQueue = node->output.createOutputQueue();
    pipeline.start();

    bool timedOut = false;
    node->input.send(makeFrame(inputMat, type, 0));
    auto firstOut = outQueue->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(firstOut != nullptr);
    if(initialOutput != nullptr) {
        *initialOutput = getFrameBytes(firstOut);
    }

    auto cfg = std::make_shared<dai::ImageFiltersConfig>();
    cfg->updateFilterAtIndex(0, updatedParams);
    node->inputConfig.send(cfg);

    // Send a barrier frame so the node drains inputConfig before processing the test frame.
    node->input.send(makeFrame(inputMat, type, 1));
    auto barrierOut = outQueue->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(barrierOut != nullptr);

    node->input.send(makeFrame(inputMat, type, 2));
    auto updatedOut = outQueue->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
    pipeline.stop();
    pipeline.wait();

    REQUIRE_FALSE(timedOut);
    REQUIRE(updatedOut != nullptr);
    return getFrameBytes(updatedOut);
}

}  // namespace

TEST_CASE("ImageFilters SpatialFilter runtime update matches fresh initialization (runtime-config equivalence)", "[onhost]") {
    const cv::Mat depth16 = makeDepthPattern16();
    const cv::Mat depth8 = makeDepthPattern8();

    dai::SpatialFilterParams initial;
    initial.enable = true;
    initial.alpha = 0.9f;
    initial.delta = 5;
    initial.numIterations = 1;
    initial.holeFillingRadius = 0;

    SECTION("Full parameter update on RAW16 matches fresh SpatialFilter initialization") {
        dai::SpatialFilterParams updated;
        updated.enable = true;
        updated.alpha = 0.2f;
        updated.delta = 120;
        updated.numIterations = 4;
        updated.holeFillingRadius = 5;

        const auto expected = runStaticFilter(updated, depth16, dai::ImgFrame::Type::RAW16);
        std::vector<uint8_t> beforeUpdate;
        const auto actual = runUpdatedFilter(initial, updated, depth16, dai::ImgFrame::Type::RAW16, &beforeUpdate);

        REQUIRE(beforeUpdate != expected);
        CHECK(actual == expected);
    }

    SECTION("Individual SpatialFilter parameters take effect on runtime update") {
        struct Case {
            const char* name;
            dai::SpatialFilterParams updated;
        };

        auto base = initial;
        base.alpha = 0.35f;
        base.delta = 40;
        base.numIterations = 2;
        base.holeFillingRadius = 2;

        auto diffAlpha = base;
        diffAlpha.alpha = 0.85f;

        auto diffDelta = base;
        diffDelta.delta = 120;

        auto diffIter = base;
        diffIter.numIterations = 5;

        auto diffHole = base;
        diffHole.holeFillingRadius = 6;

        const std::vector<Case> cases = {
            {"alpha", diffAlpha},
            {"delta", diffDelta},
            {"numIterations", diffIter},
            {"holeFillingRadius", diffHole},
        };

        for(const auto& testCase : cases) {
            CAPTURE(testCase.name);
            const auto expected = runStaticFilter(testCase.updated, depth16, dai::ImgFrame::Type::RAW16);
            std::vector<uint8_t> beforeUpdate;
            const auto actual = runUpdatedFilter(base, testCase.updated, depth16, dai::ImgFrame::Type::RAW16, &beforeUpdate);
            REQUIRE(beforeUpdate != expected);
            CHECK(actual == expected);
        }
    }

    SECTION("Runtime update on RAW8 matches fresh SpatialFilter initialization") {
        dai::SpatialFilterParams updated;
        updated.enable = true;
        updated.alpha = 0.25f;
        updated.delta = 80;
        updated.numIterations = 3;
        updated.holeFillingRadius = 5;

        const auto expected = runStaticFilter(updated, depth8, dai::ImgFrame::Type::RAW8);
        std::vector<uint8_t> beforeUpdate;
        const auto actual = runUpdatedFilter(initial, updated, depth8, dai::ImgFrame::Type::RAW8, &beforeUpdate);

        REQUIRE(beforeUpdate != expected);
        CHECK(actual == expected);
    }

    SECTION("Disabling SpatialFilter at runtime produces exact identity") {
        dai::SpatialFilterParams disabled = initial;
        disabled.enable = false;

        const auto inputBytes = getFrameBytes(makeFrame(depth16, dai::ImgFrame::Type::RAW16, 0));
        const auto actual = runUpdatedFilter(initial, disabled, depth16, dai::ImgFrame::Type::RAW16);
        CHECK(actual == inputBytes);
    }
}

TEST_CASE("ImageFilters MedianFilter and SpeckleFilter runtime updates match fresh initialization", "[onhost]") {
    const cv::Mat depth16 = makeDepthPattern16();

    SECTION("MedianFilter runtime update") {
        const auto expected = runStaticFilter(dai::MedianFilterParams::KERNEL_5x5, depth16, dai::ImgFrame::Type::RAW16);
        std::vector<uint8_t> beforeUpdate;
        const auto actual =
            runUpdatedFilter(dai::MedianFilterParams::KERNEL_3x3, dai::MedianFilterParams::KERNEL_5x5, depth16, dai::ImgFrame::Type::RAW16, &beforeUpdate);
        REQUIRE(beforeUpdate != expected);
        CHECK(actual == expected);
    }

    SECTION("SpeckleFilter runtime update") {
        dai::SpeckleFilterParams initial;
        initial.enable = false;
        initial.speckleRange = 10;
        initial.differenceThreshold = 50;

        dai::SpeckleFilterParams updated;
        updated.enable = true;
        updated.speckleRange = 80;
        updated.differenceThreshold = 5;

        const auto expected = runStaticFilter(updated, depth16, dai::ImgFrame::Type::RAW16);
        std::vector<uint8_t> beforeUpdate;
        const auto actual = runUpdatedFilter(initial, updated, depth16, dai::ImgFrame::Type::RAW16, &beforeUpdate);
        REQUIRE(beforeUpdate != expected);
        CHECK(actual == expected);
    }
}
