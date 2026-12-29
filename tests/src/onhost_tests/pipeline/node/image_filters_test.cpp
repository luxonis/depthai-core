#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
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

// Flat areas with noise, small blobs and holes, as a disparity map has
cv::Mat makeDisparityLike(cv::Size size) {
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

std::vector<uint8_t> bytesOf(const cv::Mat& mat) {
    return {mat.data, mat.data + mat.total() * mat.elemSize()};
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

std::vector<uint8_t> runFilter(const dai::FilterParams& params, const std::vector<std::shared_ptr<dai::ImgFrame>>& frames) {
    dai::Pipeline pipeline(false);
    auto node = pipeline.create<dai::node::ImageFilters>();
    node->setRunOnHost(true);
    node->initialConfig->insertFilter(params);
    auto outQueue = node->output.createOutputQueue();
    pipeline.start();

    std::shared_ptr<dai::ImgFrame> out;
    for(const auto& frame : frames) {
        node->input.send(frame);
        bool timedOut = false;
        out = outQueue->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(out != nullptr);
    }
    return getFrameBytes(out);
}

std::vector<uint8_t> runStaticFilter(const dai::FilterParams& params, const cv::Mat& inputMat, dai::ImgFrame::Type type) {
    return runFilter(params, {makeFrame(inputMat, type, 0)});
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

TEST_CASE("ImageFilters on the host gives the speckle result of OpenCV", "[onhost]") {
    const cv::Size size = GENERATE(cv::Size(640, 400), cv::Size(333, 201));
    const auto range = GENERATE(1u, 50u, 200u);
    const auto difference = GENERATE(0u, 2u, 40u);
    CAPTURE(size.width, size.height, range, difference);
    const cv::Mat disparity = makeDisparityLike(size);
    dai::filters::params::SpeckleFilter speckle;
    speckle.enable = true;
    speckle.speckleRange = range;
    speckle.differenceThreshold = difference;

    cv::Mat expected = disparity.clone();
    cv::Mat asSigned(expected.rows, expected.cols, CV_16SC1, expected.data);
    cv::filterSpeckles(asSigned, 0, static_cast<int>(range), static_cast<int>(difference));
    CHECK(runStaticFilter(speckle, disparity, dai::ImgFrame::Type::RAW16) == bytesOf(expected));

    cv::Mat disparity8;
    disparity.convertTo(disparity8, CV_8U, 0.125);
    expected = disparity8.clone();
    cv::filterSpeckles(expected, 0, static_cast<int>(range), static_cast<int>(difference));
    CHECK(runStaticFilter(speckle, disparity8, dai::ImgFrame::Type::RAW8) == bytesOf(expected));
}

TEST_CASE("ImageFilters on the host gives the median of OpenCV", "[onhost]") {
    const cv::Size size = GENERATE(cv::Size(640, 400), cv::Size(333, 201));  // The second size ends in an incomplete vector and an odd row
    const auto kernel = GENERATE(dai::filters::params::MedianFilter::KERNEL_3x3, dai::filters::params::MedianFilter::KERNEL_5x5);
    CAPTURE(size.width, size.height, static_cast<int>(kernel));
    const cv::Mat disparity = makeDisparityLike(size);
    cv::Mat expected;
    cv::medianBlur(disparity, expected, static_cast<int>(kernel));
    CHECK(runStaticFilter(kernel, disparity, dai::ImgFrame::Type::RAW16) == bytesOf(expected));

    cv::Mat disparity8;
    disparity.convertTo(disparity8, CV_8U, 0.125);
    cv::medianBlur(disparity8, expected, static_cast<int>(kernel));
    CHECK(runStaticFilter(kernel, disparity8, dai::ImgFrame::Type::RAW8) == bytesOf(expected));
}

TEST_CASE("ImageFilters TemporalFilter gives a frame of a new size or type the same output as a new filter", "[onhost]") {
    dai::TemporalFilterParams params;
    params.enable = true;
    params.persistencyMode = dai::TemporalFilterParams::PersistencyMode::PERSISTENCY_INDEFINITELY;
    const auto raw16 = [](const cv::Mat& mat) { return makeFrame(mat, dai::ImgFrame::Type::RAW16, 0); };

    const auto earlier = raw16(cv::Mat(32, 32, CV_16UC1, cv::Scalar(1000)));
    const auto next = GENERATE_COPY(raw16(makeDepthPattern16(16, 64)),
                                    raw16(makeDepthPattern16(16, 32)),
                                    makeFrame(makeDepthPattern8(), dai::ImgFrame::Type::RAW8, 0),
                                    raw16(makeDepthPattern16(800, 1280)));
    CAPTURE(next->getWidth(), next->getHeight(), next->getType());
    CHECK(runFilter(params, {earlier, next}) == runFilter(params, {next}));
}

TEST_CASE("ToFDepthConfidenceFilter handles RAW8, RAW16, zero pixels, and clamping without overflow", "[onhost]") {
    auto runToFConfidence = [](const cv::Mat& depthMat, dai::ImgFrame::Type depthType, const cv::Mat& ampMat, dai::ImgFrame::Type ampType, float threshold) {
        dai::Pipeline pipeline(false);
        auto node = pipeline.create<dai::node::ToFDepthConfidenceFilter>();
        node->setRunOnHost(true);
        node->initialConfig->confidenceThreshold = threshold;
        auto depthQueue = node->filteredDepth.createOutputQueue();
        auto confQueue = node->confidence.createOutputQueue();
        pipeline.start();

        node->depth.send(makeFrame(depthMat, depthType, 1));
        node->amplitude.send(makeFrame(ampMat, ampType, 1));

        bool timedOut = false;
        auto outDepth = depthQueue->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(outDepth != nullptr);

        auto outConf = confQueue->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(outConf != nullptr);

        pipeline.stop();
        pipeline.wait();
        return std::make_pair(outDepth, outConf);
    };

    constexpr int width = 16;
    constexpr int height = 12;
    constexpr std::size_t expectedBytes = static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * sizeof(uint16_t);
    constexpr unsigned int expectedStride = static_cast<unsigned int>(width * sizeof(uint16_t));

    SECTION("RAW8 inputs produce exact RAW16 outputs without buffer overflow") {
        cv::Mat depth8(height, width, CV_8UC1, cv::Scalar(200));
        cv::Mat amp8(height, width, CV_8UC1, cv::Scalar(10));

        // Pixel (0, 0): d=200, a=10 -> conf = (10 / sqrt(100)) * 100 = 100 >= 50 -> keep depth
        // Pixel (0, 1): d=200, a=1 -> conf = (1 / 10) * 100 = 10 < 50 -> filtered to 0
        amp8.at<uint8_t>(0, 1) = 1;
        // Pixel (0, 2): zero amplitude -> conf = 65535 (no UB), keep depth
        depth8.at<uint8_t>(0, 2) = 120;
        amp8.at<uint8_t>(0, 2) = 0;
        // Pixel (0, 3): zero depth -> conf = 65535 (no UB), depth = 0
        depth8.at<uint8_t>(0, 3) = 0;
        amp8.at<uint8_t>(0, 3) = 50;

        auto [outDepth, outConf] = runToFConfidence(depth8, dai::ImgFrame::Type::RAW8, amp8, dai::ImgFrame::Type::RAW8, 50.0f);
        REQUIRE(outDepth->getType() == dai::ImgFrame::Type::RAW16);
        REQUIRE(outConf->getType() == dai::ImgFrame::Type::RAW16);
        REQUIRE(outDepth->getStride() == expectedStride);
        REQUIRE(outConf->getStride() == expectedStride);
        REQUIRE(outDepth->getData().size() == expectedBytes);
        REQUIRE(outConf->getData().size() == expectedBytes);

        const cv::Mat filtered = outDepth->getCvFrame();
        const cv::Mat conf = outConf->getCvFrame();
        REQUIRE(filtered.type() == CV_16UC1);
        REQUIRE(conf.type() == CV_16UC1);
        CHECK(filtered.at<uint16_t>(0, 0) == 200);
        CHECK(conf.at<uint16_t>(0, 0) == 100);
        CHECK(filtered.at<uint16_t>(0, 1) == 0);
        CHECK(conf.at<uint16_t>(0, 1) == 10);
        CHECK(filtered.at<uint16_t>(0, 2) == 120);
        CHECK(conf.at<uint16_t>(0, 2) == 65535);
        CHECK(filtered.at<uint16_t>(0, 3) == 0);
        CHECK(conf.at<uint16_t>(0, 3) == 65535);
    }

    SECTION("RAW16 inputs allocate exact RAW16 size and clamp overflowing confidence") {
        cv::Mat depth16(height, width, CV_16UC1, cv::Scalar(2000));
        cv::Mat amp16(height, width, CV_16UC1, cv::Scalar(200));

        // Pixel (0, 1): low confidence (d=2000, a=10 -> conf ~ 31 < 500 -> filtered to 0)
        amp16.at<uint16_t>(0, 1) = 10;
        // Pixel (0, 2): zero amplitude -> conf = 65535
        depth16.at<uint16_t>(0, 2) = 1500;
        amp16.at<uint16_t>(0, 2) = 0;
        // Pixel (0, 3): zero depth -> conf = 65535
        depth16.at<uint16_t>(0, 3) = 0;
        amp16.at<uint16_t>(0, 3) = 500;
        // Pixel (0, 4): huge confidence (a=60000, d=2 -> 6e6 -> clamped to 65535 without UB)
        depth16.at<uint16_t>(0, 4) = 2;
        amp16.at<uint16_t>(0, 4) = 60000;

        auto [outDepth, outConf] = runToFConfidence(depth16, dai::ImgFrame::Type::RAW16, amp16, dai::ImgFrame::Type::RAW16, 500.0f);
        REQUIRE(outDepth->getType() == dai::ImgFrame::Type::RAW16);
        REQUIRE(outConf->getType() == dai::ImgFrame::Type::RAW16);
        REQUIRE(outDepth->getStride() == expectedStride);
        REQUIRE(outConf->getStride() == expectedStride);
        REQUIRE(outDepth->getData().size() == expectedBytes);
        REQUIRE(outConf->getData().size() == expectedBytes);

        const cv::Mat filtered = outDepth->getCvFrame();
        const cv::Mat conf = outConf->getCvFrame();
        CHECK(filtered.at<uint16_t>(0, 0) == 2000);
        CHECK(conf.at<uint16_t>(0, 0) == static_cast<uint16_t>((200.0f / std::sqrt(1000.0f)) * 100.0f));
        CHECK(filtered.at<uint16_t>(0, 1) == 0);
        CHECK(conf.at<uint16_t>(0, 1) == static_cast<uint16_t>((10.0f / std::sqrt(1000.0f)) * 100.0f));
        CHECK(filtered.at<uint16_t>(0, 2) == 1500);
        CHECK(conf.at<uint16_t>(0, 2) == 65535);
        CHECK(filtered.at<uint16_t>(0, 3) == 0);
        CHECK(conf.at<uint16_t>(0, 3) == 65535);
        CHECK(filtered.at<uint16_t>(0, 4) == 2);
        CHECK(conf.at<uint16_t>(0, 4) == 65535);
    }

    SECTION("Padded stride and non-zero p1Offset inputs match tightly packed outputs") {
        auto makePaddedOffsetFrame = [](const cv::Mat& mat, dai::ImgFrame::Type type, unsigned int extraRowBytes, unsigned int p1Offset, uint8_t poison) {
            const std::size_t rowBytes = static_cast<std::size_t>(mat.cols) * mat.elemSize();
            const std::size_t stride = rowBytes + extraRowBytes;
            std::vector<uint8_t> bytes(p1Offset + static_cast<std::size_t>(mat.rows) * stride, poison);
            for(int y = 0; y < mat.rows; ++y) {
                const auto* srcRow = mat.ptr<uint8_t>(y);
                std::copy(srcRow, srcRow + rowBytes, bytes.data() + p1Offset + static_cast<std::size_t>(y) * stride);
            }
            auto frame = std::make_shared<dai::ImgFrame>();
            frame->setType(type);
            frame->setSize(static_cast<unsigned int>(mat.cols), static_cast<unsigned int>(mat.rows));
            frame->fb.stride = static_cast<unsigned int>(stride);
            frame->fb.p1Offset = p1Offset;
            frame->setData(std::move(bytes));
            frame->setSequenceNum(7);
            return frame;
        };

        auto runToFConfidenceFrames = [](const std::shared_ptr<dai::ImgFrame>& depthFrame, const std::shared_ptr<dai::ImgFrame>& ampFrame, float threshold) {
            dai::Pipeline pipeline(false);
            auto node = pipeline.create<dai::node::ToFDepthConfidenceFilter>();
            node->setRunOnHost(true);
            node->initialConfig->confidenceThreshold = threshold;
            auto depthQueue = node->filteredDepth.createOutputQueue();
            auto confQueue = node->confidence.createOutputQueue();
            pipeline.start();

            node->depth.send(depthFrame);
            node->amplitude.send(ampFrame);

            bool timedOut = false;
            auto outDepth = depthQueue->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(outDepth != nullptr);

            auto outConf = confQueue->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(outConf != nullptr);

            pipeline.stop();
            pipeline.wait();
            return std::make_pair(outDepth, outConf);
        };

        constexpr int paddedW = 13;
        constexpr int paddedH = 11;
        constexpr unsigned int packedOutStride = static_cast<unsigned int>(paddedW * sizeof(uint16_t));
        constexpr std::size_t packedOutBytes = static_cast<std::size_t>(paddedW) * static_cast<std::size_t>(paddedH) * sizeof(uint16_t);

        cv::Mat depth8(paddedH, paddedW, CV_8UC1);
        cv::Mat amp8(paddedH, paddedW, CV_8UC1);
        for(int y = 0; y < paddedH; ++y) {
            for(int x = 0; x < paddedW; ++x) {
                depth8.at<uint8_t>(y, x) = static_cast<uint8_t>((x + y) % 9 == 0 ? 0 : (50 + ((x * 11 + y * 17) % 180)));
                amp8.at<uint8_t>(y, x) = static_cast<uint8_t>((x + y) % 7 == 0 ? 0 : (1 + ((x * 5 + y * 13) % 40)));
            }
        }
        auto [packedDepth8, packedConf8] = runToFConfidence(depth8, dai::ImgFrame::Type::RAW8, amp8, dai::ImgFrame::Type::RAW8, 50.0f);
        auto [paddedDepth8, paddedConf8] = runToFConfidenceFrames(
            makePaddedOffsetFrame(depth8, dai::ImgFrame::Type::RAW8, 7, 48, 0xA5), makePaddedOffsetFrame(amp8, dai::ImgFrame::Type::RAW8, 11, 32, 0x5A), 50.0f);
        REQUIRE(paddedDepth8->fb.p1Offset == 0);
        REQUIRE(paddedConf8->fb.p1Offset == 0);
        REQUIRE(paddedDepth8->getStride() == packedOutStride);
        REQUIRE(paddedConf8->getStride() == packedOutStride);
        REQUIRE(paddedDepth8->getData().size() == packedOutBytes);
        REQUIRE(paddedConf8->getData().size() == packedOutBytes);
        CHECK(getFrameBytes(paddedDepth8) == getFrameBytes(packedDepth8));
        CHECK(getFrameBytes(paddedConf8) == getFrameBytes(packedConf8));

        cv::Mat depth16(paddedH, paddedW, CV_16UC1);
        cv::Mat amp16(paddedH, paddedW, CV_16UC1);
        for(int y = 0; y < paddedH; ++y) {
            for(int x = 0; x < paddedW; ++x) {
                depth16.at<uint16_t>(y, x) = static_cast<uint16_t>((x + y) % 11 == 0 ? 0 : (2 + ((x * 131 + y * 257) % 4000)));
                amp16.at<uint16_t>(y, x) = static_cast<uint16_t>((x + y) % 8 == 0 ? 0 : (5 + ((x * 313 + y * 509) % 8000)));
            }
        }
        auto [packedDepth16, packedConf16] = runToFConfidence(depth16, dai::ImgFrame::Type::RAW16, amp16, dai::ImgFrame::Type::RAW16, 400.0f);
        auto [paddedDepth16, paddedConf16] = runToFConfidenceFrames(makePaddedOffsetFrame(depth16, dai::ImgFrame::Type::RAW16, 10, 64, 0xCC),
                                                                    makePaddedOffsetFrame(amp16, dai::ImgFrame::Type::RAW16, 14, 20, 0x33),
                                                                    400.0f);
        REQUIRE(paddedDepth16->fb.p1Offset == 0);
        REQUIRE(paddedConf16->fb.p1Offset == 0);
        REQUIRE(paddedDepth16->getStride() == packedOutStride);
        REQUIRE(paddedConf16->getStride() == packedOutStride);
        REQUIRE(paddedDepth16->getData().size() == packedOutBytes);
        REQUIRE(paddedConf16->getData().size() == packedOutBytes);
        CHECK(getFrameBytes(paddedDepth16) == getFrameBytes(packedDepth16));
        CHECK(getFrameBytes(paddedConf16) == getFrameBytes(packedConf16));

        // Odd p1Offset and odd stride for RAW16 must stay alignment-safe and match tightly packed output.
        auto [unalignedOffsetDepth16, unalignedOffsetConf16] = runToFConfidenceFrames(makePaddedOffsetFrame(depth16, dai::ImgFrame::Type::RAW16, 0, 1, 0xAA),
                                                                                      makePaddedOffsetFrame(amp16, dai::ImgFrame::Type::RAW16, 0, 3, 0x55),
                                                                                      400.0f);
        CHECK(getFrameBytes(unalignedOffsetDepth16) == getFrameBytes(packedDepth16));
        CHECK(getFrameBytes(unalignedOffsetConf16) == getFrameBytes(packedConf16));

        auto [unalignedStrideDepth16, unalignedStrideConf16] = runToFConfidenceFrames(makePaddedOffsetFrame(depth16, dai::ImgFrame::Type::RAW16, 3, 0, 0xBB),
                                                                                      makePaddedOffsetFrame(amp16, dai::ImgFrame::Type::RAW16, 5, 1, 0x44),
                                                                                      400.0f);
        CHECK(getFrameBytes(unalignedStrideDepth16) == getFrameBytes(packedDepth16));
        CHECK(getFrameBytes(unalignedStrideConf16) == getFrameBytes(packedConf16));
    }
}
