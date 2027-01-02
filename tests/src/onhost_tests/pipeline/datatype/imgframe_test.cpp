#include <opencv2/core/cvdef.h>

#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <vector>

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include <opencv2/core.hpp>
    #include <opencv2/imgproc.hpp>
#endif

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/utility/Memory.hpp"
#include "depthai/utility/SharedMemory.hpp"
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include "depthai/pipeline/Pipeline.hpp"
    #include "depthai/pipeline/datatype/PointCloudData.hpp"
    #include "depthai/pipeline/datatype/RGBDData.hpp"
    #include "depthai/pipeline/node/host/RGBD.hpp"
    #include "depthai/utility/ColorizeDepthFrame.hpp"
#endif

namespace {

std::vector<uint8_t> makeSequential(std::size_t count, uint8_t start = 0) {
    std::vector<uint8_t> out(count);
    std::iota(out.begin(), out.end(), start);
    return out;
}

}  // namespace

TEST_CASE("ImgFrame type helpers", "[ImgFrame][Types]") {
    using dai::ImgFrame;
    using Type = ImgFrame::Type;

    const std::vector<std::pair<Type, int>> bppExpectations = {
        {Type::YUV422i, 1},   {Type::YUV444p, 1}, {Type::YUV420p, 1},       {Type::YUV422p, 1},       {Type::YUV400p, 1},       {Type::RGBA8888, 1},
        {Type::RGB161616, 2}, {Type::RGB888p, 1}, {Type::BGR888p, 1},       {Type::RGB888i, 3},       {Type::BGR888i, 3},       {Type::LUT2, 1},
        {Type::LUT4, 1},      {Type::LUT16, 1},   {Type::RAW16, 2},         {Type::RAW14, 2},         {Type::RAW12, 2},         {Type::RAW10, 2},
        {Type::RAW8, 1},      {Type::PACK10, 2},  {Type::PACK12, 2},        {Type::YUV444i, 1},       {Type::NV12, 1},          {Type::NV21, 1},
        {Type::BITSTREAM, 1}, {Type::HDR, 1},     {Type::RGBF16F16F16p, 2}, {Type::BGRF16F16F16p, 2}, {Type::RGBF16F16F16i, 2}, {Type::BGRF16F16F16i, 2},
        {Type::GRAY8, 1},     {Type::GRAYF16, 2}, {Type::RAW32, 4},         {Type::NONE, 0},
    };

    for(const auto& [type, expectedBpp] : bppExpectations) {
        REQUIRE(ImgFrame::typeToBpp(type) == expectedBpp);
    }

    const std::vector<std::pair<Type, bool>> interleavedExpectations = {
        {Type::YUV422i, true},        {Type::RGB888i, true},        {Type::BGR888i, true},  {Type::RGBF16F16F16i, true}, {Type::BGRF16F16F16i, true},
        {Type::YUV444i, true},        {Type::YUV400p, false},       {Type::YUV422p, false}, {Type::RGB888p, false},      {Type::BGR888p, false},
        {Type::RGBF16F16F16p, false}, {Type::BGRF16F16F16p, false}, {Type::YUV444p, false}, {Type::YUV420p, false},      {Type::RGBA8888, false},
        {Type::RGB161616, false},     {Type::GRAY8, false},         {Type::GRAYF16, false}, {Type::LUT2, false},         {Type::LUT4, false},
        {Type::LUT16, false},         {Type::RAW16, false},         {Type::RAW14, false},   {Type::RAW12, false},        {Type::RAW10, false},
        {Type::RAW8, false},          {Type::PACK10, false},        {Type::PACK12, false},  {Type::NV12, false},         {Type::NV21, false},
        {Type::BITSTREAM, false},     {Type::HDR, false},           {Type::RAW32, false},   {Type::NONE, false},
    };

    for(const auto& [type, expected] : interleavedExpectations) {
        REQUIRE(ImgFrame::isInterleaved(type) == expected);
    }

    REQUIRE(ImgFrame::toPlanar(Type::RGB888i) == Type::RGB888p);
    REQUIRE(ImgFrame::toPlanar(Type::BGR888i) == Type::BGR888p);
    REQUIRE(ImgFrame::toPlanar(Type::YUV444i) == Type::YUV444p);
    REQUIRE(ImgFrame::toPlanar(Type::YUV422i) == Type::YUV422p);
    REQUIRE(ImgFrame::toPlanar(Type::NV12) == Type::NV12);

    REQUIRE(ImgFrame::toInterleaved(Type::RGB888p) == Type::RGB888i);
    REQUIRE(ImgFrame::toInterleaved(Type::BGR888p) == Type::BGR888i);
    REQUIRE(ImgFrame::toInterleaved(Type::YUV444p) == Type::YUV444i);
    REQUIRE(ImgFrame::toInterleaved(Type::YUV422p) == Type::YUV422i);
    REQUIRE(ImgFrame::toInterleaved(Type::RAW8) == Type::RAW8);
}

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT

TEST_CASE("setCvFrame stores the same bytes as plain OpenCV conversions", "[ImgFrame][OpenCV]") {
    using Type = dai::ImgFrame::Type;
    auto to = [](const cv::Mat& m, int depth) {
        cv::Mat out;
        m.convertTo(out, depth);
        return out;
    };
    auto cvt = [](const cv::Mat& m, int code) {
        cv::Mat out;
        cv::cvtColor(m, out, code);
        return out;
    };
    auto semiPlanar = [&](const cv::Mat& bgr, bool vFirst) {
        cv::Mat i420 = cvt(bgr, cv::COLOR_BGR2YUV_I420);
        cv::Mat out = i420.clone();
        const size_t ySize = bgr.total(), quarter = ySize / 4;
        const uint8_t* u = i420.data + ySize;
        const uint8_t* v = u + quarter;
        for(size_t i = 0; i < quarter; ++i) {
            out.data[ySize + 2 * i] = vFirst ? v[i] : u[i];
            out.data[ySize + 2 * i + 1] = vFirst ? u[i] : v[i];
        }
        return out;
    };
    auto input = [](int cvType, cv::Size size, bool continuous) {
        cv::Mat big(size.height + 3, size.width + 5, CV_MAKETYPE(CV_32F, CV_MAT_CN(cvType)));
        cv::RNG(size.area() + cvType).fill(big, cv::RNG::UNIFORM, cv::Scalar::all(-20), cv::Scalar::all(300));
        big.convertTo(big, cvType);
        cv::Mat roi = big(cv::Rect(2, 1, size.width, size.height));
        return continuous ? roi.clone() : roi;
    };

    struct Case {
        Type type;
        std::vector<int> inputTypes;
        bool oddSizes;
        std::function<cv::Mat(const cv::Mat&)> reference;
    };
    const std::vector<Case> cases = {
        {Type::RGB888i, {CV_8UC3, CV_32FC3}, true, [&](const cv::Mat& m) { return cvt(to(m, CV_8U), cv::COLOR_BGR2RGB); }},
        {Type::BGR888i, {CV_8UC3, CV_32FC3}, true, [&](const cv::Mat& m) { return to(m, CV_8U); }},
        {Type::RGB161616, {CV_8UC3, CV_16UC3}, true, [&](const cv::Mat& m) { return cvt(to(m, CV_16U), cv::COLOR_BGR2RGB); }},
        {Type::RGBF16F16F16i, {CV_8UC3, CV_16FC3}, true, [&](const cv::Mat& m) { return to(cvt(to(m, CV_32F), cv::COLOR_BGR2RGB), CV_16F); }},
        {Type::BGRF16F16F16i, {CV_16FC3, CV_32FC3}, true, [&](const cv::Mat& m) { return to(m, CV_16F); }},
        {Type::YUV420p, {CV_8UC3}, false, [&](const cv::Mat& m) { return cvt(m, cv::COLOR_BGR2YUV_I420); }},
        {Type::NV12, {CV_8UC3}, false, [&](const cv::Mat& m) { return semiPlanar(m, false); }},
        {Type::NV21, {CV_8UC3}, false, [&](const cv::Mat& m) { return semiPlanar(m, true); }},
        {Type::GRAY8, {CV_8UC3, CV_32FC3}, true, [&](const cv::Mat& m) { return cvt(to(m, CV_8U), cv::COLOR_BGR2GRAY); }},
        {Type::GRAY8, {CV_8UC1, CV_32FC1}, true, [&](const cv::Mat& m) { return to(m, CV_8U); }},
        {Type::RAW16, {CV_8UC3, CV_16UC3}, true, [&](const cv::Mat& m) { return cvt(to(m, CV_16U), cv::COLOR_BGR2GRAY); }},
        {Type::RAW16, {CV_16UC1, CV_32FC1}, true, [&](const cv::Mat& m) { return to(m, CV_16U); }},
        {Type::RAW32, {CV_32SC1, CV_32FC1}, true, [&](const cv::Mat& m) { return to(m, CV_32S); }},
        {Type::GRAYF16, {CV_16FC1, CV_32FC1}, true, [&](const cv::Mat& m) { return to(m, CV_16F); }},
    };
    for(const auto& c : cases) {
        for(int inputType : c.inputTypes) {
            for(auto size : {cv::Size(18, 12), cv::Size(17, 15), cv::Size(131, 15), cv::Size(4, 1)}) {
                if((size.width % 2 != 0 || size.height % 2 != 0) && !c.oddSizes) continue;
                for(bool continuous : {true, false}) {
                    CAPTURE(c.type, inputType, size.width, size.height, continuous);
                    cv::Mat src = input(inputType, size, continuous);
                    const cv::Mat expected = c.reference(src).clone();
                    dai::ImgFrame frame;
                    frame.setCvFrame(src, c.type);
                    REQUIRE(frame.getType() == c.type);
                    REQUIRE(frame.getWidth() == static_cast<unsigned>(size.width));
                    REQUIRE(frame.getHeight() == static_cast<unsigned>(size.height));
                    REQUIRE(frame.getStride() == expected.cols * expected.elemSize());
                    src.setTo(0);
                    const auto data = frame.getData();
                    REQUIRE(std::vector<uint8_t>(data.begin(), data.end()) == std::vector<uint8_t>(expected.datastart, expected.dataend));
                }
            }
        }
    }
}
TEST_CASE("setCvFrame data can be resized and keeps its bytes", "[ImgFrame][OpenCV]") {
    const cv::Mat src(4, 6, CV_8UC3, cv::Scalar(1, 2, 3));
    dai::ImgFrame frame;
    frame.setCvFrame(src, dai::ImgFrame::Type::RGB888i);
    std::vector<uint8_t> expected(frame.getData().begin(), frame.getData().end());
    for(size_t size : {expected.size() + 100, size_t{10}, size_t{0}}) {
        expected.resize(size);
        frame.data->setSize(size);
        const auto data = frame.getData();
        REQUIRE(std::vector<uint8_t>(data.begin(), data.end()) == expected);
    }
}
TEST_CASE("getFrame(false) views the frame data and keeps it alive", "[ImgFrame][OpenCV]") {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(dai::ImgFrame::Type::GRAY8).setSize(5, 4).setStride(8);
    frame->setData(makeSequential(8 * 4));
    const cv::Mat expected = frame->getFrame(false).clone();
    std::weak_ptr<dai::Memory> memory = frame->data;

    cv::Mat shared = frame->getFrame(false);
    REQUIRE(shared.data == frame->getData().data());
    REQUIRE(shared.size() == cv::Size(5, 4));
    REQUIRE(shared.step[0] == 8);
    REQUIRE(cv::norm(shared, expected, cv::NORM_INF) == 0);
    shared.at<uint8_t>(1, 2) = 200;
    REQUIRE(frame->getData()[8 + 2] == 200);

    cv::Mat header = shared;
    frame.reset();
    shared.release();
    REQUIRE_FALSE(memory.expired());
    REQUIRE(header.at<uint8_t>(1, 2) == 200);
    header.at<uint8_t>(1, 2) = expected.at<uint8_t>(1, 2);
    REQUIRE(cv::norm(header, expected, cv::NORM_INF) == 0);

    const cv::Mat cloned = header.clone();
    REQUIRE(cv::norm(cloned, expected, cv::NORM_INF) == 0);
    header.create(3, 7, CV_16UC1);
    header.setTo(7);
    REQUIRE(cv::countNonZero(header != 7) == 0);
    REQUIRE(memory.expired());
    REQUIRE(cv::norm(cloned, expected, cv::NORM_INF) == 0);
}

TEST_CASE("getFrame starts at the offset of the first plane", "[ImgFrame][OpenCV]") {
    using Type = dai::ImgFrame::Type;
    constexpr size_t prefix = 100;
    const auto type = GENERATE(Type::RAW8, Type::GRAY8, Type::RAW16, Type::GRAYF16, Type::BGR888i, Type::RGB888i, Type::YUV420p, Type::NV12);
    CAPTURE(static_cast<int>(type));
    cv::Mat image(8, 32, type == Type::RAW16 || type == Type::GRAYF16 ? CV_16UC1 : CV_8UC3);
    cv::RNG(3).fill(image, cv::RNG::UNIFORM, 0, 256);
    dai::ImgFrame packed;
    packed.setCvFrame(image, type);
    std::vector<uint8_t> data(prefix, 0);
    data.insert(data.end(), packed.getData().begin(), packed.getData().end());

    dai::ImgFrame shifted;
    shifted.setMetadata(packed);
    for(auto* offset : {&shifted.fb.p1Offset, &shifted.fb.p2Offset, &shifted.fb.p3Offset}) *offset += prefix;
    shifted.setData(std::vector<uint8_t>(data));
    const auto bytes = [](const cv::Mat& mat) { return std::vector<uint8_t>(mat.datastart, mat.dataend); };
    REQUIRE(bytes(shifted.getFrame(true)) == bytes(packed.getFrame(true)));
    REQUIRE(bytes(shifted.getCvFrame()) == bytes(packed.getCvFrame()));

    data.pop_back();
    shifted.setData(std::move(data));
    REQUIRE_THROWS_AS(shifted.getFrame(false), std::runtime_error);

    dai::ImgFrame reused = shifted;
    reused.setFrame(packed.getFrame());
    REQUIRE(bytes(reused.getFrame(true)) == bytes(packed.getFrame(true)));
    REQUIRE(bytes(reused.getCvFrame()) == bytes(packed.getCvFrame()));

    shifted.setCvFrame(image, type);
    REQUIRE(bytes(shifted.getFrame(true)) == bytes(packed.getFrame(true)));

    if(type != Type::NV12) {
        shifted.fb.p1Offset = 1916859264;  // Seen in a frame from a Script node on RVC2
        shifted.fb.p2Offset = shifted.fb.p3Offset = 0;
        REQUIRE(bytes(shifted.getFrame(true)) == bytes(packed.getFrame(true)));
        REQUIRE(bytes(shifted.getCvFrame()) == bytes(packed.getCvFrame()));
    }
}
TEST_CASE("getFrame with a stride smaller than a row", "[ImgFrame][OpenCV]") {
    const auto data = makeSequential(8 * 3 * 4);
    const auto type = GENERATE(dai::ImgFrame::Type::BITSTREAM, dai::ImgFrame::Type::RGB888i);
    dai::ImgFrame frame;
    frame.setType(type).setSize(8, 4).setStride(8);
    frame.setData(std::vector<uint8_t>(data));
    const auto requirePacked = [&](const cv::Mat& mat) {
        REQUIRE(mat.isContinuous());
        REQUIRE(std::vector<uint8_t>(mat.datastart, mat.dataend) == data);
    };
    requirePacked(frame.getFrame(true));
    if(type == dai::ImgFrame::Type::BITSTREAM) {
        requirePacked(frame.getFrame(false));
    } else {
        REQUIRE_THROWS_AS(frame.getFrame(false), cv::Exception);
        REQUIRE_THROWS_AS(frame.getCvFrame(), cv::Exception);
    }
}

TEST_CASE("getCvFrame reads padded YUV420p planes at their offsets and returns frame width x height", "[ImgFrame][OpenCV]") {
    constexpr int width = 34, height = 38, stride = 44, planeHeight = 44;
    cv::Mat image(height, width, CV_8UC3);
    cv::RNG(7).fill(image, cv::RNG::UNIFORM, 0, 256);
    dai::ImgFrame packed;
    packed.setCvFrame(image, dai::ImgFrame::Type::YUV420p);
    const auto packedData = packed.getData();

    constexpr size_t prefix = 32;
    const size_t yPlane = static_cast<size_t>(stride) * planeHeight;
    const size_t cStride = static_cast<size_t>(stride) / 2;
    const size_t uPlane = cStride * (planeHeight / 2);
    std::vector<uint8_t> data(prefix + yPlane + uPlane + cStride * (height / 2 - 1) + width / 2, 0xCC);
    for(int y = 0; y < height; ++y) std::copy_n(packedData.data() + y * width, width, data.data() + prefix + y * stride);
    const size_t packedU = static_cast<size_t>(width) * height;
    const size_t packedV = packedU + static_cast<size_t>(width / 2) * (height / 2);
    for(int y = 0; y < height / 2; ++y) {
        std::copy_n(packedData.data() + packedU + y * (width / 2), width / 2, data.data() + prefix + yPlane + y * cStride);
        std::copy_n(packedData.data() + packedV + y * (width / 2), width / 2, data.data() + prefix + yPlane + uPlane + y * cStride);
    }

    dai::ImgFrame padded;
    padded.setType(dai::ImgFrame::Type::YUV420p).setSize(width, height).setStride(stride);
    padded.fb.p1Offset = prefix;
    padded.fb.p2Offset = prefix + yPlane;
    padded.fb.p3Offset = prefix + yPlane + uPlane;
    padded.setData(std::move(data));

    const cv::Mat actual = padded.getCvFrame();
    REQUIRE(actual.cols == width);
    REQUIRE(actual.rows == height);
    REQUIRE(cv::norm(actual, packed.getCvFrame(), cv::NORM_INF) == 0);
}

TEST_CASE("setCvFrame RGB888i swaps BGR to RGB across SIMD boundary widths and strided ROIs", "[ImgFrame][OpenCV]") {
    cv::RNG rng(99);
    for(const int w : {1, 15, 31, 32, 33, 65, 192}) {
        cv::Mat parent(8, w + 11, CV_8UC3);
        rng.fill(parent, cv::RNG::UNIFORM, 0, 256);
        const cv::Mat roi = parent(cv::Rect(3, 2, w, 5));
        dai::ImgFrame frame;
        frame.setCvFrame(roi, dai::ImgFrame::Type::RGB888i);
        const auto bytes = frame.getData();
        REQUIRE(bytes.size() == static_cast<size_t>(w) * 5 * 3);
        for(int y = 0; y < 5; ++y) {
            for(int x = 0; x < w; ++x) {
                const auto bgr = roi.at<cv::Vec3b>(y, x);
                const size_t pos = static_cast<size_t>(y * w + x) * 3;
                REQUIRE(bytes[pos] == bgr[2]);
                REQUIRE(bytes[pos + 1] == bgr[1]);
                REQUIRE(bytes[pos + 2] == bgr[0]);
            }
        }
    }
}

TEST_CASE("colorizeDepthFrame gives integer depth the colors of the same depth in float", "[ImgFrame][OpenCV]") {
    const auto type = GENERATE(CV_16UC1, CV_8UC1);
    const auto range = GENERATE(std::pair{300.0f, 12000.0f},
                                std::pair{0.0f, 0.0f},
                                std::pair{20.0f, 200.5f},
                                std::pair{-5.0f, 3000.0f},
                                std::pair{-5.0f, -3.0f},
                                std::pair{100.0f, 70000.0f});
    const auto colormap = GENERATE(cv::COLORMAP_JET, cv::COLORMAP_TURBO);
    const bool useLog = GENERATE(true, false);
    CAPTURE(type, range.first, range.second, colormap, useLog);
    cv::Mat depth(400, 641, type);
    cv::RNG rng(1);
    rng.fill(depth, cv::RNG::UNIFORM, 0, type == CV_16UC1 ? 14000 : 256);
    depth.colRange(0, 100).setTo(0);
    cv::Mat depthFloat;
    depth.convertTo(depthFloat, CV_32F);

    const auto expected = dai::utility::colorizeDepthFrame(depthFloat, range.first, range.second, colormap, useLog);
    const auto colored = dai::utility::colorizeDepthFrame(depth, range.first, range.second, colormap, useLog);
    REQUIRE(cv::norm(colored, expected, cv::NORM_INF) == 0);
    REQUIRE(cv::countNonZero(colored.colRange(0, 100).clone().reshape(1)) == 0);
}

TEST_CASE("RGBD converts color without modifying shared input frames", "[ImgFrame][OpenCV][copy]") {
    using Type = dai::ImgFrame::Type;
    const auto colorType = GENERATE(Type::BGR888i, Type::RGB161616, Type::BGRF16F16F16i);
    CAPTURE(colorType);
    int cvType = CV_8UC3;
    cv::Scalar pixel(11, 22, 33);
    cv::Vec3b expected(33, 22, 11);
    if(colorType == Type::RGB161616) {
        cvType = CV_16UC3;
        pixel = cv::Scalar(300, 22, 11);
        expected = cv::Vec3b(11, 22, 255);
    } else if(colorType == Type::BGRF16F16F16i) {
        cvType = CV_16FC3;
        pixel = cv::Scalar(-4, 22.75, 300.5);
        expected = cv::Vec3b(255, 23, 0);
    }
    for(auto threads : {0u, 1u, 3u}) {
        CAPTURE(threads);
        dai::Pipeline pipeline(false);
        auto node = pipeline.create<dai::node::RGBD>()->build();
        node->useCPUMT(threads);
        node->sync->setRunOnHost(true);
        auto colorQueue = node->inColor.createInputQueue();
        auto depthQueue = node->inDepth.createInputQueue();
        auto output = node->rgbd.createOutputQueue();
        auto pointsOutput = node->pcl.createOutputQueue();
        auto color = std::make_shared<dai::ImgFrame>();
        color->setCvFrame(cv::Mat(2, 4, cvType, pixel), colorType);
        auto depth = std::make_shared<dai::ImgFrame>();
        depth->setCvFrame(cv::Mat(2, 4, CV_16UC1, cv::Scalar(1000)), dai::ImgFrame::Type::RAW16);
        const auto timestamp = std::chrono::steady_clock::now();
        color->setTimestamp(timestamp);
        depth->setTimestamp(timestamp);
        const std::vector<uint8_t> original(color->getData().begin(), color->getData().end());
        pipeline.start();
        colorQueue->send(color);
        depthQueue->send(depth);
        bool timedOut = false;
        auto result = output->get<dai::RGBDData>(std::chrono::seconds(3), timedOut);
        auto cloud = pointsOutput->get<dai::PointCloudData>(std::chrono::seconds(3), timedOut);
        pipeline.stop();
        REQUIRE_FALSE(timedOut);
        REQUIRE(result != nullptr);
        REQUIRE(cloud != nullptr);
        const auto points = cloud->getPointsRGB();
        REQUIRE(points.size() == 8);
        for(const auto& point : points) {
            REQUIRE(point.r == expected[0]);
            REQUIRE(point.g == expected[1]);
            REQUIRE(point.b == expected[2]);
        }
        REQUIRE(result->getRGBFrame().has_value());
        auto rgb = std::get<std::shared_ptr<dai::ImgFrame>>(*result->getRGBFrame());
        REQUIRE(rgb->getType() == dai::ImgFrame::Type::RGB888i);
        REQUIRE(rgb->getFrame().at<cv::Vec3b>(0, 0) == expected);
        REQUIRE(color->getType() == colorType);
        REQUIRE(std::equal(original.begin(), original.end(), color->getData().begin()));
    }
}

#endif

TEST_CASE("Buffer::setData(const vector&) updates size on grow, shrink, empty, reuse, and null backing", "[Buffer]") {
    dai::Buffer buffer;

    const std::vector<uint8_t> initial{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
    buffer.setData(initial);
    REQUIRE(std::vector<uint8_t>(buffer.getData().begin(), buffer.getData().end()) == initial);

    const std::vector<uint8_t> smaller{10, 20, 30, 40};
    buffer.setData(smaller);
    REQUIRE(buffer.getData().size() == smaller.size());
    REQUIRE(std::vector<uint8_t>(buffer.getData().begin(), buffer.getData().end()) == smaller);

    const std::vector<uint8_t> empty{};
    buffer.setData(empty);
    REQUIRE(buffer.getData().empty());

    const std::vector<uint8_t> reused{41, 42, 43, 44, 45, 46, 47, 48, 49, 50};
    buffer.setData(reused);
    REQUIRE(buffer.getData().size() == reused.size());
    REQUIRE(std::vector<uint8_t>(buffer.getData().begin(), buffer.getData().end()) == reused);

    const std::vector<uint8_t> grown(256, 0x5A);
    buffer.setData(grown);
    REQUIRE(buffer.getData().size() == grown.size());
    REQUIRE(std::vector<uint8_t>(buffer.getData().begin(), buffer.getData().end()) == grown);

    buffer.data.reset();
    const std::vector<uint8_t> afterNull{7, 8, 9};
    buffer.setData(afterNull);
    REQUIRE(buffer.getData().size() == afterNull.size());
    REQUIRE(std::vector<uint8_t>(buffer.getData().begin(), buffer.getData().end()) == afterNull);

    // Invalid SharedMemory(-1) has getMaxSize() == 0; setData({}) must not call setSize(0) and throw.
    dai::Buffer invalidShm(-1L);
    REQUIRE_NOTHROW(invalidShm.setData(empty));
    REQUIRE(invalidShm.getData().empty());
    invalidShm.setData(afterNull);
    REQUIRE(std::vector<uint8_t>(invalidShm.getData().begin(), invalidShm.getData().end()) == afterNull);

    // A Memory backing whose mapping fails after setSize() returns an empty/null span; setData() must fall back instead of calling memcpy(nullptr, ...).
    struct NullMappingMemory : public dai::Memory {
        std::size_t requestedSize = 0;
        dai::span<std::uint8_t> getData() override {
            return {};
        }
        dai::span<const std::uint8_t> getData() const override {
            return {};
        }
        std::size_t getMaxSize() const override {
            return 64;
        }
        std::size_t getOffset() const override {
            return 0;
        }
        void setSize(std::size_t size) override {
            requestedSize = size;
        }
    };
    buffer.data = std::make_shared<NullMappingMemory>();
    const std::vector<uint8_t> afterFailedMap{9, 8, 7, 6};
    REQUIRE_NOTHROW(buffer.setData(afterFailedMap));
    REQUIRE(buffer.getData().size() == afterFailedMap.size());
    REQUIRE(std::vector<uint8_t>(buffer.getData().begin(), buffer.getData().end()) == afterFailedMap);

    struct FixedSizeMemory : public dai::Memory {
        std::vector<uint8_t> storage = std::vector<uint8_t>(64, 0xEE);
        bool throwOnResize = false;
        dai::span<std::uint8_t> getData() override {
            return {storage.data(), storage.size()};
        }
        dai::span<const std::uint8_t> getData() const override {
            return {storage.data(), storage.size()};
        }
        std::size_t getMaxSize() const override {
            return storage.size();
        }
        std::size_t getOffset() const override {
            return 0;
        }
        void setSize(std::size_t) override {
            if(throwOnResize) {
                throw std::runtime_error("Cannot resize backing");
            }
        }
    };

    auto throwingMem = std::make_shared<FixedSizeMemory>();
    throwingMem->throwOnResize = true;
    buffer.data = throwingMem;
    const std::vector<uint8_t> afterThrowingResize{5, 4, 3, 2};
    REQUIRE_NOTHROW(buffer.setData(afterThrowingResize));
    REQUIRE(buffer.getData().size() == afterThrowingResize.size());
    REQUIRE(std::vector<uint8_t>(buffer.getData().begin(), buffer.getData().end()) == afterThrowingResize);

    auto ignoringMem = std::make_shared<FixedSizeMemory>();
    buffer.data = ignoringMem;
    const std::vector<uint8_t> afterIgnoredResize{11, 22, 33};
    REQUIRE_NOTHROW(buffer.setData(afterIgnoredResize));
    REQUIRE(buffer.getData().size() == afterIgnoredResize.size());
    REQUIRE(std::vector<uint8_t>(buffer.getData().begin(), buffer.getData().end()) == afterIgnoredResize);

#if defined(__linux__) && defined(MFD_ALLOW_SEALING) && defined(F_ADD_SEALS) && defined(F_SEAL_SHRINK)
    const int shmFd = memfd_create("dai_test_shm_preserve", 0);
    REQUIRE(shmFd >= 0);
    REQUIRE(ftruncate(shmFd, 8192) == 0);
    const int dupFd = dup(shmFd);
    REQUIRE(dupFd >= 0);
    {
        dai::Buffer shmBuffer(static_cast<long>(shmFd));
        const std::vector<uint8_t> smallData{1, 2, 3, 4};
        REQUIRE_NOTHROW(shmBuffer.setData(smallData));
        REQUIRE(shmBuffer.getData().size() == smallData.size());
        REQUIRE(std::vector<uint8_t>(shmBuffer.getData().begin(), shmBuffer.getData().end()) == smallData);
        struct stat st {};
        REQUIRE(fstat(dupFd, &st) == 0);
        REQUIRE(st.st_size == 8192);
    }
    close(dupFd);

    const int sealedFd = memfd_create("dai_test_sealed_buffer", MFD_ALLOW_SEALING);
    REQUIRE(sealedFd >= 0);
    REQUIRE(ftruncate(sealedFd, 8192) == 0);
    REQUIRE(fcntl(sealedFd, F_ADD_SEALS, F_SEAL_SHRINK) == 0);
    dai::Buffer sealedBuffer(static_cast<long>(sealedFd));
    const std::vector<uint8_t> sealedSmall{1, 2, 3, 4};
    REQUIRE_NOTHROW(sealedBuffer.setData(sealedSmall));
    REQUIRE(sealedBuffer.getData().size() == sealedSmall.size());
    REQUIRE(std::vector<uint8_t>(sealedBuffer.getData().begin(), sealedBuffer.getData().end()) == sealedSmall);
#endif
}
