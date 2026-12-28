#include <opencv2/core/cvdef.h>

#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <functional>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <tuple>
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
    #include "depthai/pipeline/node/Align.hpp"
    #include "depthai/pipeline/node/host/RGBD.hpp"
    #include "depthai/utility/ColorizeDepthFrame.hpp"
    #include "utility/ImgFrameView.hpp"
#endif

using namespace std::chrono_literals;

namespace {

std::vector<uint8_t> makeSequential(std::size_t count, uint8_t start = 0) {
    std::vector<uint8_t> out(count);
    std::iota(out.begin(), out.end(), start);
    return out;
}

}  // namespace

TEST_CASE("ImgFrame basic metadata and layout", "[ImgFrame][Geometry]") {
    dai::ImgFrame frame;

    frame.setInstanceNum(3).setCategory(7).setSize(320, 240).setType(dai::ImgFrame::Type::RGB888i);

    REQUIRE(frame.getInstanceNum() == 3);
    REQUIRE(frame.getCategory() == 7);
    REQUIRE(frame.getWidth() == 320);
    REQUIRE(frame.getHeight() == 240);
    REQUIRE(frame.getBytesPerPixel() == Catch::Approx(3.0F));
    REQUIRE(frame.getStride() == 320 * 3);
    REQUIRE(frame.getPlaneStride() == frame.getStride() * frame.getHeight());
    REQUIRE(frame.getPlaneHeight() == frame.getHeight());

    SECTION("Custom stride and plane offsets") {
        frame.setStride(1024);
        frame.fb.p1Offset = 0;
        frame.fb.p2Offset = 100;
        frame.fb.p3Offset = 260;

        REQUIRE(frame.getStride() == 1024);
        REQUIRE(frame.getPlaneStride(0) == 100);
        REQUIRE(frame.getPlaneStride(1) == 160);
        REQUIRE(frame.getPlaneHeight() == frame.getPlaneStride() / frame.getStride());
    }

    SECTION("Size setters maintain width/height") {
        frame.setSize(640, 480);
        REQUIRE(frame.getWidth() == 640);
        REQUIRE(frame.getHeight() == 480);

        frame.setSize(std::make_tuple(1280U, 720U));
        REQUIRE(frame.getWidth() == 1280);
        REQUIRE(frame.getHeight() == 720);
    }

    SECTION("Source size sets stride and transformation") {
        frame.setSourceSize(800, 600);
        REQUIRE(frame.getSourceWidth() == 800);
        REQUIRE(frame.getSourceHeight() == 600);
        REQUIRE_FALSE(frame.validateTransformations());

        frame.setSize(800, 600);
        REQUIRE(frame.validateTransformations());
    }

    SECTION("Type changes recompute bytes per pixel and respect manual stride") {
        frame.setWidth(10).setHeight(1).setStride(0).setType(dai::ImgFrame::Type::RAW8);
        REQUIRE(frame.getBytesPerPixel() == Catch::Approx(1.0F));
        REQUIRE(frame.getStride() == 10);

        frame.setType(dai::ImgFrame::Type::RAW16);
        REQUIRE(frame.getBytesPerPixel() == Catch::Approx(2.0F));
        REQUIRE(frame.getStride() == 20);

        frame.setStride(64).setType(dai::ImgFrame::Type::RGB888i);
        REQUIRE(frame.getBytesPerPixel() == Catch::Approx(3.0F));
        REQUIRE(frame.getStride() == 64);
    }
}

TEST_CASE("ImgFrame plane geometry on an unsized frame", "[ImgFrame][Geometry]") {
    // getPlaneHeight() divides by the stride, which is 0 until the frame has a
    // size and a type. Without a guard this raises SIGFPE instead of returning.
    dai::ImgFrame frame;

    REQUIRE(frame.getStride() == 0);
    REQUIRE(frame.getPlaneStride() == 0);
    REQUIRE(frame.getPlaneHeight() == 0);
}

TEST_CASE("ImgFrame constructors initialize buffers", "[ImgFrame][Constructors]") {
    dai::ImgFrame defaultFrame;
    REQUIRE(defaultFrame.getData().empty());

    dai::ImgFrame sized(size_t(16));
    REQUIRE(sized.getData().size() == 16);
    auto sizedData = sized.getData();
    std::fill(sizedData.begin(), sizedData.end(), 0xAB);
    REQUIRE(sized.getData()[0] == 0xAB);
}

TEST_CASE("ImgFrame timestamps and camera settings", "[ImgFrame][Timestamps]") {
    dai::ImgFrame frame;
    REQUIRE_FALSE(frame.getSensorTemperature().has_value());

    auto now = std::chrono::steady_clock::now();
    frame.cam.exposureTimeUs = 2000;
    frame.cam.sensitivityIso = 400;
    frame.cam.wbColorTemp = 5500;
    frame.cam.lensPosition = 120;
    frame.cam.lensPositionRaw = 0.42F;
    frame.cam.sensorTemperatureC = 42.5F;

    frame.setTimestamp(now);
    frame.setTimestampDevice(now + 5ms);

    REQUIRE(frame.getExposureTime() == 2000us);
    REQUIRE(frame.getSensitivity() == 400);
    REQUIRE(frame.getColorTemperature() == 5500);
    REQUIRE(frame.getLensPosition() == 120);
    REQUIRE(frame.getLensPositionRaw() == Catch::Approx(0.42F));
    REQUIRE(frame.getSensorTemperature().has_value());
    REQUIRE(frame.getSensorTemperature().value() == Catch::Approx(42.5F));

    REQUIRE(frame.getTimestamp(dai::CameraExposureOffset::END) == frame.getTimestamp());
    REQUIRE(frame.getTimestamp(dai::CameraExposureOffset::START) + frame.getExposureTime() == frame.getTimestamp());
    REQUIRE(frame.getTimestamp(dai::CameraExposureOffset::MIDDLE) + frame.getExposureTime() / 2 == frame.getTimestamp());

    REQUIRE(frame.getTimestampDevice(dai::CameraExposureOffset::END) == frame.getTimestampDevice());
    REQUIRE(frame.getTimestampDevice(dai::CameraExposureOffset::START) + frame.getExposureTime() == frame.getTimestampDevice());
}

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

TEST_CASE("ImgFrame metadata copy, clone, and data handling", "[ImgFrame][Copy]") {
    using dai::ImgFrame;
    ImgFrame source;
    source.setInstanceNum(1).setCategory(9).setType(ImgFrame::Type::BGR888i).setSize(4, 2).setSourceSize(4, 2);
    source.cam.exposureTimeUs = 1500;
    source.cam.sensitivityIso = 200;
    source.cam.wbColorTemp = 4500;
    source.cam.lensPosition = 33;
    source.cam.lensPositionRaw = 0.25F;
    source.cam.sensorTemperatureC = 31.25F;
    source.fb.stride = 12;
    auto srcData = makeSequential(8, 5);
    source.setData(srcData);

    ImgFrame target;
    auto* originalDataPtr = target.data.get();
    target.setMetadata(source);
    REQUIRE(target.data.get() == originalDataPtr);
    REQUIRE(target.getInstanceNum() == source.getInstanceNum());
    REQUIRE(target.getCategory() == source.getCategory());
    REQUIRE(target.getWidth() == source.getWidth());
    REQUIRE(target.cam.exposureTimeUs == source.cam.exposureTimeUs);
    REQUIRE(target.cam.sensorTemperatureC.has_value());
    REQUIRE(source.cam.sensorTemperatureC.has_value());
    REQUIRE(target.cam.sensorTemperatureC.value() == Catch::Approx(source.cam.sensorTemperatureC.value()));

    REQUIRE_NOTHROW(target.setMetadata(std::make_shared<ImgFrame>(source)));
    REQUIRE_THROWS_AS(target.setMetadata(std::shared_ptr<ImgFrame>{}), std::invalid_argument);

    target.copyDataFrom(source);
    REQUIRE(target.getData().size() == source.getData().size());
    REQUIRE(std::vector<uint8_t>(target.getData().begin(), target.getData().end()) == std::vector<uint8_t>(source.getData().begin(), source.getData().end()));

    ImgFrame sharedCopy;
    sharedCopy.copyDataFrom(std::make_shared<ImgFrame>(source));
    REQUIRE(std::vector<uint8_t>(sharedCopy.getData().begin(), sharedCopy.getData().end())
            == std::vector<uint8_t>(source.getData().begin(), source.getData().end()));

    auto clone = source.clone();
    REQUIRE(clone->getWidth() == source.getWidth());
    REQUIRE(clone->getHeight() == source.getHeight());
    REQUIRE(clone->getInstanceNum() == source.getInstanceNum());
    REQUIRE(clone->getData().size() == source.getData().size());
    REQUIRE(clone->data.get() != source.data.get());

    auto cloneData = clone->getData();
    cloneData[0] = 0xFF;
    REQUIRE(source.getData()[0] == srcData[0]);
}

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
TEST_CASE("ImgFrame OpenCV support", "[ImgFrame][OpenCV]") {
    using dai::ImgFrame;

    const int rows = 16;
    const int cols = 16;

    auto makePattern = [&](int type, bool continuous) {
        cv::Mat big(rows + 50, cols + 50, type);
        for(int r = 0; r < big.rows; ++r) {
            for(int c = 0; c < big.cols; ++c) {
                if(CV_MAT_CN(type) == 3) {
                    switch(CV_MAT_DEPTH(type)) {
                        case CV_8U:
                            big.at<cv::Vec3b>(r, c) = cv::Vec3b{
                                static_cast<uint8_t>((r + c) % 256), static_cast<uint8_t>((r * 2 + c) % 256), static_cast<uint8_t>((r + 2 * c) % 256)};
                            break;
                        case CV_16U:
                            big.at<cv::Vec3w>(r, c) =
                                cv::Vec3w{static_cast<uint16_t>((r + c) * 10), static_cast<uint16_t>((r * 2 + c) * 5), static_cast<uint16_t>((r + 2 * c) * 3)};
                            break;
                        case CV_32S:
                            big.at<cv::Vec3i>(r, c) = cv::Vec3i{r * 100 + c, r * 200 + c * 2, r * 300 + c * 3};
                            break;
                        case CV_32F:
                            big.at<cv::Vec3f>(r, c) = cv::Vec3f{
                                static_cast<float>((r + c) / 10.0F), static_cast<float>((r * 2 + c) / 20.0F), static_cast<float>((r + 2 * c) / 30.0F)};
                            break;
                        default:
                            break;
                    }
                } else {
                    switch(CV_MAT_DEPTH(type)) {
                        case CV_8U:
                            big.at<uint8_t>(r, c) = static_cast<uint8_t>((r + c) % 256);
                            break;
                        case CV_16U:
                            big.at<uint16_t>(r, c) = static_cast<uint16_t>((r + c) * 4);
                            break;
                        case CV_32S:
                            big.at<int32_t>(r, c) = r * 50 + c;
                            break;
                        case CV_32F:
                            big.at<float>(r, c) = static_cast<float>((r + c) / 15.0F);
                            break;
                        default:
                            break;
                    }
                }
            }
        }
        cv::Mat roi = big(cv::Rect(3, 2, cols, rows));
        return continuous ? roi.clone() : roi;  // clone makes it continuous, otherwise ROI keeps a stride
    };

    auto matsClose = [](const cv::Mat& a, const cv::Mat& b, double tol) {
        if(a.size() != b.size() || a.type() != b.type()) return false;

        cv::Mat a64, b64;
        a.convertTo(a64, CV_MAKETYPE(CV_64F, a.channels()));
        b.convertTo(b64, CV_MAKETYPE(CV_64F, b.channels()));

        cv::Mat diff;
        cv::absdiff(a64, b64, diff);

        int mismatches = 0;
        if(diff.channels() == 1) {
            cv::Mat mask;
            cv::compare(diff, tol, mask, cv::CmpTypes::CMP_GT);
            mismatches = cv::countNonZero(mask);
        } else {
            std::vector<cv::Mat> channels;
            cv::split(diff, channels);
            for(const auto& c : channels) {
                cv::Mat mask;
                cv::compare(c, tol, mask, cv::CmpTypes::CMP_GT);
                mismatches += cv::countNonZero(mask);
            }
        }
        return mismatches == 0;
    };

    SECTION("getFrame throws when data is insufficient") {
        ImgFrame frame;
        frame.setType(ImgFrame::Type::BGR888i).setSize(4, 4);
        frame.setData(std::vector<uint8_t>(4));
        REQUIRE_THROWS_AS(frame.getFrame(), std::runtime_error);
    }

    SECTION("setCvFrame enforces channel requirements") {
        cv::Mat mono8(2, 2, CV_8UC1, cv::Scalar(1));
        cv::Mat bgr8(2, 2, CV_8UC3, cv::Scalar(1, 2, 3));

        REQUIRE_THROWS_AS(ImgFrame().setCvFrame(mono8, ImgFrame::Type::RGB888i), cv::Exception);
        REQUIRE_THROWS_AS(ImgFrame().setCvFrame(mono8, ImgFrame::Type::NV12), cv::Exception);
        REQUIRE_THROWS_AS(ImgFrame().setCvFrame(mono8, ImgFrame::Type::YUV420p), cv::Exception);
        REQUIRE_THROWS_AS(ImgFrame().setCvFrame(bgr8, ImgFrame::Type::RAW32), cv::Exception);
        REQUIRE_THROWS_AS(ImgFrame().setCvFrame(bgr8, ImgFrame::Type::GRAYF16), cv::Exception);
    }

    SECTION("BGR888i converts float to UINT8 with clamping") {
        cv::Mat bgr16f(1, 1, CV_32FC3);
        bgr16f.at<cv::Vec3f>(0, 0) = cv::Vec3f(1.1F, -1.8F, 300.1F);

        ImgFrame frame;
        auto bgrCopy = bgr16f.clone();
        REQUIRE_NOTHROW(frame.setCvFrame(bgr16f, ImgFrame::Type::BGR888i));
        REQUIRE(matsClose(bgr16f, bgrCopy, 0.1));  // ensure input not modified

        auto restored = frame.getFrame();
        REQUIRE(restored.type() == CV_8UC3);
        auto pix = restored.at<cv::Vec<uint8_t, 3>>(0, 0);
        REQUIRE(pix == cv::Vec<uint8_t, 3>(1, 0, 255));
    }

    SECTION("RAW32 requires single-channel input and preserves values") {
        cv::Mat single32s = (cv::Mat_<int32_t>(1, 3) << INT32_MIN, -1, UINT32_MAX - 1);
        ImgFrame frame;
        auto singleCopy = single32s.clone();
        frame.setCvFrame(single32s, ImgFrame::Type::RAW32).setSourceSize(single32s.cols, single32s.rows);
        REQUIRE(matsClose(single32s, singleCopy, 0.1));

        auto restored = frame.getFrame();
        REQUIRE(restored.type() == CV_32SC1);
        REQUIRE(restored.rows == single32s.rows);
        REQUIRE(restored.cols == single32s.cols);
        REQUIRE(cv::countNonZero(restored != single32s) == 0);

        cv::Mat bgr8(1, 1, CV_8UC3, cv::Scalar(1, 2, 3));
        REQUIRE_THROWS_AS(ImgFrame().setCvFrame(bgr8, ImgFrame::Type::RAW32), cv::Exception);
    }

    SECTION("Planar offsets are handled correctly") {
        ImgFrame frame;
        frame.setType(ImgFrame::Type::RGB888p).setSize(2, 1).setStride(2);
        frame.fb.p1Offset = 10;  // R
        frame.fb.p2Offset = 20;  // G
        frame.fb.p3Offset = 30;  // B

        std::vector<uint8_t> data(40, 0);
        data[frame.fb.p1Offset + 0] = 5;
        data[frame.fb.p1Offset + 1] = 6;
        data[frame.fb.p2Offset + 0] = 3;
        data[frame.fb.p2Offset + 1] = 4;
        data[frame.fb.p3Offset + 0] = 1;
        data[frame.fb.p3Offset + 1] = 2;
        frame.setData(data);

        auto restored = frame.getCvFrame();
        REQUIRE(restored.type() == CV_8UC3);
        REQUIRE(restored.rows == 1);
        REQUIRE(restored.cols == 2);
        auto p0 = restored.at<cv::Vec3b>(0, 0);
        auto p1 = restored.at<cv::Vec3b>(0, 1);
        REQUIRE(p0[0] == 1);
        REQUIRE(p0[1] == 3);
        REQUIRE(p0[2] == 5);
        REQUIRE(p1[0] == 2);
        REQUIRE(p1[1] == 4);
        REQUIRE(p1[2] == 6);
    }

    SECTION("Planar offsets default to sequential planes") {
        ImgFrame frame;
        frame.setType(ImgFrame::Type::RGB888p).setSize(2, 1).setStride(2);
        frame.fb.p1Offset = 0;
        frame.fb.p2Offset = 0;
        frame.fb.p3Offset = 0;

        // Default layout: R plane (2 bytes), G plane (2 bytes), B plane (2 bytes)
        std::vector<uint8_t> data = {
            7,
            8,  // R
            9,
            10,  // G
            11,
            12  // B
        };
        frame.setData(data);

        auto restored = frame.getCvFrame();
        REQUIRE(restored.type() == CV_8UC3);
        REQUIRE(restored.rows == 1);
        REQUIRE(restored.cols == 2);
        auto p0 = restored.at<cv::Vec3b>(0, 0);
        auto p1 = restored.at<cv::Vec3b>(0, 1);
        REQUIRE(p0[0] == 11);
        REQUIRE(p0[1] == 9);
        REQUIRE(p0[2] == 7);
        REQUIRE(p1[0] == 12);
        REQUIRE(p1[1] == 10);
        REQUIRE(p1[2] == 8);
    }

    const auto contiguousBgr = makePattern(CV_8UC3, true);
    const auto nonContiguousBgr = makePattern(CV_8UC3, false);

    SECTION("RGB / BGR 888 interleaved") {
        for(const auto& src : {contiguousBgr, nonContiguousBgr}) {
            for(auto type : {ImgFrame::Type::BGR888i, ImgFrame::Type::RGB888i}) {
                ImgFrame frame;
                auto srcCopy = src.clone();
                frame.setCvFrame(src, type).setSourceSize(cols, rows);
                REQUIRE(matsClose(src, srcCopy, 0.1));

                REQUIRE(frame.getType() == type);
                auto restored = frame.getCvFrame();
                REQUIRE(restored.type() == CV_8UC3);
                REQUIRE(matsClose(restored, src.clone(), 2.0));
            }
        }
    }

    SECTION("RGB/BGR 888 planar") {
        for(const auto& src : {contiguousBgr, nonContiguousBgr}) {
            for(auto type : {ImgFrame::Type::RGB888p, ImgFrame::Type::BGR888p}) {
                ImgFrame frame;
                auto srcCopy = src.clone();
                frame.setCvFrame(src, type).setSourceSize(cols, rows);
                REQUIRE(matsClose(src, srcCopy, 0.1));

                auto planar = frame.getFrame();
                REQUIRE(planar.type() == CV_8UC1);
                REQUIRE(planar.cols == cols);
                REQUIRE(planar.rows == rows * 3);

                auto restored = frame.getCvFrame();
                REQUIRE(restored.type() == CV_8UC3);
                REQUIRE(matsClose(restored, src.clone(), 2.0));
            }
        }
    }

    SECTION("F16F16F16 i/p") {
        cv::Mat continuousBGRFP32 = makePattern(CV_32FC3, true);
        continuousBGRFP32.convertTo(continuousBGRFP32, CV_16FC3);
        cv::Mat nonContiguousBGRFP32 = makePattern(CV_32FC3, false);
        nonContiguousBGRFP32.convertTo(nonContiguousBGRFP32, CV_16FC3);

        auto typesList = {
            ImgFrame::Type::RGBF16F16F16i,
            ImgFrame::Type::BGRF16F16F16i,
            ImgFrame::Type::RGBF16F16F16p,
            ImgFrame::Type::BGRF16F16F16p,
        };

        for(cv::Mat mat : {continuousBGRFP32, nonContiguousBGRFP32}) {
            for(auto type : typesList) {
                ImgFrame frame;
                auto matCopy = mat.clone();
                frame.setCvFrame(mat, type);
                frame.setSourceSize(cols, rows);
                REQUIRE(matsClose(mat, matCopy, 0.1));

                cv::Mat restored = frame.getCvFrame();
                REQUIRE(restored.type() == CV_16FC3);
                REQUIRE(matsClose(restored, mat, 1e-3));
            }
        }
    }

    SECTION("YUV and NV formats convert back to BGR") {
        for(const auto& src : {contiguousBgr, nonContiguousBgr}) {
            for(auto type : {ImgFrame::Type::YUV420p, ImgFrame::Type::NV12, ImgFrame::Type::NV21}) {
                ImgFrame frame;
                auto srcCopy = src.clone();
                frame.setCvFrame(src, type).setSourceSize(cols, rows);
                REQUIRE(matsClose(src, srcCopy, 0.0));

                auto raw = frame.getFrame();
                REQUIRE(raw.type() == CV_8UC1);
                REQUIRE(raw.cols == cols);

                auto restored = frame.getCvFrame();
                REQUIRE(restored.type() == CV_8UC3);
                REQUIRE(matsClose(restored, src.clone(), 3.0));
            }
        }
    }

    SECTION("YUV422i packs BGR as YUYV") {
        for(const auto& src : {contiguousBgr, nonContiguousBgr}) {
            ImgFrame frame;
            auto srcCopy = src.clone();
            frame.setCvFrame(src, ImgFrame::Type::YUV422i).setSourceSize(cols, rows);
            REQUIRE(matsClose(src, srcCopy, 0.0));
            REQUIRE(frame.getType() == ImgFrame::Type::YUV422i);
            REQUIRE(frame.getStride() == static_cast<unsigned int>(cols * 2));
            REQUIRE(frame.getData().size() == static_cast<size_t>(cols * rows * 2));

            auto raw = frame.getFrame();
            REQUIRE(raw.type() == CV_8UC2);
            REQUIRE(raw.cols == cols);
            REQUIRE(raw.rows == rows);

            auto restored = frame.getCvFrame();
            REQUIRE(restored.type() == CV_8UC3);
            REQUIRE(matsClose(restored, src.clone(), 3.0));
        }

        // White and mid-gray map to BT.601 limited-range Y with neutral chroma: Y0 U Y1 V
        cv::Mat known(1, 4, CV_8UC3);
        known.at<cv::Vec3b>(0, 0) = known.at<cv::Vec3b>(0, 1) = cv::Vec3b(255, 255, 255);
        known.at<cv::Vec3b>(0, 2) = known.at<cv::Vec3b>(0, 3) = cv::Vec3b(128, 128, 128);
        ImgFrame knownFrame;
        knownFrame.setCvFrame(known, ImgFrame::Type::YUV422i);
        const auto knownData = knownFrame.getData();
        REQUIRE(std::vector<uint8_t>(knownData.begin(), knownData.end()) == std::vector<uint8_t>{235, 128, 235, 128, 126, 128, 126, 128});

        REQUIRE_THROWS_AS(ImgFrame().setCvFrame(cv::Mat(2, 3, CV_8UC3, cv::Scalar::all(0)), ImgFrame::Type::YUV422i), cv::Exception);
        REQUIRE_THROWS_AS(ImgFrame().setCvFrame(cv::Mat(2, 4, CV_8UC1, cv::Scalar::all(0)), ImgFrame::Type::YUV422i), cv::Exception);
    }

    SECTION("YUV422i takes packed YUYV as-is") {
        cv::Mat bigYuyv(rows + 10, cols + 10, CV_8UC2);
        for(int r = 0; r < bigYuyv.rows; ++r) {
            for(int c = 0; c < bigYuyv.cols; ++c) {
                bigYuyv.at<cv::Vec2b>(r, c) = cv::Vec2b{static_cast<uint8_t>(16 + (r * 7 + c * 3) % 220), static_cast<uint8_t>(64 + (r + c * 5) % 128)};
            }
        }
        const cv::Mat contiguousYuyv = bigYuyv(cv::Rect(0, 0, cols, rows)).clone();
        const cv::Mat nonContiguousYuyv = bigYuyv(cv::Rect(4, 3, cols, rows));
        REQUIRE(contiguousYuyv.isContinuous());
        REQUIRE_FALSE(nonContiguousYuyv.isContinuous());

        for(const auto& src : {contiguousYuyv, nonContiguousYuyv}) {
            ImgFrame frame;
            frame.setCvFrame(src, ImgFrame::Type::YUV422i);
            REQUIRE(frame.getType() == ImgFrame::Type::YUV422i);
            REQUIRE(frame.getWidth() == static_cast<unsigned int>(cols));
            REQUIRE(frame.getHeight() == static_cast<unsigned int>(rows));
            REQUIRE(frame.getStride() == static_cast<unsigned int>(cols * 2));
            REQUIRE(frame.getData().size() == static_cast<size_t>(cols * rows * 2));

            // Bytes are copied unchanged
            auto raw = frame.getFrame();
            REQUIRE(raw.type() == CV_8UC2);
            REQUIRE(matsClose(raw, src.clone(), 0.0));

            cv::Mat expected;
            cv::cvtColor(src, expected, cv::COLOR_YUV2BGR_YUYV);
            REQUIRE(matsClose(frame.getCvFrame(), expected, 0.0));
        }

        // getFrame() output of a YUV422i frame round-trips byte for byte
        ImgFrame fromBgr;
        fromBgr.setCvFrame(contiguousBgr, ImgFrame::Type::YUV422i);
        ImgFrame roundTrip;
        roundTrip.setCvFrame(fromBgr.getFrame(), ImgFrame::Type::YUV422i);
        const auto a = fromBgr.getData();
        const auto b = roundTrip.getData();
        REQUIRE(std::vector<uint8_t>(a.begin(), a.end()) == std::vector<uint8_t>(b.begin(), b.end()));

        // Packed input must be 8-bit and have an even width
        REQUIRE_THROWS_AS(ImgFrame().setCvFrame(cv::Mat(2, 4, CV_16UC2, cv::Scalar::all(0)), ImgFrame::Type::YUV422i), cv::Exception);
        REQUIRE_THROWS_AS(ImgFrame().setCvFrame(cv::Mat(2, 3, CV_8UC2, cv::Scalar::all(0)), ImgFrame::Type::YUV422i), cv::Exception);
    }

    SECTION("Grayscale and raw depths") {
        auto gray8Cont = makePattern(CV_8UC1, true);
        auto gray8Roi = makePattern(CV_8UC1, false);
        auto gray16Roi = makePattern(CV_16UC1, false);
        auto gray32Roi = makePattern(CV_32SC1, false);
        auto gray32F = makePattern(CV_32FC1, true);

        for(const auto& src : {gray8Cont, gray8Roi}) {
            ImgFrame frame;
            auto srcCopy = src.clone();
            frame.setCvFrame(src, ImgFrame::Type::RAW8).setSourceSize(cols, rows);
            REQUIRE(matsClose(src, srcCopy, 0.1));
            auto restored = frame.getCvFrame();
            REQUIRE(restored.type() == CV_8UC1);
            REQUIRE(restored.rows == rows);
            REQUIRE(restored.cols == cols);
            REQUIRE(matsClose(restored, src.clone(), 0.1));
        }

        ImgFrame raw16;
        auto gray16Copy = gray16Roi.clone();
        raw16.setCvFrame(gray16Roi, ImgFrame::Type::RAW16).setSourceSize(cols, rows);
        REQUIRE(matsClose(gray16Roi, gray16Copy, 0.0));
        auto raw16Frame = raw16.getFrame();
        REQUIRE(raw16Frame.type() == CV_16UC1);
        REQUIRE(matsClose(raw16.getCvFrame(), gray16Roi.clone(), 0.0));

        ImgFrame grayF16;
        cv::Mat cvGray16f;
        gray32F.convertTo(cvGray16f, CV_16FC1);
        auto gray16fCopy = cvGray16f.clone();
        grayF16.setCvFrame(cvGray16f, ImgFrame::Type::GRAYF16).setSourceSize(cols, rows);
        REQUIRE(matsClose(cvGray16f, gray16fCopy, 0.1));
        auto grayF16Frame = grayF16.getFrame();
        REQUIRE(grayF16Frame.type() == CV_16FC1);
        REQUIRE(matsClose(grayF16.getCvFrame(), cvGray16f, 1e-3));

        ImgFrame raw32;
        auto gray32Copy = gray32Roi.clone();
        raw32.setCvFrame(gray32Roi, ImgFrame::Type::RAW32).setSourceSize(cols, rows);
        REQUIRE(matsClose(gray32Roi, gray32Copy, 0.1));
        auto raw32Frame = raw32.getFrame();
        REQUIRE_FALSE(raw32Frame.empty());
    }

    ImgFrame empty;
    empty.setType(ImgFrame::Type::BGR888i);
    REQUIRE_THROWS_AS(empty.getFrame(), std::runtime_error);
}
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
        cv::RNG(size.area() + cvType).fill(big, cv::RNG::UNIFORM, cv::Scalar::all(-20), cv::Scalar::all(300));  // out of range values exercise saturation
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
            for(auto size : {cv::Size(18, 12), cv::Size(17, 15), cv::Size(131, 15)}) {
                if(size.width % 2 != 0 && !c.oddSizes) continue;
                for(bool continuous : {true, false}) {
                    CAPTURE(c.type, inputType, size.width, size.height, continuous);
                    const cv::Mat src = input(inputType, size, continuous);
                    const cv::Mat expected = c.reference(src).clone();
                    dai::ImgFrame frame;
                    frame.setCvFrame(src, c.type);
                    REQUIRE(frame.getType() == c.type);
                    REQUIRE(frame.getWidth() == static_cast<unsigned>(size.width));
                    REQUIRE(frame.getHeight() == static_cast<unsigned>(size.height));
                    REQUIRE(frame.getStride() == expected.cols * expected.elemSize());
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
TEST_CASE("getFrame(false) rejects data that is shorter than the strided view", "[ImgFrame][OpenCV]") {
    dai::ImgFrame frame;
    frame.setType(dai::ImgFrame::Type::GRAY8).setSize(32, 24).setStride(40);
    frame.setData(makeSequential(32 * 24));
    REQUIRE_THROWS_AS(frame.getFrame(false), std::runtime_error);
    REQUIRE_THROWS_AS(frame.getCvFrame(), std::runtime_error);

    constexpr size_t withoutLastPadding = 40 * 23 + 32;
    frame.setData(makeSequential(withoutLastPadding - 1));
    REQUIRE_THROWS_AS(frame.getFrame(false), std::runtime_error);
    frame.setData(makeSequential(withoutLastPadding));
    const cv::Mat view = frame.getFrame(false);
    REQUIRE(view.ptr(23) + 32 == frame.getData().data() + withoutLastPadding);
    const cv::Mat copy = frame.getFrame(true);
    REQUIRE(copy.isContinuous());
    REQUIRE(copy.data != view.data);
    REQUIRE(cv::norm(copy, view, cv::NORM_INF) == 0);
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
TEST_CASE("getFrame rejects a strided size that does not fit in 32 bits", "[ImgFrame][OpenCV]") {
    dai::ImgFrame frame;
    frame.setType(dai::ImgFrame::Type::GRAY8).setSize(1, 4097).setStride(1U << 20);
    frame.setData(makeSequential(4097));
    REQUIRE_THROWS_AS(frame.getFrame(false), std::runtime_error);
}
TEST_CASE("getCvFrame reads NV12 with a padded Y plane and no padding after the chroma rows", "[ImgFrame][OpenCV]") {
    constexpr int width = 32, height = 20, stride = 40, planeHeight = 24;
    const auto type = GENERATE(dai::ImgFrame::Type::NV12, dai::ImgFrame::Type::NV21);
    cv::Mat image(height, width, CV_8UC3);
    cv::RNG(1).fill(image, cv::RNG::UNIFORM, 0, 256);
    dai::ImgFrame packed;
    packed.setCvFrame(image, type);
    const cv::Mat rows = packed.getFrame(false);

    std::vector<uint8_t> data(stride * (planeHeight + height / 2 - 1) + width);
    for(int y = 0; y < rows.rows; ++y) std::copy_n(rows.ptr(y), width, data.data() + stride * (y < height ? y : y - height + planeHeight));
    dai::ImgFrame padded;
    padded.setType(type).setSize(width, height).setStride(stride);
    padded.fb.p1Offset = 0;
    padded.fb.p2Offset = padded.fb.p3Offset = stride * planeHeight;
    padded.setData(std::vector<uint8_t>(data));

    REQUIRE(cv::norm(padded.getCvFrame(), packed.getCvFrame(), cv::NORM_INF) == 0);
    REQUIRE_THROWS_AS(padded.getFrame(false), std::runtime_error);
    data.pop_back();
    padded.setData(std::move(data));
    REQUIRE_THROWS_AS(padded.getCvFrame(), std::runtime_error);
}
TEST_CASE("getCvFrame reads NV12 planes at their offsets and checks that both fit in the data", "[ImgFrame][OpenCV]") {
    constexpr int width = 32, height = 8;
    const auto type = GENERATE(dai::ImgFrame::Type::NV12, dai::ImgFrame::Type::NV21);
    cv::Mat image(height, width, CV_8UC3);
    cv::RNG(2).fill(image, cv::RNG::UNIFORM, 0, 256);
    dai::ImgFrame packed;
    packed.setCvFrame(image, type);

    SECTION("planes after a prefix") {
        constexpr size_t prefix = 100;
        std::vector<uint8_t> data(prefix, 0);
        data.insert(data.end(), packed.getData().begin(), packed.getData().end());
        dai::ImgFrame shifted;
        shifted.setType(type).setSize(width, height).setStride(width);
        shifted.fb.p1Offset = prefix;
        shifted.fb.p2Offset = shifted.fb.p3Offset = prefix + width * height;
        shifted.setData(std::move(data));
        REQUIRE(cv::norm(shifted.getCvFrame(), packed.getCvFrame(), cv::NORM_INF) == 0);
    }
    SECTION("chroma plane that starts inside the Y plane") {
        const unsigned planeStride = GENERATE(1U, 16U, 32U);
        dai::ImgFrame frame;
        frame.setType(type).setSize(width, height).setStride(width);
        frame.fb.p1Offset = 0;
        frame.fb.p2Offset = frame.fb.p3Offset = planeStride;
        frame.setData(makeSequential(planeStride + width * (height / 2 - 1) + width));  // fits the chroma rows only
        REQUIRE_THROWS_AS(frame.getCvFrame(), std::runtime_error);
    }
    SECTION("stride that does not fit in an int") {
        dai::ImgFrame frame;
        frame.setType(type).setSize(width, 2).setStride(1U << 31);
        frame.setData(makeSequential(width * 3));
        REQUIRE_THROWS_AS(frame.getCvFrame(), std::runtime_error);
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
TEST_CASE("ImgFrame setters copy only the selected ROI and retain independent storage", "[ImgFrame][OpenCV][Copy]") {
    using Type = dai::ImgFrame::Type;
    for(auto type : {Type::BGR888i,
                     Type::BGR888p,
                     Type::RGB888p,
                     Type::GRAY8,
                     Type::RAW16,
                     Type::GRAYF16,
                     Type::RAW32,
                     Type::BGRF16F16F16i,
                     Type::BGRF16F16F16p,
                     Type::RGBF16F16F16p}) {
        CAPTURE(type);
        int cvType = CV_8UC3;
        if(type == Type::GRAY8) cvType = CV_8UC1;
        if(type == Type::RAW16) cvType = CV_16UC1;
        if(type == Type::GRAYF16) cvType = CV_16FC1;
        if(type == Type::RAW32) cvType = CV_32SC1;
        if(type == Type::BGRF16F16F16i || type == Type::BGRF16F16F16p || type == Type::RGBF16F16F16p) cvType = CV_16FC3;
        cv::Mat parent(4, 8, cvType, cv::Scalar(11, 22, 33));
        auto roi = parent(cv::Rect(2, 1, 4, 1));
        REQUIRE(roi.isContinuous());
        auto expected = roi.clone();
        dai::ImgFrame frame;
        frame.setCvFrame(roi, type);
        REQUIRE(frame.getData().size() == expected.total() * expected.elemSize());
        REQUIRE(std::memcmp(roi.data, expected.data, expected.total() * expected.elemSize()) == 0);
        roi.setTo(cv::Scalar::all(0));
        auto restored = frame.getCvFrame();
        REQUIRE(std::memcmp(restored.data, expected.data, expected.total() * expected.elemSize()) == 0);
    }

    cv::Mat parent(4, 8, CV_8UC1, cv::Scalar(5));
    auto roi = parent(cv::Rect(2, 1, 4, 1));
    roi.setTo(42);
    dai::ImgFrame frame;
    frame.setSize(roi.cols, roi.rows).setType(Type::RAW8);
    frame.setFrame(roi);
    REQUIRE(frame.getData().size() == 4);
    REQUIRE(std::all_of(frame.getData().begin(), frame.getData().end(), [](uint8_t value) { return value == 42; }));
}
TEST_CASE("Depth colorization preserves shared input and matches Mat colorization", "[ImgFrame][OpenCV]") {
    using Type = dai::ImgFrame::Type;
    for(auto type : {Type::RAW16, Type::GRAY8, Type::GRAYF16, Type::BGR888i}) {
        CAPTURE(type);
        cv::Mat input(2, 4, type == Type::BGR888i ? CV_8UC3 : CV_16UC1, cv::Scalar::all(50));
        dai::ImgFrame frame;
        frame.setCvFrame(input, type);
        const auto data = frame.getData();
        const std::vector<uint8_t> original(data.begin(), data.end());
        const auto expected = dai::utility::colorizeDepthFrame(frame.getCvFrame(), 1, 100, cv::COLORMAP_TURBO, false);
        auto colored = dai::utility::colorizeDepthFrame(frame, 1, 100, cv::COLORMAP_TURBO, false);
        REQUIRE(cv::norm(colored.getFrame(), expected, cv::NORM_INF) == 0);
        REQUIRE(std::equal(original.begin(), original.end(), frame.getData().begin()));

        std::vector<uint8_t> moved(16, 0);
        moved.insert(moved.end(), original.begin(), original.end());
        frame.setData(std::move(moved));
        frame.fb.p1Offset = 16;
        colored = dai::utility::colorizeDepthFrame(frame, 1, 100, cv::COLORMAP_TURBO, false);
        REQUIRE(cv::norm(colored.getFrame(), expected, cv::NORM_INF) == 0);
    }
}

TEST_CASE("colorizeDepthFrame gives integer depth the colors of the same depth in float", "[ImgFrame][OpenCV]") {
    const auto type = GENERATE(CV_16UC1, CV_8UC1);
    const auto range = GENERATE(std::pair{300.0f, 12000.0f},
                                std::pair{0.0f, 0.0f},  // From the depth itself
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

TEST_CASE("Borrowed frame views are used read-only and preserve padded inputs", "[ImgFrame][OpenCV][copy]") {
    using Type = dai::ImgFrame::Type;
    for(auto type : {Type::BGR888i, Type::RAW8, Type::RAW16, Type::GRAYF16, Type::RGB888p}) {
        CAPTURE(type);
        dai::ImgFrame frame;
        cv::Mat input(2, 4, type == Type::BGR888i || type == Type::RGB888p ? CV_8UC3 : CV_16UC1, cv::Scalar::all(10));
        frame.setCvFrame(input, type);
        if(type != Type::RGB888p) {
            frame.setStride(frame.getStride() + 8);
            frame.setData(std::vector<uint8_t>(static_cast<size_t>(frame.getStride()) * frame.getHeight(), 10));
        }
        const auto data = frame.getData();
        const std::vector<uint8_t> original(data.begin(), data.end());
        const dai::ImgFrame& readOnlyFrame = frame;
        const cv::Mat view = dai::utility::getCvFrameView(readOnlyFrame);
        REQUIRE((view.data == data.data()) == (type != Type::RGB888p));
        cv::Mat converted;
        view.convertTo(converted, CV_32F);
        cv::Mat gray;
        if(view.channels() == 3) cv::cvtColor(view, gray, cv::COLOR_BGR2GRAY);
        REQUIRE(std::equal(original.begin(), original.end(), frame.getData().begin()));
    }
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
        pixel = cv::Scalar(300, 22, 11);  // setCvFrame takes BGR input and stores native RGB.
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

TEST_CASE("Host Align remaps planar views without modifying the input", "[ImgFrame][OpenCV][copy]") {
    using Type = dai::ImgFrame::Type;
    for(auto type : {Type::BGR888p, Type::RGB888p}) {
        for(bool padded : {false, true}) {
            CAPTURE(type, padded);
            dai::Pipeline pipeline(false);
            auto align = pipeline.create<dai::node::Align>();
            align->setRunOnHost(true);
            auto input = align->input.createInputQueue();
            auto target = align->inputAlignTo.createInputQueue();
            auto output = align->outputAligned.createOutputQueue();
            auto frame = std::make_shared<dai::ImgFrame>();
            cv::Mat bgr(4, 8, CV_8UC3);
            cv::randu(bgr, 0, 255);
            frame->setCvFrame(bgr, type);
            if(padded) {
                const size_t stride = frame->getWidth() + 8;
                const size_t planeSize = stride * frame->getHeight();
                std::vector<uint8_t> bytes(planeSize * 3, 0xEE);
                for(size_t plane = 0; plane < 3; ++plane) {
                    for(size_t y = 0; y < frame->getHeight(); ++y) {
                        for(size_t x = 0; x < frame->getWidth(); ++x) {
                            bytes[plane * planeSize + y * stride + x] = bgr.at<cv::Vec3b>(y, x)[type == Type::RGB888p ? 2 - plane : plane];
                        }
                    }
                }
                frame->setStride(stride);
                frame->fb.p1Offset = 0;
                frame->fb.p2Offset = planeSize;
                frame->fb.p3Offset = 2 * planeSize;
                frame->setData(std::move(bytes));
            }
            dai::ImgTransformation transform(8, 4);
            transform.setIntrinsicMatrix({{{100, 0, 4}, {0, 100, 2}, {0, 0, 1}}});
            dai::Extrinsics extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
            extrinsics.toDeviceId = "copy-test";
            transform.setExtrinsics(extrinsics);
            frame->setTransformation(transform);
            auto reference = std::make_shared<dai::ImgFrame>();
            reference->setCvFrame(cv::Mat(4, 8, CV_8UC1, cv::Scalar(0)), Type::GRAY8);
            reference->setTransformation(transform);
            const std::vector<uint8_t> original(frame->getData().begin(), frame->getData().end());
            pipeline.start();
            target->send(reference);
            input->send(frame);
            bool timedOut = false;
            auto aligned = output->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
            pipeline.stop();
            REQUIRE_FALSE(timedOut);
            REQUIRE(aligned != nullptr);
            REQUIRE(cv::norm(aligned->getCvFrame(), bgr, cv::NORM_INF) == 0);
            REQUIRE(std::equal(original.begin(), original.end(), frame->getData().begin()));
        }
    }
}

TEST_CASE("ImgFrame getCvFrame NV12/NV21 matches OpenCV across supported resolutions", "[ImgFrame][OpenCV][NV12]") {
    using Type = dai::ImgFrame::Type;

    static constexpr size_t kExtraStep = 64;
    struct PaddedAllocator : cv::MatAllocator {
        cv::UMatData* allocate(
            int dims, const int* sizes, int type, void* data, size_t* step, cv::AccessFlag flags, cv::UMatUsageFlags usageFlags) const override {
            if(dims == 2 && data == nullptr && step != nullptr) {
                const size_t paddedStep = static_cast<size_t>(sizes[1]) * CV_ELEM_SIZE(type) + kExtraStep;
                const size_t total = paddedStep * static_cast<size_t>(sizes[0]);
                auto* u = new cv::UMatData(this);
                u->data = u->origdata = static_cast<uchar*>(cv::fastMalloc(total));
                u->size = total;
                step[0] = paddedStep;
                return u;
            }
            return cv::Mat::getStdAllocator()->allocate(dims, sizes, type, data, step, flags, usageFlags);
        }
        bool allocate(cv::UMatData* u, cv::AccessFlag accessFlags, cv::UMatUsageFlags usageFlags) const override {
            return cv::Mat::getStdAllocator()->allocate(u, accessFlags, usageFlags);
        }
        void deallocate(cv::UMatData* u) const override {
            if(u == nullptr) return;
            cv::fastFree(u->origdata);
            delete u;
        }
    };

    const int threadsBefore = cv::getNumThreads();
    const std::vector<std::pair<int, int>> resolutions = {
        {12, 4},       // < 16px width fallback
        {16, 2},       // minimum AVX2 size
        {18, 4},       // AVX2 + 2px tail
        {300, 300},    // NN preview (non-multiple of 16)
        {416, 416},    // YOLO preview
        {640, 400},    // THE_400_P
        {640, 480},    // THE_480_P
        {804, 672},    // VD55H1 (non-multiple of 16)
        {1280, 720},   // THE_720_P
        {1280, 800},   // THE_800_P
        {1920, 1080},  // THE_1080_P
        {1920, 1200},  // THE_1200_P
        {2592, 1944},  // THE_5_MP
        {3840, 2160},  // THE_4_K
        {4000, 3000},  // THE_4000X3000
        {4056, 3040},  // THE_12_MP (non-multiple of 16)
        {4208, 3120},  // THE_13_MP
        {4224, 3136},  // THE_4224X3136
    };

    cv::RNG rng(12345);
    for(const auto& [w, h] : resolutions) {
        const size_t yBytes = static_cast<size_t>(w) * static_cast<size_t>(h);
        const size_t uvBytes = static_cast<size_t>(w) * static_cast<size_t>(h / 2);
        std::vector<uint8_t> raw(yBytes + uvBytes);
        cv::Mat rawView(1, static_cast<int>(raw.size()), CV_8UC1, raw.data());
        rng.fill(rawView, cv::RNG::UNIFORM, 0, 256);

        cv::Mat frameY(h, w, CV_8UC1, raw.data(), w);
        cv::Mat frameUV(h / 2, w / 2, CV_8UC2, raw.data() + yBytes, w);

        for(auto type : {Type::NV12, Type::NV21}) {
            CAPTURE(w, h, type);
            const int code = type == Type::NV21 ? cv::COLOR_YUV2BGR_NV21 : cv::COLOR_YUV2BGR_NV12;
            cv::Mat expected;
            cv::cvtColorTwoPlane(frameY, frameUV, expected, code);

            dai::ImgFrame img;
            img.setSize(w, h);
            img.setType(type);
            img.setData(raw);

            cv::Mat actual = img.getCvFrame();
            REQUIRE(actual.size() == expected.size());
            REQUIRE(actual.type() == expected.type());
            REQUIRE(cv::norm(actual, expected, cv::NORM_INF) == 0);
        }
    }

    // Padded input stride + padded custom allocator output for NV12, NV21, and BGR888i. The larger size is converted in several bands.
    PaddedAllocator paddedAlloc;
    for(const auto& [w, h] : {std::pair{302, 64}, std::pair{2594, 1946}}) {
        const size_t stride = static_cast<size_t>(w) + 67;
        const size_t yPlane = stride * h;
        const size_t uvPlane = stride * (h / 2);
        std::vector<uint8_t> raw(yPlane + uvPlane, 0xCC);
        cv::Mat yMat(h, w, CV_8UC1, raw.data(), stride);
        cv::Mat uvMat(h / 2, w / 2, CV_8UC2, raw.data() + yPlane, stride);
        rng.fill(yMat, cv::RNG::UNIFORM, 0, 256);
        rng.fill(uvMat, cv::RNG::UNIFORM, 0, 256);

        for(auto type : {Type::NV12, Type::NV21}) {
            CAPTURE(w, h, type);
            const int code = type == Type::NV21 ? cv::COLOR_YUV2BGR_NV21 : cv::COLOR_YUV2BGR_NV12;
            cv::Mat expected;
            cv::cvtColorTwoPlane(yMat, uvMat, expected, code);

            dai::ImgFrame img;
            img.setSize(w, h);
            img.setStride(stride);
            img.setType(type);
            img.setData(raw);

            cv::Mat actual = img.getCvFrame(&paddedAlloc);
            REQUIRE(actual.step[0] == static_cast<size_t>(w) * 3 + kExtraStep);
            REQUIRE(cv::norm(actual, expected, cv::NORM_INF) == 0);
        }

        cv::Mat bgr(h, w, CV_8UC3);
        rng.fill(bgr, cv::RNG::UNIFORM, 0, 256);
        dai::ImgFrame bgrImg;
        bgrImg.setCvFrame(bgr, Type::BGR888i);
        cv::Mat bgrOut = bgrImg.getCvFrame(&paddedAlloc);
        REQUIRE(bgrOut.step[0] == static_cast<size_t>(w) * 3 + kExtraStep);
        REQUIRE(cv::norm(bgrOut, bgr, cv::NORM_INF) == 0);
    }

    REQUIRE(cv::getNumThreads() == threadsBefore);
}

TEST_CASE("Benchmark ImgFrame getCvFrame NV12/NV21 vs OpenCV", "[.][ImgFrame][OpenCV][NV12][benchmark]") {
    using Type = dai::ImgFrame::Type;

    auto procCpuMs = []() -> double {
    #if defined(CLOCK_PROCESS_CPUTIME_ID)
        timespec ts{};
        clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
        return static_cast<double>(ts.tv_sec) * 1e3 + static_cast<double>(ts.tv_nsec) * 1e-6;
    #else
        return 0.0;
    #endif
    };

    struct BenchCase {
        const char* name;
        int w;
        int h;
        int iters;
    };
    const BenchCase cases[] = {
        {"1080p NV12", 1920, 1080, 100},
        {"4K NV12", 3840, 2160, 60},
    };

    const int origThreads = cv::getNumThreads();
    std::printf("OpenCV %s, default numThreads=%d\n", CV_VERSION, origThreads);

    cv::RNG rng(42);
    for(const auto& cs : cases) {
        const size_t yBytes = static_cast<size_t>(cs.w) * static_cast<size_t>(cs.h);
        const size_t uvBytes = static_cast<size_t>(cs.w) * static_cast<size_t>(cs.h / 2);
        std::vector<uint8_t> raw(yBytes + uvBytes);
        cv::Mat rawView(1, static_cast<int>(raw.size()), CV_8UC1, raw.data());
        rng.fill(rawView, cv::RNG::UNIFORM, 0, 256);

        cv::Mat frameY(cs.h, cs.w, CV_8UC1, raw.data(), static_cast<size_t>(cs.w));
        cv::Mat frameUV(cs.h / 2, cs.w / 2, CV_8UC2, raw.data() + yBytes, static_cast<size_t>(cs.w));

        dai::ImgFrame img;
        img.setSize(cs.w, cs.h);
        img.setType(Type::NV12);
        img.setData(raw);

        cv::Mat expected;
        cv::cvtColorTwoPlane(frameY, frameUV, expected, cv::COLOR_YUV2BGR_NV12);
        cv::Mat actual = img.getCvFrame();
        REQUIRE(cv::norm(actual, expected, cv::NORM_INF) == 0);

        struct Result {
            double wallMs;
            double cpuMs;
        };
        auto measure = [&](auto&& fn) -> Result {
            for(int i = 0; i < 5; ++i) fn();
            const double c0 = procCpuMs();
            const auto t0 = std::chrono::steady_clock::now();
            for(int i = 0; i < cs.iters; ++i) fn();
            const auto t1 = std::chrono::steady_clock::now();
            const double c1 = procCpuMs();
            return {
                std::chrono::duration<double, std::milli>(t1 - t0).count() / cs.iters,
                (c1 - c0) / cs.iters,
            };
        };

        cv::Mat cvOut;
        cv::setNumThreads(origThreads);
        const Result cvDefault = measure([&] { cv::cvtColorTwoPlane(frameY, frameUV, cvOut, cv::COLOR_YUV2BGR_NV12); });
        cv::setNumThreads(1);
        const Result cvSingle = measure([&] { cv::cvtColorTwoPlane(frameY, frameUV, cvOut, cv::COLOR_YUV2BGR_NV12); });
        cv::setNumThreads(origThreads);
        const Result fastPath = measure([&] {
            cv::Mat out = img.getCvFrame();
            (void)out;
        });

        REQUIRE(cv::getNumThreads() == origThreads);

        const double cpuDeltaDefaultPct = cvDefault.cpuMs > 0.0 ? (fastPath.cpuMs - cvDefault.cpuMs) / cvDefault.cpuMs * 100.0 : 0.0;
        const double cpuDeltaSinglePct = cvSingle.cpuMs > 0.0 ? (fastPath.cpuMs - cvSingle.cpuMs) / cvSingle.cpuMs * 100.0 : 0.0;
        std::printf("  %-12s cv default (%2dT)  wall=%.3f ms  cpu=%.3f ms\n", cs.name, origThreads, cvDefault.wallMs, cvDefault.cpuMs);
        std::printf("  %-12s cv single  ( 1T)  wall=%.3f ms  cpu=%.3f ms\n", cs.name, cvSingle.wallMs, cvSingle.cpuMs);
        std::printf("  %-12s getCvFrame (SIMD) wall=%.3f ms  cpu=%.3f ms  (cpu vs default: %+.1f%%, vs 1T: %+.1f%%)\n",
                    cs.name,
                    fastPath.wallMs,
                    fastPath.cpuMs,
                    cpuDeltaDefaultPct,
                    cpuDeltaSinglePct);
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

    // A Memory backing whose setSize() throws or ignores resizes must fall back to VectorMemory with the requested bytes and size.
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
    // SharedMemory-backed buffers must not be truncated or mutated in place by Buffer::setData(const vector&).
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
