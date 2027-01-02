#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <tuple>
#include <utility>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/depthai.hpp"
#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/pipeline/datatype/ImageManipConfig.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/properties/ImageManipProperties.hpp"

namespace {

// ImageManip drops a frame that it cannot process and only logs an error. Wait
// with a timeout, so that a dropped frame fails the current test case instead
// of blocking the test until ctest stops it.
std::shared_ptr<dai::ImgFrame> nextFrame(dai::MessageQueue& queue, const char* what = "ImageManip output") {
    constexpr auto FRAME_TIMEOUT = std::chrono::seconds(15);
    bool timedOut = false;
    auto frame = queue.get<dai::ImgFrame>(FRAME_TIMEOUT, timedOut);
    if(timedOut) FAIL("No " << what << " in " << FRAME_TIMEOUT.count() << " s");
    REQUIRE(frame != nullptr);
    return frame;
}

// Discovery does not boot the device: skipping after a pipeline has booted it
// costs about 15 s on RVC2 PoE. Call it before GENERATE, so that a test case
// skips once and not once for each generated value, and build the pipeline on
// the returned device.
dai::DeviceInfo availableDevice() {
    const auto [found, info] = dai::Device::getAnyAvailableDevice();
    REQUIRE(found);
    return info;
}

std::vector<cv::Mat> fractionalCropPlanes(dai::ImgFrame& frame) {
    if(frame.getType() != dai::ImgFrame::Type::NV12) return {frame.getFrame()};

    auto* data = frame.getData().data();
    return {cv::Mat(frame.getHeight(), frame.getWidth(), CV_8UC1, data, frame.getStride()),
            cv::Mat(frame.getHeight() / 2, frame.getWidth() / 2, CV_8UC2, data + frame.getPlaneStride(0), frame.getStride())};
}

cv::Mat createCropTestImage(int width, int height) {
    cv::Mat image(height, width, CV_8UC3);
    cv::RNG rng(7061);
    rng.fill(image, cv::RNG::UNIFORM, 0, 256);
    cv::GaussianBlur(image, image, cv::Size(7, 7), 1.5);
    cv::rectangle(image, cv::Rect(35, 45, 125, 80), cv::Scalar(30, 220, 70), cv::FILLED);
    cv::rectangle(image, cv::Rect(280, 180, 95, 55), cv::Scalar(230, 60, 180), 5);
    cv::circle(image, cv::Point(330, 90), 38, cv::Scalar(180, 240, 20), cv::FILLED);
    cv::line(image, cv::Point(60, 270), cv::Point(420, 130), cv::Scalar(250, 30, 120), 5);
    return image;
}

struct ManipCropCase {
    cv::RotatedRect rectangle;
    bool axisAligned;
};

std::vector<ManipCropCase> createManipCropCases() {
    const std::array<cv::Size2f, 4> sizes = {{{64, 64}, {80, 128}, {192, 112}, {128.5f, 80.25f}}};
    const std::array<cv::Point2f, 3> centers = {{{256, 160}, {140.25f, 115.75f}, {365.5f, 205.25f}}};
    std::vector<ManipCropCase> cases;
    cases.reserve(sizes.size() * centers.size() * 26);
    for(const auto& size : sizes) {
        for(const auto& center : centers) {
            for(int angle = -180; angle <= 180; angle += 15) {
                cases.push_back({cv::RotatedRect(center, size, static_cast<float>(angle)), false});
            }
            cases.push_back({cv::RotatedRect(center, size, 0), true});
        }
    }
    return cases;
}

// ImageManip matrices use continuous coordinates (the center of pixel i is at i + 0.5), cv::warpAffine uses pixel indices
void atPixelCenters(cv::Mat& affine) {
    affine.at<double>(0, 2) += 0.5 * (affine.at<double>(0, 0) + affine.at<double>(0, 1) - 1.0);
    affine.at<double>(1, 2) += 0.5 * (affine.at<double>(1, 0) + affine.at<double>(1, 1) - 1.0);
}

cv::Mat referenceManipCrop(const cv::Mat& image, const cv::RotatedRect& rectangle, dai::Platform platform) {
    auto transform = cv::getRotationMatrix2D(rectangle.center, rectangle.angle, 1.0);
    transform.at<double>(0, 2) += rectangle.size.width / 2.0 - rectangle.center.x;
    transform.at<double>(1, 2) += rectangle.size.height / 2.0 - rectangle.center.y;
    if(platform == dai::Platform::RVC2) {
        // RVC2 samples its warp mesh endpoints at the first and last output
        // pixels, whereas OpenCV uses an extent ending one pixel past the last.
        transform.row(0) *= (static_cast<int>(rectangle.size.width) - 1.0) / static_cast<int>(rectangle.size.width);
        transform.row(1) *= (static_cast<int>(rectangle.size.height) - 1.0) / static_cast<int>(rectangle.size.height);
    } else {
        atPixelCenters(transform);
    }
    cv::Mat expected;
    cv::warpAffine(image, expected, transform, cv::Size(static_cast<int>(rectangle.size.width), static_cast<int>(rectangle.size.height)), cv::INTER_LINEAR);
    return expected;
}

cv::Mat exactWarpAffine(const cv::Mat& source, const cv::Mat& transform, cv::Size size, const cv::Scalar& background) {
    cv::Mat inverse;
    cv::invertAffineTransform(transform, inverse);
    const auto m = [&](int row, int col) { return inverse.at<double>(row, col); };
    const int channels = source.channels();
    cv::Mat out(size, CV_64FC(channels));
    for(int y = 0; y < size.height; ++y) {
        for(int x = 0; x < size.width; ++x) {
            const double u = m(0, 0) * x + m(0, 1) * y + m(0, 2), v = m(1, 0) * x + m(1, 1) * y + m(1, 2);
            const int u0 = static_cast<int>(std::floor(u)), v0 = static_cast<int>(std::floor(v));
            const double fu = u - u0, fv = v - v0;
            for(int c = 0; c < channels; ++c) {
                const auto tap = [&](int px, int py) {
                    const bool inside = px >= 0 && py >= 0 && px < source.cols && py < source.rows;
                    return inside ? static_cast<double>(source.ptr<uint8_t>(py)[px * channels + c]) : background[c];
                };
                out.ptr<double>(y)[x * channels + c] =
                    (1 - fv) * ((1 - fu) * tap(u0, v0) + fu * tap(u0 + 1, v0)) + fv * ((1 - fu) * tap(u0, v0 + 1) + fu * tap(u0 + 1, v0 + 1));
            }
        }
    }
    return out;
}

void checkManipCrop(const cv::Mat& actual, const cv::Mat& expected) {
    REQUIRE(actual.size() == expected.size());
    REQUIRE(actual.type() == expected.type());
    cv::Mat difference;
    cv::absdiff(actual, expected, difference);
    const auto channels = difference.reshape(1);
    const double meanError = cv::mean(channels)[0];
    const double outlierFraction = static_cast<double>(cv::countNonZero(channels > 16)) / channels.total();
    CAPTURE(meanError, outlierFraction);
    // Compare corresponding pixels, allowing rounding and interpolation-table
    // approximations. A few high-contrast edge pixels may differ more, but a
    // displaced or incorrectly rotated crop still produces substantial errors.
    CHECK(meanError <= 2.0);
    CHECK(outlierFraction <= 0.01);
}

}  // namespace

TEST_CASE("ImageManip crops match OpenCV across rotations sizes and offsets", "[imagemanip][crop][opencv]") {
    const bool normalizedCoords = GENERATE(false, true);
    const auto type = GENERATE(dai::ImgFrame::Type::GRAY8, dai::ImgFrame::Type::BGR888i);
    CAPTURE(normalizedCoords, type);
    constexpr int inputWidth = 512, inputHeight = 320;
    auto image = createCropTestImage(inputWidth, inputHeight);
    if(type == dai::ImgFrame::Type::GRAY8) cv::cvtColor(image, image, cv::COLOR_BGR2GRAY);

    dai::Pipeline pipeline;
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setMaxOutputFrameSize(inputWidth * inputHeight * 3);
    manip->inputConfig.setWaitForMessage(true);
    auto inputQueue = manip->inputImage.createInputQueue();
    auto configQueue = manip->inputConfig.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();
    pipeline.start();

    int sequence = 0;
    for(const auto& crop : createManipCropCases()) {
        const auto& rect = crop.rectangle;
        CAPTURE(crop.axisAligned, rect.center.x, rect.center.y, rect.size.width, rect.size.height, rect.angle);
        const float xScale = normalizedCoords ? 1.f / inputWidth : 1.f;
        const float yScale = normalizedCoords ? 1.f / inputHeight : 1.f;
        auto config = std::make_shared<dai::ImageManipConfig>();
        if(crop.axisAligned) {
            config->addCrop(dai::Rect((rect.center.x - rect.size.width / 2) * xScale,
                                      (rect.center.y - rect.size.height / 2) * yScale,
                                      rect.size.width * xScale,
                                      rect.size.height * yScale,
                                      normalizedCoords),
                            normalizedCoords);
        } else {
            config->addCropRotatedRect(dai::RotatedRect(dai::Point2f(rect.center.x * xScale, rect.center.y * yScale, normalizedCoords),
                                                        dai::Size2f(rect.size.width * xScale, rect.size.height * yScale, normalizedCoords),
                                                        rect.angle),
                                       normalizedCoords);
        }
        config->setFrameType(type);
        auto input = std::make_shared<dai::ImgFrame>();
        input->setCvFrame(image, type);
        input->setSequenceNum(sequence);
        configQueue->send(config);
        inputQueue->send(input);
        auto output = nextFrame(*outputQueue);
        REQUIRE(output->getType() == type);
        REQUIRE(output->getSequenceNum() == sequence++);
        checkManipCrop(output->getCvFrame(), referenceManipCrop(image, rect, pipeline.getDefaultDevice()->getPlatform()));
    }
}

// A 1080p row needs several warp rectangles on RVC2, and each configuration change rebuilds them.
TEST_CASE("ImageManip NV12 crops and resizes of a large frame match OpenCV", "[imagemanip][crop][opencv]") {
    struct Case {
        cv::Rect crop;
        cv::Size output;
    };
    const std::vector<Case> cases = {
        {{200, 100, 1600, 900}, {1600, 900}}, {{0, 0, 1920, 1080}, {1280, 720}}, {{320, 180, 1280, 720}, {1920, 1080}}, {{64, 500, 800, 450}, {800, 450}}};
    auto input = std::make_shared<dai::ImgFrame>();
    cv::Mat image(14, 24, CV_8UC3);
    cv::RNG(529).fill(image, cv::RNG::UNIFORM, 0, 256);
    cv::resize(image, image, {1920, 1080}, 0, 0, cv::INTER_CUBIC);
    input->setCvFrame(image, dai::ImgFrame::Type::NV12);
    const auto inputPlanes = fractionalCropPlanes(*input);

    dai::Pipeline pipeline;
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setMaxOutputFrameSize(1920 * 1080 * 2);
    manip->inputConfig.setWaitForMessage(true);
    auto inputQueue = manip->inputImage.createInputQueue();
    auto configQueue = manip->inputConfig.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();
    pipeline.start();
    // RVC2 maps the last output pixel to the end of the crop, RVC4 the end of the last output pixel.
    const double lastPixel = pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2 ? 1.0 : 0.0;

    for(const auto& [crop, size] : cases) {
        CAPTURE(crop, size);
        auto config = std::make_shared<dai::ImageManipConfig>();
        config->addCrop(crop.x, crop.y, crop.width, crop.height);
        config->setOutputSize(size.width, size.height, dai::ImageManipConfig::ResizeMode::STRETCH);
        config->setFrameType(dai::ImgFrame::Type::NV12);
        configQueue->send(config);
        inputQueue->send(input);
        const auto output = nextFrame(*outputQueue);
        REQUIRE(output->getType() == dai::ImgFrame::Type::NV12);
        REQUIRE(output->getWidth() == size.width);
        REQUIRE(output->getHeight() == size.height);
        const auto outputPlanes = fractionalCropPlanes(*output);
        for(size_t plane = 0; plane < outputPlanes.size(); ++plane) {
            CAPTURE(plane);
            const double subsampling = plane == 0 ? 1.0 : 2.0;
            const cv::Size planeSize = outputPlanes[plane].size();
            const cv::Matx23d outputToInput(crop.width / subsampling / (planeSize.width - lastPixel),
                                            0,
                                            crop.x / subsampling,
                                            0,
                                            crop.height / subsampling / (planeSize.height - lastPixel),
                                            crop.y / subsampling);
            cv::Mat expected;
            cv::warpAffine(inputPlanes[plane], expected, outputToInput, planeSize, cv::INTER_LINEAR | cv::WARP_INVERSE_MAP, cv::BORDER_REPLICATE);
            checkManipCrop(outputPlanes[plane], expected);
        }
    }
}

TEST_CASE("ImageManip resizes keep their exact pixel values on RVC4", "[imagemanip][resize][rvc4]") {
    const auto deviceInfo = availableDevice();
    if(deviceInfo.platform != X_LINK_RVC4) SKIP("The checksums are those of the RVC4 firmware");
    dai::Pipeline pipeline(std::make_shared<dai::Device>(deviceInfo));

    struct Case {
        cv::Size input, output;
        std::array<uint32_t, 2> checksums;
    };
    // The checksums come from cv::resize of OpenCV 4.11.0
    const std::vector<Case> cases = {
        {{1280, 720}, {1280, 730}, {0x5b5218fa, 0x5e2ee5b4}},
        {{640, 400}, {900, 800}, {0x8e38023f, 0x10e2888e}},
        {{1280, 720}, {854, 480}, {0x3af687d8, 0x2a87b85f}},
        {{640, 400}, {320, 200}, {0x19b4e7be, 0x3dae3980}},
        {{640, 400}, {250, 250}, {0x2b663e1f, 0xb0eda37b}},
        {{640, 400}, {60, 40}, {0xa02e065b, 0x6dff5ad8}},
    };
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setBackend(dai::ImageManipProperties::Backend::CPU);
    manip->setMaxOutputFrameSize(1280 * 730 * 2);
    manip->inputConfig.setWaitForMessage(true);
    auto inputQueue = manip->inputImage.createInputQueue();
    auto configQueue = manip->inputConfig.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();
    pipeline.start();

    cv::RNG rng(7061);
    for(const auto& [inputSize, outputSize, checksums] : cases) {
        CAPTURE(inputSize, outputSize);
        cv::Mat image(inputSize.height * 3 / 2, inputSize.width, CV_8UC1);
        rng.fill(image, cv::RNG::UNIFORM, 0, 256);
        auto input = std::make_shared<dai::ImgFrame>();
        input->setType(dai::ImgFrame::Type::NV12);
        input->setSize(inputSize.width, inputSize.height);
        input->setData(std::vector<uint8_t>(image.datastart, image.dataend));
        auto config = std::make_shared<dai::ImageManipConfig>();
        config->setOutputSize(outputSize.width, outputSize.height, dai::ImageManipConfig::ResizeMode::STRETCH);
        configQueue->send(config);
        inputQueue->send(input);
        const auto output = nextFrame(*outputQueue);
        REQUIRE(output->getWidth() == static_cast<unsigned>(outputSize.width));
        REQUIRE(output->getHeight() == static_cast<unsigned>(outputSize.height));
        const auto planes = fractionalCropPlanes(*output);
        for(size_t plane = 0; plane < planes.size(); ++plane) {
            CAPTURE(plane);
            uint32_t checksum = 2166136261u;
            const cv::Mat values = planes[plane].clone();
            std::for_each(values.datastart, values.dataend, [&](uint8_t value) { checksum = (checksum ^ value) * 16777619u; });
            CHECK(checksum == checksums[plane]);
        }
    }
    pipeline.stop();
}

TEST_CASE("ImageManip resizes of a fractional source area follow the transformation on RVC4", "[imagemanip][resize][rvc4]") {
    const auto deviceInfo = availableDevice();
    if(deviceInfo.platform != X_LINK_RVC4) SKIP("Checks the CPU resize of the RVC4 firmware");
    dai::Pipeline pipeline(std::make_shared<dai::Device>(deviceInfo));
    const auto wave = [](double x, double y) { return 128 + 60 * std::sin(x / 10) + 60 * std::sin(y / 10); };
    const auto picture = [&](int width, int height, int step) {
        cv::Mat1b out(height, width);
        for(int y = 0; y < height; ++y)
            for(int x = 0; x < width; ++x) out(y, x) = cv::saturate_cast<uint8_t>(wave(step * (x + 0.5), step * (y + 0.5)));
        return out;
    };
    const cv::Mat1b luma = picture(1280, 800, 1), chroma = picture(640, 400, 2);
    cv::Mat uv;
    cv::merge(std::vector<cv::Mat>{chroma, chroma}, uv);
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setBackend(GENERATE(dai::ImageManipProperties::Backend::CPU, dai::ImageManipProperties::Backend::GPU));
    manip->inputConfig.setWaitForMessage(true);
    auto inputQueue = manip->inputImage.createInputQueue();
    auto configQueue = manip->inputConfig.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();
    pipeline.start();
    for(const auto type : {dai::ImgFrame::Type::GRAY8, dai::ImgFrame::Type::NV12}) {
        auto input = std::make_shared<dai::ImgFrame>();
        std::vector<uint8_t> data(luma.datastart, luma.dataend);
        if(type == dai::ImgFrame::Type::NV12) data.insert(data.end(), uv.datastart, uv.dataend);
        input->setType(type).setSize(1280, 800).setData(data);
        for(const auto& [crop, size, mode] : {std::tuple{cv::Rect(), cv::Size(640, 480), dai::ImageManipConfig::ResizeMode::CENTER_CROP},
                                              std::tuple{cv::Rect(), cv::Size(853, 533), dai::ImageManipConfig::ResizeMode::STRETCH},
                                              std::tuple{cv::Rect(101, 51, 641, 401), cv::Size(320, 200), dai::ImageManipConfig::ResizeMode::STRETCH},
                                              std::tuple{cv::Rect(), cv::Size(384, 384), dai::ImageManipConfig::ResizeMode::LETTERBOX}}) {
            CAPTURE(static_cast<int>(type), crop, size);
            auto config = std::make_shared<dai::ImageManipConfig>();
            if(!crop.empty()) config->addCrop(crop.x, crop.y, crop.width, crop.height);
            config->setOutputSize(size.width, size.height, mode);
            configQueue->send(config);
            inputQueue->send(input);
            const auto output = nextFrame(*outputQueue);
            const auto m = output->getTransformation().getMatrix();
            auto planes = fractionalCropPlanes(*output);
            if(planes.size() > 1) cv::extractChannel(planes[1], planes[1], 0);
            for(size_t plane = 0; plane < planes.size(); ++plane) {
                double worst = 0;
                for(int y = 0; y < planes[plane].rows; ++y)
                    for(int x = 0; x < planes[plane].cols; ++x) {
                        const double u = ((plane + 1) * (x + 0.5) - m[0][2]) / m[0][0], v = ((plane + 1) * (y + 0.5) - m[1][2]) / m[1][1];
                        const double value = planes[plane].at<uint8_t>(y, x);
                        if(u >= 0 && u < 1280 && v >= 0 && v < 800)
                            worst = std::max(worst, std::abs(value - wave(u, v)));
                        else if(type == dai::ImgFrame::Type::GRAY8)
                            worst = std::max(worst, value);
                    }
                CHECK(worst < 2.5);
            }
        }
    }
}

TEST_CASE("ImageManip rotations of BGR frames keep their exact pixel values on RVC4", "[imagemanip][rotate][rvc4]") {
    const auto deviceInfo = availableDevice();
    if(deviceInfo.platform != X_LINK_RVC4) SKIP("The checksums are those of the RVC4 firmware");
    dai::Pipeline pipeline(std::make_shared<dai::Device>(deviceInfo));

    struct Case {
        cv::Size input, output;
        float degrees;
        uint32_t checksum;
    };
    // The checksums are the output of the RVC4 firmware
    const std::vector<Case> cases = {
        {{1280, 800}, {1280, 800}, 10.f, 0xfb2c3ac6},
        {{641, 479}, {333, 250}, -37.f, 0xc37c920f},
        {{640, 400}, {320, 48}, 180.f, 0x6d1debef},
    };
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setBackend(dai::ImageManipProperties::Backend::CPU);
    manip->setMaxOutputFrameSize(1280 * 800 * 3);
    manip->inputConfig.setWaitForMessage(true);
    auto inputQueue = manip->inputImage.createInputQueue();
    auto configQueue = manip->inputConfig.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();
    pipeline.start();

    for(const auto& [inputSize, outputSize, degrees, expected] : cases) {
        CAPTURE(inputSize, outputSize, degrees);
        cv::RNG rng(2669);
        cv::Mat image(inputSize, CV_8UC3);
        rng.fill(image, cv::RNG::UNIFORM, 0, 256);
        auto input = std::make_shared<dai::ImgFrame>();
        input->setType(dai::ImgFrame::Type::BGR888i);
        input->setSize(inputSize.width, inputSize.height);
        input->setData(std::vector<uint8_t>(image.datastart, image.dataend));
        auto config = std::make_shared<dai::ImageManipConfig>();
        config->addRotateDeg(degrees);
        config->setOutputSize(outputSize.width, outputSize.height);
        config->setBackgroundColor(200, 30, 90);
        configQueue->send(config);
        inputQueue->send(input);
        const cv::Mat output = nextFrame(*outputQueue)->getFrame(true);
        REQUIRE(output.size() == outputSize);
        REQUIRE(output.type() == CV_8UC3);
        uint32_t checksum = 2166136261u;
        std::for_each(output.datastart, output.dataend, [&](uint8_t value) { checksum = (checksum ^ value) * 16777619u; });
        CHECK(checksum == expected);
    }
    pipeline.stop();
}

TEST_CASE("ImageManip rotates by right angles and flips as exact copies on RVC4", "[imagemanip][rotate][rvc4]") {
    const auto deviceInfo = availableDevice();
    if(deviceInfo.platform != X_LINK_RVC4) SKIP("RVC4 warp positions");
    const auto backend = GENERATE(dai::ImageManipProperties::Backend::CPU, dai::ImageManipProperties::Backend::GPU);
    const auto type = GENERATE(dai::ImgFrame::Type::GRAY8, dai::ImgFrame::Type::BGR888i, dai::ImgFrame::Type::NV12);
    CAPTURE(backend, type);
    dai::Pipeline pipeline(std::make_shared<dai::Device>(deviceInfo));
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setBackend(backend);
    manip->setMaxOutputFrameSize(640 * 400 * 3);
    manip->inputConfig.setWaitForMessage(true);
    auto inputQueue = manip->inputImage.createInputQueue();
    auto configQueue = manip->inputConfig.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();
    auto input = std::make_shared<dai::ImgFrame>();
    input->setCvFrame(createCropTestImage(640, 400), type);
    const auto sourcePlanes = fractionalCropPlanes(*input);
    pipeline.start();

    const std::vector<std::pair<float, int>> cases = {
        {90.f, cv::ROTATE_90_CLOCKWISE}, {180.f, cv::ROTATE_180}, {270.f, cv::ROTATE_90_COUNTERCLOCKWISE}, {0.f, 1}, {0.f, 0}};
    for(const auto& [degrees, code] : cases) {
        CAPTURE(degrees, code);
        auto config = std::make_shared<dai::ImageManipConfig>();
        if(degrees != 0.f)
            config->addRotateDeg(degrees);
        else if(code == 1)
            config->addFlipHorizontal();
        else
            config->addFlipVertical();
        configQueue->send(config);
        inputQueue->send(input);
        auto output = nextFrame(*outputQueue);
        const auto outputPlanes = fractionalCropPlanes(*output);
        REQUIRE(outputPlanes.size() == sourcePlanes.size());
        for(size_t plane = 0; plane < sourcePlanes.size(); ++plane) {
            CAPTURE(plane);
            cv::Mat expected;
            if(degrees != 0.f)
                cv::rotate(sourcePlanes[plane], expected, code);
            else
                cv::flip(sourcePlanes[plane], expected, code);
            REQUIRE(outputPlanes[plane].size() == expected.size());
            CHECK(cv::norm(outputPlanes[plane], expected, cv::NORM_INF) == 0);
        }
    }
}

TEST_CASE("ImageManip four point transform keeps the color of NV12 with its brightness on RVC4", "[imagemanip][rvc4]") {
    const auto deviceInfo = availableDevice();
    if(deviceInfo.platform != X_LINK_RVC4) SKIP("RVC4 warp positions");
    dai::Pipeline pipeline(std::make_shared<dai::Device>(deviceInfo));
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setBackend(GENERATE(dai::ImageManipProperties::Backend::CPU, dai::ImageManipProperties::Backend::GPU));
    manip->initialConfig->addTransformFourPoints({dai::Point2f(20, 10), dai::Point2f(80, 24), dai::Point2f(70, 84), dai::Point2f(12, 60)},
                                                 {dai::Point2f(0, 0), dai::Point2f(64, 0), dai::Point2f(64, 64), dai::Point2f(0, 64)});
    manip->initialConfig->setOutputSize(64, 64);
    auto inputQueue = manip->inputImage.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();
    pipeline.start();

    std::vector<uint8_t> data;
    for(int y = 0; y < 144; ++y) {
        for(int x = 0; x < 96; ++x) data.push_back(static_cast<uint8_t>(y < 96 ? x + y + 20 : 2 * (x / 2 + y - 96) + 21));
    }
    auto input = std::make_shared<dai::ImgFrame>();
    input->setType(dai::ImgFrame::Type::NV12).setSize(96, 96).setData(data);
    inputQueue->send(input);
    const auto output = nextFrame(*outputQueue);
    const auto planes = fractionalCropPlanes(*output);
    cv::Mat brightness;
    cv::Mat color;
    planes[0].convertTo(brightness, CV_32F);
    cv::resize(brightness, brightness, planes[1].size(), 0, 0, cv::INTER_AREA);
    cv::extractChannel(planes[1], color, 0);
    color.convertTo(color, CV_32F);
    const cv::Rect inside(1, 1, 30, 30);
    CHECK(cv::norm(brightness(inside), color(inside), cv::NORM_INF) < 1.5);
}

TEST_CASE("ImageManip rotated crops retain boundary pixels", "[imagemanip][crop-boundary][rvc4]") {
    const auto deviceInfo = availableDevice();
    if(deviceInfo.platform != X_LINK_RVC4) SKIP("RVC4 warp source-boundary regression");
    const bool normalizedCoords = GENERATE(false, true);
    const auto type = GENERATE(dai::ImgFrame::Type::GRAY8, dai::ImgFrame::Type::BGR888i, dai::ImgFrame::Type::NV12);
    CAPTURE(normalizedCoords, type);
    constexpr int inputWidth = 512, inputHeight = 320;
    const std::array<cv::RotatedRect, 5> rectangles = {{{{256, 160}, {64, 64}, 0},
                                                        {{256.25f, 160.75f}, {64.5f, 48.5f}, 0},
                                                        {{32, 32}, {64, 64}, 0},
                                                        {{480, 288}, {64, 64}, 0},
                                                        {{479.75f, 295.75f}, {64.5f, 48.5f}, 0}}};
    dai::Pipeline pipeline(std::make_shared<dai::Device>(deviceInfo));
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setBackend(dai::ImageManipProperties::Backend::CPU);
    manip->setMaxOutputFrameSize(inputWidth * inputHeight * 3);
    manip->inputConfig.setWaitForMessage(true);
    auto inputQueue = manip->inputImage.createInputQueue();
    auto configQueue = manip->inputConfig.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();
    auto input = std::make_shared<dai::ImgFrame>();
    input->setCvFrame(createCropTestImage(inputWidth, inputHeight), type);
    const auto sourcePlanes = fractionalCropPlanes(*input);
    pipeline.start();

    for(auto rectangle : rectangles) {
        for(const float angle : {-180.f, -90.f, 0.f, 15.f, 90.f, 180.f}) {
            rectangle.angle = angle;
            CAPTURE(rectangle.center.x, rectangle.center.y, rectangle.size.width, rectangle.size.height, angle);
            auto config = std::make_shared<dai::ImageManipConfig>();
            auto crop = dai::RotatedRect(dai::Point2f(rectangle.center.x, rectangle.center.y), dai::Size2f(rectangle.size.width, rectangle.size.height), angle);
            if(normalizedCoords) crop = crop.normalize(inputWidth, inputHeight);
            config->addCropRotatedRect(crop, normalizedCoords);
            config->setFrameType(type);
            configQueue->send(config);
            inputQueue->send(input);
            auto output = nextFrame(*outputQueue);
            REQUIRE(output->getWidth() == static_cast<int>(rectangle.size.width));
            REQUIRE(output->getHeight() == static_cast<int>(rectangle.size.height));
            REQUIRE(output->getType() == type);
            const auto outputPlanes = fractionalCropPlanes(*output);
            REQUIRE(outputPlanes.size() == sourcePlanes.size());
            for(std::size_t plane = 0; plane < sourcePlanes.size(); ++plane) {
                CAPTURE(plane);
                const float subsampling = plane == 0 ? 1.f : 2.f;
                auto transform = cv::getRotationMatrix2D(rectangle.center, angle, 1.0);
                transform.at<double>(0, 2) = (transform.at<double>(0, 2) + rectangle.size.width / 2.0 - rectangle.center.x) / subsampling;
                transform.at<double>(1, 2) = (transform.at<double>(1, 2) + rectangle.size.height / 2.0 - rectangle.center.y) / subsampling;
                atPixelCenters(transform);
                const auto background = type == dai::ImgFrame::Type::NV12 ? (plane == 0 ? cv::Scalar(16) : cv::Scalar(128, 128)) : cv::Scalar();
                const cv::Mat expected = exactWarpAffine(sourcePlanes[plane], transform, outputPlanes[plane].size(), background);
                cv::Mat actual;
                outputPlanes[plane].convertTo(actual, CV_64F);
                CHECK(cv::norm(actual, expected, cv::NORM_INF) <= 1.0);
            }
        }
    }
}

TEST_CASE("ImageManip fractional crops at unit scale preserve pixels", "[imagemanip][fractional-crop][rvc4]") {
    const auto deviceInfo = availableDevice();
    if(deviceInfo.platform != X_LINK_RVC4) SKIP("RVC4 crop fast-path regression");
    dai::Pipeline pipeline(std::make_shared<dai::Device>(deviceInfo));

    constexpr int inputWidth = 512, inputHeight = 288;
    constexpr int outputWidth = 128, outputHeight = 256;
    using ResizeMode = dai::ImageManipConfig::ResizeMode;
    struct CropCase {
        float x, y, width, height;
        ResizeMode mode;
    };
    const std::array<CropCase, 12> cases = {{{74.f, 26.f, 128.f, 256.f, ResizeMode::STRETCH},
                                             {73.9375f, 26.75f, 128.f, 256.f, ResizeMode::STRETCH},
                                             {73.9375f, 26.75f, 128.f, 256.f, ResizeMode::CENTER_CROP},
                                             {74.f, 27.f, 128.f, 257.f, ResizeMode::CENTER_CROP},
                                             {74.f, 26.f, 128.f, 258.f, ResizeMode::CENTER_CROP},
                                             {75.f, 27.f, 128.f, 256.f, ResizeMode::STRETCH},
                                             {74.f, 26.f, 129.5f, 256.f, ResizeMode::CENTER_CROP},
                                             {73.9375f, 26.75f, 129.5f, 256.f, ResizeMode::CENTER_CROP},
                                             {74.f, 26.f, 128.f, 257.5f, ResizeMode::CENTER_CROP},
                                             {73.9375f, 26.75f, 128.f, 257.5f, ResizeMode::CENTER_CROP},
                                             {74.f, 26.f, 129.5f, 257.5f, ResizeMode::NONE},
                                             {73.9375f, 26.75f, 129.5f, 257.5f, ResizeMode::NONE}}};
    const std::array<dai::ImgFrame::Type, 3> types = {dai::ImgFrame::Type::BGR888i, dai::ImgFrame::Type::GRAY8, dai::ImgFrame::Type::NV12};

    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setBackend(dai::ImageManipProperties::Backend::CPU);
    manip->setMaxOutputFrameSize(outputWidth * outputHeight * 3);
    manip->inputConfig.setWaitForMessage(true);
    auto inputQueue = manip->inputImage.createInputQueue();
    auto configQueue = manip->inputConfig.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();
    pipeline.start();

    cv::RNG rng(7061);
    int sequence = 0;
    for(int iteration = 0; iteration < 3; ++iteration) {
        for(const auto type : types) {
            cv::Mat image(inputHeight, inputWidth, type == dai::ImgFrame::Type::GRAY8 ? CV_8UC1 : CV_8UC3);
            rng.fill(image, cv::RNG::UNIFORM, 0, 256);
            for(const auto& crop : cases) {
                CAPTURE(iteration, type, crop.x, crop.y, crop.width, crop.height, crop.mode);
                auto input = std::make_shared<dai::ImgFrame>();
                input->setCvFrame(image, type);
                input->setSequenceNum(sequence);
                auto config = std::make_shared<dai::ImageManipConfig>();
                config->addCropRotatedRect(
                    dai::RotatedRect(dai::Point2f(crop.x + crop.width / 2.f, crop.y + crop.height / 2.f), dai::Size2f(crop.width, crop.height), 0), false);
                config->setOutputSize(outputWidth, outputHeight, crop.mode);
                config->setFrameType(type);
                configQueue->send(config);
                inputQueue->send(input);

                auto output = nextFrame(*outputQueue);
                REQUIRE(output->getWidth() == outputWidth);
                REQUIRE(output->getHeight() == outputHeight);
                REQUIRE(output->getType() == type);
                REQUIRE(output->getSequenceNum() == sequence++);

                const auto sourcePlanes = fractionalCropPlanes(*input);
                const auto outputPlanes = fractionalCropPlanes(*output);
                REQUIRE(sourcePlanes.size() == outputPlanes.size());
                for(std::size_t plane = 0; plane < sourcePlanes.size(); ++plane) {
                    CAPTURE(plane);
                    const float ssF = plane == 0 ? 1.f : 2.f;
                    const cv::Matx23f transform(1,
                                                0,
                                                -(crop.x + (std::floor(crop.width) - outputWidth) / 2.f) / ssF,
                                                0,
                                                1,
                                                -(crop.y + (std::floor(crop.height) - outputHeight) / 2.f) / ssF);
                    cv::Mat expected;
                    cv::warpAffine(sourcePlanes[plane], expected, transform, outputPlanes[plane].size(), cv::INTER_LINEAR);
                    REQUIRE(cv::norm(outputPlanes[plane], expected, cv::NORM_INF) <= 1.0);
                }
            }
        }
    }
}

void testManipBasic() {
    dai::Pipeline p;
    auto cam = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
    auto manip = p.create<dai::node::ImageManip>();
    cam->requestFullResolutionOutput()->link(manip->inputImage);
    manip->initialConfig->addCrop(100, 200, 400, 400);
    manip->initialConfig->setFrameType(dai::ImgFrame::Type::NV12);

    auto manipQueue = manip->out.createOutputQueue();
    p.start();

    for(int i = 0; i < 10; i++) {
        CAPTURE(i);
        auto inFrame = nextFrame(*manipQueue);
        REQUIRE(inFrame->getWidth() == 400);
        REQUIRE(inFrame->getHeight() == 400);
        REQUIRE(inFrame->getType() == dai::ImgFrame::Type::NV12);
    }
}

void testManipDynamic(bool reuiseImage) {
    dai::Pipeline p;
    auto cam = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
    auto manip = p.create<dai::node::ImageManip>();
    cam->requestFullResolutionOutput()->link(manip->inputImage);
    auto manipQueue = manip->out.createOutputQueue();
    manip->inputConfig.setReusePreviousMessage(false);
    auto configQueue = manip->inputConfig.createInputQueue();
    p.start();
    int cropX = 100;
    int cropY = 200;
    int cropW = 400;
    int cropH = 400;
    for(int i = 0; i < 10; i++) {
        cropX = cropX + 10;
        cropY = cropY + 10;
        cropW = cropW + 10;
        cropH = cropH + 10;
        auto manipConfig = std::make_shared<dai::ImageManipConfig>();
        manipConfig->addCrop(cropX, cropY, cropW, cropH);
        manipConfig->setFrameType(dai::ImgFrame::Type::NV12);
        manipConfig->setReusePreviousImage(reuiseImage);
        configQueue->send(manipConfig);
        CAPTURE(i);
        auto inFrame = nextFrame(*manipQueue);
        REQUIRE(inFrame->getType() == dai::ImgFrame::Type::NV12);
        REQUIRE(inFrame->getWidth() == cropW);
        REQUIRE(inFrame->getHeight() == cropH);
    }
}

TEST_CASE("ImageManip colormap on a non-square GRAY8 frame matches OpenCV", "[imagemanip][colormap][rvc4]") {
    const auto deviceInfo = availableDevice();
    if(deviceInfo.platform != X_LINK_RVC4) SKIP("RVC4 runs the shared colormap implementation");
    const auto backend = GENERATE(dai::ImageManipProperties::Backend::CPU, dai::ImageManipProperties::Backend::AUTO);
    const auto colormap = GENERATE(dai::Colormap::JET, dai::Colormap::TURBO);
    CAPTURE(backend, colormap);
    constexpr int width = 640, height = 400;
    dai::Pipeline pipeline(std::make_shared<dai::Device>(deviceInfo));
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setBackend(backend);
    manip->initialConfig->setColormap(colormap);
    auto inputQueue = manip->inputImage.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();
    pipeline.start();

    cv::Mat gray(height, width, CV_8UC1);
    cv::RNG rng(7061);
    rng.fill(gray, cv::RNG::UNIFORM, 0, 256);
    cv::Mat expected;
    cv::applyColorMap(gray, expected, colormap == dai::Colormap::TURBO ? cv::COLORMAP_TURBO : cv::COLORMAP_JET);
    for(int i = 0; i < 3; ++i) {
        CAPTURE(i);
        auto input = std::make_shared<dai::ImgFrame>();
        input->setCvFrame(gray, dai::ImgFrame::Type::GRAY8);
        input->setSequenceNum(i);
        inputQueue->send(input);
        auto output = nextFrame(*outputQueue);
        REQUIRE(output->getType() == dai::ImgFrame::Type::RGB888i);
        REQUIRE(output->getWidth() == width);
        REQUIRE(output->getHeight() == height);
        REQUIRE(cv::norm(output->getCvFrame(), expected, cv::NORM_INF) == 0);
    }
}

TEST_CASE("Sync node runs on device") {
    testManipBasic();
}

TEST_CASE("Dynamic config sync node runs on device, reuse") {
    testManipDynamic(true);
}

TEST_CASE("Dynamic config sync node runs on device, no reuse") {
    testManipDynamic(false);
}

TEST_CASE("Test ImageManip with u16 frames") {
    using namespace std;
    using namespace std::chrono;
    using namespace std::chrono_literals;

    constexpr int inputWidth = 640, inputHeight = 480;
    constexpr int outputWidth = 320, outputHeight = 320;
    constexpr size_t N = 20;

    dai::Pipeline p;
    auto manip = p.create<dai::node::ImageManip>();
    manip->initialConfig->setOutputSize(outputWidth, outputHeight);

    auto inputQueue = manip->inputImage.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();

    p.start();

    for(size_t i = 0; i < N; ++i) {
        auto inFrame = std::make_shared<dai::ImgFrame>();
        std::vector<uint8_t> data(static_cast<size_t>(inputWidth) * inputHeight * 2);
        for(int y = 0; y < inputHeight; ++y) {
            for(int x = 0; x < inputWidth; ++x) {
                const auto value = static_cast<uint16_t>(40 * x + 30 * y + static_cast<int>(i));
                const size_t at = 2 * (static_cast<size_t>(y) * inputWidth + static_cast<size_t>(x));
                data[at] = static_cast<uint8_t>(value & 0xFF);
                data[at + 1] = static_cast<uint8_t>(value >> 8);
            }
        }
        inFrame->setData(data);
        inFrame->setWidth(inputWidth);
        inFrame->setHeight(inputHeight);
        inFrame->setStride(inputWidth * 2);
        inFrame->setType(dai::ImgFrame::Type::RAW16);

        inputQueue->send(inFrame);

        CAPTURE(i);
        auto outFrame = nextFrame(*outputQueue);

        REQUIRE(outFrame->getWidth() == outputWidth);
        REQUIRE(outFrame->getHeight() == outputHeight);
        REQUIRE(outFrame->getType() == dai::ImgFrame::Type::RAW16);
        const auto out = outFrame->getData();
        int wrong = 0;
        for(int y = 0; y < outputHeight; ++y) {
            for(int x = 0; x < outputWidth; ++x) {
                const size_t at = outFrame->fb.p1Offset + y * outFrame->getStride() + 2 * x;
                const int value = out[at] | (out[at + 1] << 8);
                wrong += value != 40 * (x + (inputWidth - outputWidth) / 2) + 30 * (y + (inputHeight - outputHeight) / 2) + static_cast<int>(i);
            }
        }
        CHECK(wrong == 0);
    }
}

TEST_CASE("ImageManip resets the operations of the previous configuration", "[imagemanip][reset-state][rvc4]") {
    const auto deviceInfo = availableDevice();
    if(deviceInfo.platform != X_LINK_RVC4) SKIP("RVC4 runs the shared ImageManip implementation");
    dai::Pipeline pipeline(std::make_shared<dai::Device>(deviceInfo));

    constexpr int inputWidth = 64, inputHeight = 48;
    const cv::Rect cropRect(8, 4, 32, 24);
    cv::Mat image(inputHeight, inputWidth, CV_8UC3);
    cv::RNG(7061).fill(image, cv::RNG::UNIFORM, 0, 256);

    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setMaxOutputFrameSize(inputWidth * inputHeight * 3);
    manip->inputConfig.setWaitForMessage(true);
    auto inputQueue = manip->inputImage.createInputQueue();
    auto configQueue = manip->inputConfig.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();
    pipeline.start();

    auto undistort = std::make_shared<dai::ImageManipConfig>();
    undistort->setUndistort(true);
    auto crop = std::make_shared<dai::ImageManipConfig>();
    crop->addCrop(cropRect.x, cropRect.y, cropRect.width, cropRect.height);
    auto convert = std::make_shared<dai::ImageManipConfig>();
    convert->setFrameType(dai::ImgFrame::Type::RGB888i);
    auto passthrough = std::make_shared<dai::ImageManipConfig>();

    int sequence = 0;
    auto process = [&](const std::shared_ptr<dai::ImageManipConfig>& config) {
        auto input = std::make_shared<dai::ImgFrame>();
        input->setCvFrame(image, dai::ImgFrame::Type::BGR888i);
        input->transformation = dai::ImgTransformation(
            inputWidth, inputHeight, {{{50, 0, 32}, {0, 50, 24}, {0, 0, 1}}}, dai::CameraModel::Perspective, std::vector<float>{-0.2F, 0.05F, 0, 0, 0});
        input->setSequenceNum(sequence);
        configQueue->send(config);
        inputQueue->send(input);
        auto output = nextFrame(*outputQueue);
        REQUIRE(output->getSequenceNum() == sequence++);
        return output;
    };

    for(int round = 0; round < 2; ++round) {
        CAPTURE(round);
        process(undistort);
        auto cropped = process(crop);
        REQUIRE(cropped->getType() == dai::ImgFrame::Type::BGR888i);
        REQUIRE(cropped->getWidth() == cropRect.width);
        REQUIRE(cropped->getHeight() == cropRect.height);
        CHECK(cv::norm(cropped->getCvFrame(), image(cropRect), cv::NORM_INF) <= 1.0);

        auto converted = process(convert);
        REQUIRE(converted->getType() == dai::ImgFrame::Type::RGB888i);
        REQUIRE(converted->getWidth() == inputWidth);
        REQUIRE(converted->getHeight() == inputHeight);
        CHECK(cv::norm(converted->getCvFrame(), image, cv::NORM_INF) == 0.0);
        CHECK(converted->transformation.getSrcCrops().empty());

        auto passed = process(passthrough);
        REQUIRE(passed->getType() == dai::ImgFrame::Type::BGR888i);
        REQUIRE(passed->getWidth() == inputWidth);
        REQUIRE(passed->getHeight() == inputHeight);
        CHECK(cv::norm(passed->getCvFrame(), image, cv::NORM_INF) == 0.0);
        CHECK(passed->transformation.getSrcCrops().empty());
    }
    pipeline.stop();
}

TEST_CASE("ImageManip undistorts a rotated crop after a full-size undistort", "[imagemanip][undistort][reset-state]") {
    const auto backend = GENERATE(dai::ImageManipProperties::Backend::CPU, dai::ImageManipProperties::Backend::GPU);
    CAPTURE(backend);

    constexpr int inputWidth = 1920, inputHeight = 1080;
    constexpr int cropWidth = 1280, cropHeight = 720;
    cv::Mat image(14, 24, CV_8UC3);
    cv::RNG(7061).fill(image, cv::RNG::UNIFORM, 0, 256);
    cv::resize(image, image, {inputWidth, inputHeight}, 0, 0, cv::INTER_CUBIC);
    const auto createInput = [&](const std::vector<float>& distortion) {
        auto input = std::make_shared<dai::ImgFrame>();
        input->setCvFrame(image, dai::ImgFrame::Type::NV12);
        input->setTransformation(
            dai::ImgTransformation(inputWidth, inputHeight, {{{1500, 0, 960}, {0, 1500, 540}, {0, 0, 1}}}, dai::CameraModel::Perspective, distortion));
        return input;
    };
    const auto distorted = createInput({-0.2f, 0.05f, 0.001f, -0.001f, 0.0f});
    const auto undistorted = createInput({});

    auto fullSize = std::make_shared<dai::ImageManipConfig>();
    fullSize->setUndistort(true);
    auto rotatedCrop = std::make_shared<dai::ImageManipConfig>();
    rotatedCrop->addRotateDeg(7);
    rotatedCrop->addCrop(100, 60, cropWidth, cropHeight);
    rotatedCrop->setUndistort(true);

    dai::Pipeline pipeline;
    struct Manip {
        std::shared_ptr<dai::InputQueue> input, config;
        std::shared_ptr<dai::MessageQueue> output;
    };
    auto createManip = [&]() {
        auto manip = pipeline.create<dai::node::ImageManip>();
        manip->setBackend(backend);
        manip->setMaxOutputFrameSize(inputWidth * inputHeight * 2);
        manip->inputConfig.setWaitForMessage(true);
        return Manip{manip->inputImage.createInputQueue(), manip->inputConfig.createInputQueue(), manip->out.createOutputQueue()};
    };
    auto process = [&](const Manip& manip, const std::shared_ptr<dai::ImgFrame>& input, const std::shared_ptr<dai::ImageManipConfig>& config) {
        manip.config->send(config);
        manip.input->send(input);
        auto output = nextFrame(*manip.output);
        REQUIRE(output->getType() == dai::ImgFrame::Type::NV12);
        REQUIRE(output->getWidth() == (config == fullSize ? inputWidth : cropWidth));
        REQUIRE(output->getHeight() == (config == fullSize ? inputHeight : cropHeight));
        return output;
    };
    auto difference = [](dai::ImgFrame& actual, dai::ImgFrame& expected) {
        const auto actualPlanes = fractionalCropPlanes(actual);
        const auto expectedPlanes = fractionalCropPlanes(expected);
        return std::max(cv::norm(actualPlanes[0], expectedPlanes[0], cv::NORM_INF), cv::norm(actualPlanes[1], expectedPlanes[1], cv::NORM_INF));
    };
    const auto freshFullSize = createManip();
    const auto freshRotatedCrop = createManip();
    const auto reused = createManip();
    pipeline.start();

    const auto expectedFullSize = process(freshFullSize, distorted, fullSize);
    const auto expectedRotatedCrop = process(freshRotatedCrop, distorted, rotatedCrop);
    CHECK(difference(*expectedFullSize, *distorted) > 16);

    for(int round = 0; round < 2; ++round) {
        CAPTURE(round);
        CHECK(difference(*process(reused, distorted, fullSize), *expectedFullSize) == 0.0);
        CHECK(difference(*process(reused, distorted, rotatedCrop), *expectedRotatedCrop) == 0.0);
    }
    CHECK(difference(*process(reused, undistorted, rotatedCrop), *expectedRotatedCrop) > 16);
    CHECK(difference(*process(reused, distorted, rotatedCrop), *expectedRotatedCrop) == 0.0);
}

TEST_CASE("ImageManip shrinks undistorted 12 MP frames without stopping", "[imagemanip][undistort][large-frame]") {
    constexpr int WIDTH = 4000, HEIGHT = 3000;
    const std::array<std::array<float, 3>, 3> intrinsics = {{{3224.119f, 0, 2039.355f}, {0, 3224.119f, 1502.675f}, {0, 0, 1}}};
    const std::vector<float> distortion = {7.599143f, -95.06205f, -0.000113223f, 0.00225378f, 296.84888f, 7.4053993f, -93.67534f, 292.96252f, 0, 0, 0, 0, 0, 0};

    dai::Pipeline pipeline;
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->inputConfig.setWaitForMessage(true);
    manip->setMaxOutputFrameSize(2048 * 1504);
    auto inputQueue = manip->inputImage.createInputQueue();
    auto configQueue = manip->inputConfig.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();
    pipeline.start();

    // Every frame has its own gray level: a frame that ImageManip gives up on is sent with old bytes in it
    int gray = 40;
    const auto check = [&](const std::shared_ptr<dai::ImageManipConfig>& config) {
        gray += 30;
        CAPTURE(gray);
        auto input = std::make_shared<dai::ImgFrame>();
        input->setCvFrame(cv::Mat(HEIGHT, WIDTH, CV_8UC1, cv::Scalar(gray)), dai::ImgFrame::Type::GRAY8);
        input->transformation = dai::ImgTransformation(WIDTH, HEIGHT, intrinsics, dai::CameraModel::Perspective, distortion);
        config->setUndistort(true);
        configQueue->send(config);
        inputQueue->send(input);
        const cv::Mat output = nextFrame(*outputQueue)->getFrame();
        const cv::Rect inside(output.cols / 8, output.rows / 8, output.cols * 3 / 4, output.rows * 3 / 4);
        CHECK(cv::countNonZero(output(inside) != gray) == 0);
    };

    for(const auto& size : {cv::Size(512, 512), cv::Size(1030, 526), cv::Size(826, 724)}) {
        auto shrink = std::make_shared<dai::ImageManipConfig>();
        shrink->setOutputSize(size.width, size.height, dai::ImageManipConfig::ResizeMode::STRETCH);
        check(shrink);
        auto crop = std::make_shared<dai::ImageManipConfig>();
        crop->addCrop(1000, 750, 2000, 1500);
        check(crop);
    }
}

TEST_CASE("ImageManip rebuild on cfg change") {
    dai::Pipeline p;
    auto cam = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
    auto camOut = cam->requestOutput({1280, 720});
    auto manip = p.create<dai::node::ImageManip>();
    manip->inputConfig.setWaitForMessage(true);

    auto camQueue = camOut->createOutputQueue(1, false);
    auto manipQueue = manip->out.createOutputQueue(1, false);
    auto ifQueue = manip->inputImage.createInputQueue();
    auto icQueue = manip->inputConfig.createInputQueue();
    p.start();
    for(const auto& [width, height] : {std::pair<int, int>{400, 200}, {200, 400}, {400, 200}}) {
        dai::ImageManipConfig cfg;
        cfg.setOutputSize(width, height);
        const auto input = nextFrame(*camQueue, "camera frame");
        ifQueue->send(input);
        icQueue->send(std::make_shared<dai::ImageManipConfig>(cfg));
        auto imgFrame = nextFrame(*manipQueue);
        CAPTURE(width, height);
        REQUIRE(imgFrame->getWidth() == static_cast<unsigned>(width));
        REQUIRE(imgFrame->getHeight() == static_cast<unsigned>(height));
        const auto luma = input->getData();
        const cv::Mat centerOfInput =
            cv::Mat(static_cast<int>(input->getHeight()), static_cast<int>(input->getWidth()), CV_8UC1, luma.data() + input->fb.p1Offset, input->getStride())(
                cv::Rect((static_cast<int>(input->getWidth()) - width) / 2, (static_cast<int>(input->getHeight()) - height) / 2, width, height));
        const auto outLuma = imgFrame->getData();
        const cv::Mat output(height, width, CV_8UC1, outLuma.data() + imgFrame->fb.p1Offset, imgFrame->getStride());
        const double meanDifference = cv::norm(output, centerOfInput, cv::NORM_L1) / static_cast<double>(output.total());
        CAPTURE(meanDifference);
        if(p.getDefaultDevice()->getPlatform() == dai::Platform::RVC4) {
            CHECK(cv::norm(output, centerOfInput, cv::NORM_INF) == 0);
        } else {
            CHECK(meanDifference < 0.5);
        }
    }
    p.stop();
}

TEST_CASE("Multiple image manips") {
    dai::Pipeline p;
    auto inputImg = cv::imread(LENNA_PATH);
    cv::resize(inputImg, inputImg, cv::Size(1024, 512));
    auto inputFrame = std::make_shared<dai::ImgFrame>();
    inputFrame->setCvFrame(inputImg, dai::ImgFrame::Type::NV12);

    uint32_t resizeWidth = 256;
    uint32_t resizeHeight = 256;
    int numNodes = 10;

    auto config = std::make_shared<dai::ImageManipConfig>();
    config->setOutputSize(resizeWidth, resizeHeight);

    std::vector<std::shared_ptr<dai::node::ImageManip>> manipNodes;
    std::vector<std::shared_ptr<dai::InputQueue>> manipQins;
    std::vector<std::shared_ptr<dai::MessageQueue>> manipQouts;

    for(int i = 0; i < numNodes; ++i) {
        auto manip = p.create<dai::node::ImageManip>();
        manip->setBackend(dai::ImageManipProperties::Backend::CPU);
        manip->setPerformanceMode(dai::ImageManipProperties::PerformanceMode::BALANCED);
        manip->setMaxOutputFrameSize(2097152);
        manip->initialConfig = config;
        auto manipQin = manip->inputImage.createInputQueue();
        auto manipQout = manip->out.createOutputQueue();

        manipNodes.push_back(manip);
        manipQins.push_back(manipQin);
        manipQouts.push_back(manipQout);
    }

    p.start();

    for(int i = 0; i < 100; i++) {
        for(int j = 0; j < numNodes; ++j) {
            manipQins[j]->send(inputFrame);
        }

        std::vector<std::shared_ptr<dai::ImgFrame>> frames;
        for(int j = 0; j < numNodes; ++j) {
            CAPTURE(i, j);
            auto frame = nextFrame(*manipQouts[j]);
            frames.push_back(frame);
            REQUIRE(frame->getWidth() == resizeWidth);
            REQUIRE(frame->getHeight() == resizeHeight);
        }
    }

    p.stop();
}

cv::Mat createFourPointTransformInputImage(int width, int height) {
    cv::Mat image(height, width, CV_8UC1);
    for(int y = 0; y < height; ++y) {
        for(int x = 0; x < width; ++x) {
            image.at<uint8_t>(y, x) = static_cast<uint8_t>((x * 3 + y * 5) % 256);
        }
    }

    cv::rectangle(image, cv::Rect(20, 20, 80, 60), cv::Scalar(255), cv::FILLED);
    cv::circle(image, cv::Point(width - 50, 50), 30, cv::Scalar(32), cv::FILLED);
    cv::line(image, cv::Point(0, height - 1), cv::Point(width - 1, 0), cv::Scalar(180), 3);
    cv::putText(image, "4PT", cv::Point(60, height - 30), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(90), 2);

    return image;
}

std::array<dai::Point2f, 4> normalizeFourPointCoords(const std::array<dai::Point2f, 4>& points, int width, int height) {
    std::array<dai::Point2f, 4> normalized = points;
    for(auto& point : normalized) {
        point.x /= static_cast<float>(width);
        point.y /= static_cast<float>(height);
    }
    return normalized;
}

void testManipFourPointTransform(bool normalizedCoords) {
    constexpr int width = 256;
    constexpr int height = 192;
    const std::array<dai::Point2f, 4> srcPoints = {
        dai::Point2f(40.0f, 30.0f), dai::Point2f(216.0f, 30.0f), dai::Point2f(216.0f, 162.0f), dai::Point2f(40.0f, 162.0f)};
    const std::array<dai::Point2f, 4> dstPoints = {
        dai::Point2f(0.0f, 0.0f), dai::Point2f(width, 0.0f), dai::Point2f(width, height), dai::Point2f(0.0f, height)};
    struct Marker {
        cv::Point source;
        cv::Point destination;
    };
    const std::array<Marker, 4> markers = {
        Marker{{62, 52}, {32, 32}},
        Marker{{194, 52}, {224, 32}},
        Marker{{62, 140}, {32, 160}},
        Marker{{194, 140}, {224, 160}},
    };

    cv::Mat inputImage = cv::Mat::zeros(height, width, CV_8UC1);
    for(const auto& marker : markers) {
        cv::circle(inputImage, marker.source, 8, cv::Scalar(255), cv::FILLED);
    }

    auto inputFrame = std::make_shared<dai::ImgFrame>();
    inputFrame->setCvFrame(inputImage, dai::ImgFrame::Type::GRAY8);

    dai::Pipeline p;
    auto manip = p.create<dai::node::ImageManip>();
    manip->inputConfig.setWaitForMessage(true);
    manip->setMaxOutputFrameSize(width * height);

    auto inputQueue = manip->inputImage.createInputQueue();
    auto configQueue = manip->inputConfig.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();

    p.start();

    auto runManip = [&](const std::shared_ptr<dai::ImageManipConfig>& cfg) {
        configQueue->send(cfg);
        inputQueue->send(inputFrame);
        auto outFrame = nextFrame(*outputQueue);
        REQUIRE(outFrame->getWidth() == width);
        REQUIRE(outFrame->getHeight() == height);
        return outFrame->getCvFrame().clone();
    };

    auto fourPointCfg = std::make_shared<dai::ImageManipConfig>();
    if(normalizedCoords) {
        fourPointCfg->addTransformFourPoints(normalizeFourPointCoords(srcPoints, width, height), normalizeFourPointCoords(dstPoints, width, height), true);
    } else {
        fourPointCfg->addTransformFourPoints(srcPoints, dstPoints, false);
    }
    fourPointCfg->setOutputSize(width, height);
    fourPointCfg->setFrameType(dai::ImgFrame::Type::GRAY8);

    const auto outImage = runManip(fourPointCfg);
    constexpr int patchRadius = 8;
    for(const auto& marker : markers) {
        const cv::Rect patchRect{marker.destination.x - patchRadius, marker.destination.y - patchRadius, 2 * patchRadius + 1, 2 * patchRadius + 1};
        cv::Mat matchingPixels = outImage(patchRect) > 127;
        REQUIRE(cv::countNonZero(matchingPixels) >= 100);
    }

    p.stop();
}

void runManipTests(dai::ImgFrame::Type type, bool undistort, bool useCoeffs = true) {
    dai::Pipeline p;
    auto camera = p.create<dai::node::Camera>()->build();
    auto manip = p.create<dai::node::ImageManip>()->build();
    manip->setMaxOutputFrameSize(6750208);
    manip->inputConfig.setWaitForMessage(true);

    auto config = std::make_shared<dai::ImageManipConfig>();

    auto camOutQ = camera->requestOutput({1024, 512})->createOutputQueue();
    auto inputQueue = manip->inputImage.createInputQueue();
    auto configQueue = manip->inputConfig.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();

    auto inputImg = cv::imread(LENNA_PATH);

    p.start();

    auto getFrames = [&](std::shared_ptr<dai::ImageManipConfig> _cfg, uint32_t outWidth, uint32_t outHeight) {
        const bool undistortEnabled = _cfg->getUndistort();
        CAPTURE(outWidth, outHeight, undistortEnabled);
        auto frame = nextFrame(*camOutQ, "camera frame");
        if(!useCoeffs) frame->transformation.setDistortionCoefficients({});
        cv::Mat inputImg2;
        cv::resize(inputImg, inputImg2, cv::Size(frame->getWidth(), frame->getHeight()));
        frame->setCvFrame(inputImg2, type);
        inputQueue->send(frame);
        configQueue->send(_cfg);
        auto outFrame = nextFrame(*outputQueue);
        REQUIRE(outFrame->getWidth() == outWidth);
        REQUIRE(outFrame->getHeight() == outHeight);
        return std::make_pair(frame, outFrame);
    };
    auto getFrame = [&](std::shared_ptr<dai::ImageManipConfig> _cfg, uint32_t outWidth, uint32_t outHeight) {
        return getFrames(_cfg, outWidth, outHeight).second;
    };
    dai::Pipeline hostPipeline(false);
    auto hostManip = hostPipeline.create<dai::node::ImageManip>();
    hostManip->setRunOnHost(true);
    hostManip->setMaxOutputFrameSize(6750208);
    hostManip->inputConfig.setWaitForMessage(true);
    auto hostInputQueue = hostManip->inputImage.createInputQueue();
    auto hostConfigQueue = hostManip->inputConfig.createInputQueue();
    auto hostOutputQueue = hostManip->out.createOutputQueue();
    hostPipeline.start();
    const auto onHost = [&](const std::shared_ptr<dai::ImgFrame>& input, const dai::ImageManipConfig& cfg) {
        hostConfigQueue->send(std::make_shared<dai::ImageManipConfig>(cfg));
        hostInputQueue->send(input);
        return nextFrame(*hostOutputQueue, "host ImageManip output")->getCvFrame();
    };
    const auto meanDifference = [](const cv::Mat& a, const cv::Mat& b) { return cv::norm(a, b, cv::NORM_L1) / static_cast<double>(a.total() * a.channels()); };
    const auto checkUndistortion =
        [&](dai::ImageManipConfig cfg, const std::pair<std::shared_ptr<dai::ImgFrame>, std::shared_ptr<dai::ImgFrame>>& undistorted, dai::ImgFrame& plain) {
            const auto& [input, output] = undistorted;
            const auto pixels = output->getCvFrame();
            if(!useCoeffs) {
                if(p.getDefaultDevice()->getPlatform() == dai::Platform::RVC4) CHECK(cv::norm(pixels, plain.getCvFrame(), cv::NORM_INF) == 0);
                return;
            }
            const double toReference = meanDifference(pixels, onHost(input, cfg));
            const double toUnchanged = meanDifference(pixels, onHost(input, cfg.setUndistort(false)));
            CAPTURE(toReference, toUnchanged);
            CHECK(toReference < toUnchanged / 2);
        };

    {
        auto cfg = std::make_shared<dai::ImageManipConfig>(*config);
        cfg->setOutputSize(1400, 700);
        auto outFrame1 = getFrame(cfg, 1400, 700);
        if(undistort) {
            cfg->setUndistort(true);
            checkUndistortion(*cfg, getFrames(cfg, 1400, 700), *outFrame1);
        }
    }

    {
        auto cfg = std::make_shared<dai::ImageManipConfig>(*config);
        cfg->setOutputSize(1500, 1500, dai::ImageManipConfig::ResizeMode::CENTER_CROP);
        auto outFrame1 = getFrame(cfg, 1500, 1500);
        if(undistort) {
            cfg->setUndistort(true);
            checkUndistortion(*cfg, getFrames(cfg, 1500, 1500), *outFrame1);
        }
    }

    {
        auto cfg = std::make_shared<dai::ImageManipConfig>(*config);
        cfg->setOutputSize(1500, 1500, dai::ImageManipConfig::ResizeMode::LETTERBOX);
        auto outFrame1 = getFrame(cfg, 1500, 1500);
        if(undistort) {
            cfg->setUndistort(true);
            checkUndistortion(*cfg, getFrames(cfg, 1500, 1500), *outFrame1);
        }
    }

    {
        auto cfg = std::make_shared<dai::ImageManipConfig>(*config);
        cfg->setOutputSize(1500, 1500, dai::ImageManipConfig::ResizeMode::LETTERBOX);
        cfg->setBackgroundColor(100, 0, 0);
        auto outFrame1 = getFrame(cfg, 1500, 1500);
        if(undistort) {
            cfg->setUndistort(true);
            checkUndistortion(*cfg, getFrames(cfg, 1500, 1500), *outFrame1);
        }
    }

    {
        auto cfg = std::make_shared<dai::ImageManipConfig>(*config);
        cfg->setOutputSize(600, 400);
        auto outFrame1 = getFrame(cfg, 600, 400);
        if(undistort) {
            cfg->setUndistort(true);
            checkUndistortion(*cfg, getFrames(cfg, 600, 400), *outFrame1);
        }
    }

    {
        auto cfg = std::make_shared<dai::ImageManipConfig>(*config);
        cfg->setOutputSize(600, 400, dai::ImageManipConfig::ResizeMode::CENTER_CROP);
        auto outFrame1 = getFrame(cfg, 600, 400);
        if(undistort) {
            cfg->setUndistort(true);
            checkUndistortion(*cfg, getFrames(cfg, 600, 400), *outFrame1);
        }
    }

    {
        auto cfg = std::make_shared<dai::ImageManipConfig>(*config);
        cfg->setOutputSize(600, 400, dai::ImageManipConfig::ResizeMode::LETTERBOX);
        auto outFrame1 = getFrame(cfg, 600, 400);
        if(undistort) {
            cfg->setUndistort(true);
            checkUndistortion(*cfg, getFrames(cfg, 600, 400), *outFrame1);
        }
    }

    {
        auto cfg = std::make_shared<dai::ImageManipConfig>(*config);
        cfg->setOutputSize(600, 400, dai::ImageManipConfig::ResizeMode::LETTERBOX);
        cfg->setBackgroundColor(100, 0, 0);
        auto outFrame1 = getFrame(cfg, 600, 400);
        if(undistort) {
            cfg->setUndistort(true);
            checkUndistortion(*cfg, getFrames(cfg, 600, 400), *outFrame1);
        }
    }

    {
        auto cfg = std::make_shared<dai::ImageManipConfig>(*config);
        cfg->addCrop(100, 200, 600, 400);
        auto outFrame1 = getFrame(cfg, 600, 400);
        if(undistort) {
            cfg->setUndistort(true);
            checkUndistortion(*cfg, getFrames(cfg, 600, 400), *outFrame1);
        }
    }

    {
        auto cfg = std::make_shared<dai::ImageManipConfig>(*config);
        cfg->addCropRotatedRect(dai::RotatedRect(dai::Point2f(350, 250), dai::Size2f(600, 400), 20));
        auto outFrame1 = getFrame(cfg, 600, 400);
        if(undistort) {
            cfg->setUndistort(true);
            checkUndistortion(*cfg, getFrames(cfg, 600, 400), *outFrame1);
        }
    }

    {
        auto cfg = std::make_shared<dai::ImageManipConfig>(*config);
        cfg->addCrop(100, 100, 199, 199);
        cfg->setOutputSize(100, 100);
        auto outFrame1 = getFrame(cfg, 100, 100);
        if(undistort) {
            cfg->setUndistort(true);
            checkUndistortion(*cfg, getFrames(cfg, 100, 100), *outFrame1);
        }
    }

    {
        auto cfg = std::make_shared<dai::ImageManipConfig>(*config);
        cfg->addRotateDeg(10);
        cfg->setOutputSize(400, 400);
        auto outFrame1 = getFrame(cfg, 400, 400);
        if(undistort) {
            cfg->setUndistort(true);
            checkUndistortion(*cfg, getFrames(cfg, 400, 400), *outFrame1);
        }
    }

    if(undistort && useCoeffs) {
        {
            auto cfg = std::make_shared<dai::ImageManipConfig>(*config);
            cfg->setUndistort(true);
            const auto [input, output] = getFrames(cfg, 1024, 512);
            const auto k = input->transformation.getIntrinsicMatrix();
            const cv::Matx33d cameraMatrix(k[0][0], k[0][1], k[0][2], k[1][0], k[1][1], k[1][2], k[2][0], k[2][1], k[2][2]);
            cv::Mat expected;
            cv::undistort(input->getCvFrame(), expected, cameraMatrix, input->transformation.getDistortionCoefficients(), cameraMatrix);
            const double toOpenCv = meanDifference(output->getCvFrame(), expected);
            const double toInput = meanDifference(output->getCvFrame(), input->getCvFrame());
            CAPTURE(toOpenCv, toInput);
            CHECK(toOpenCv < toInput / 2);
        }
    }

    p.stop();
}

TEST_CASE("ImageManip writes the output when the operations move no pixel", "[imagemanip][identity][rvc4]") {
    const auto deviceInfo = availableDevice();
    if(deviceInfo.platform != X_LINK_RVC4) SKIP("RVC4 runs the shared ImageManip implementation");
    dai::Pipeline pipeline(std::make_shared<dai::Device>(deviceInfo));

    const std::array<cv::Size, 2> sizes = {{{64, 48}, {1280, 720}}};
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setMaxOutputFrameSize(sizes.back().area() * 3);
    manip->inputConfig.setWaitForMessage(true);
    auto inputQueue = manip->inputImage.createInputQueue();
    auto configQueue = manip->inputConfig.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();
    pipeline.start();

    cv::RNG rng(7061);
    for(const auto& size : sizes) {
        std::array<std::pair<const char*, dai::ImageManipConfig>, 4> configs;
        configs[0].first = "two flips";
        configs[0].second.addFlipHorizontal().addFlipHorizontal();
        configs[1].first = "rotation by 0 degrees";
        configs[1].second.addRotateDeg(0);
        configs[2].first = "crop of the full frame";
        configs[2].second.addCrop(0, 0, size.width, size.height);
        configs[3].first = "undistort without distortion coefficients";
        configs[3].second.setUndistort(true);

        for(const auto type : {dai::ImgFrame::Type::BGR888i, dai::ImgFrame::Type::GRAY8, dai::ImgFrame::Type::NV12}) {
            for(const auto& [name, config] : configs) {
                CAPTURE(size.width, size.height, type, name);
                // A new image for each frame: a reused output buffer must not hold the expected pixels already.
                cv::Mat image(size, CV_8UC3);
                rng.fill(image, cv::RNG::UNIFORM, 0, 256);
                auto input = std::make_shared<dai::ImgFrame>();
                input->setCvFrame(image, type);
                configQueue->send(std::make_shared<dai::ImageManipConfig>(config));
                inputQueue->send(input);
                auto output = nextFrame(*outputQueue);
                REQUIRE(output->getType() == type);
                REQUIRE(output->getWidth() == static_cast<unsigned>(size.width));
                REQUIRE(output->getHeight() == static_cast<unsigned>(size.height));
                CHECK(cv::norm(output->getCvFrame(), input->getCvFrame(), cv::NORM_INF) == 0.0);
            }
        }
    }
    pipeline.stop();
}

TEST_CASE("ImageManip NV12") {
    runManipTests(dai::ImgFrame::Type::NV12, false);
}

TEST_CASE("ImageManip four point transform") {
    testManipFourPointTransform(false);
}

TEST_CASE("ImageManip four point transform normalized coordinates") {
    testManipFourPointTransform(true);
}

TEST_CASE("ImageManip crop and four point transform with stretch") {
    constexpr int inputWidth = 400;
    constexpr int inputHeight = 300;
    constexpr int outputWidth = 45;
    constexpr int outputHeight = 36;

    auto inputFrame = std::make_shared<dai::ImgFrame>();
    inputFrame->setCvFrame(createFourPointTransformInputImage(inputWidth, inputHeight), dai::ImgFrame::Type::GRAY8);

    dai::Pipeline p;
    auto manip = p.create<dai::node::ImageManip>();
    manip->inputConfig.setWaitForMessage(true);
    manip->setMaxOutputFrameSize(inputWidth * inputHeight);

    auto inputQueue = manip->inputImage.createInputQueue();
    auto configQueue = manip->inputConfig.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();

    p.start();

    auto cfg = std::make_shared<dai::ImageManipConfig>();
    cfg->addCropRotatedRect(dai::RotatedRect(dai::Point2f(0.45f, 0.04f, true), dai::Size2f(0.12f, 0.12f, true), 0.0f), true);
    cfg->addTransformFourPoints({dai::Point2f(0.44f, 0.83f), dai::Point2f(0.15f, 0.36f), dai::Point2f(0.54f, 0.17f), dai::Point2f(0.82f, 0.42f)},
                                {dai::Point2f(0.0f, 0.0f), dai::Point2f(1.0f, 0.0f), dai::Point2f(1.0f, 1.0f), dai::Point2f(0.0f, 1.0f)},
                                true);
    cfg->setOutputSize(outputWidth, outputHeight, dai::ImageManipConfig::ResizeMode::STRETCH);
    cfg->setFrameType(dai::ImgFrame::Type::GRAY8);

    configQueue->send(cfg);
    inputQueue->send(inputFrame);

    auto outFrame = nextFrame(*outputQueue);
    REQUIRE(outFrame->getWidth() == outputWidth);
    REQUIRE(outFrame->getHeight() == outputHeight);
}

TEST_CASE("ImageManip GRAY8") {
    runManipTests(dai::ImgFrame::Type::GRAY8, false);
}

TEST_CASE("ImageManip RGB888i") {
    runManipTests(dai::ImgFrame::Type::RGB888i, false);
}

TEST_CASE("ImageManip NV12 undistort no coefficients") {
    runManipTests(dai::ImgFrame::Type::NV12, true, false);
}

TEST_CASE("ImageManip NV12 undistort") {
    runManipTests(dai::ImgFrame::Type::NV12, true);
}

TEST_CASE("ImageManip GRAY8 undistort") {
    runManipTests(dai::ImgFrame::Type::GRAY8, true);
}

TEST_CASE("ImageManip RGB888i undistort") {
    runManipTests(dai::ImgFrame::Type::RGB888i, true);
}

TEST_CASE("ImageManip letterbox of a scaled frame masks only the padding", "[imagemanip][src-crops]") {
    const bool runOnHost = GENERATE(false, true);
    const bool undistort = GENERATE(false, true);
    CAPTURE(runOnHost, undistort);
    dai::Pipeline pipeline;
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setRunOnHost(runOnHost);
    manip->setMaxOutputFrameSize(640 * 480);
    auto config = std::make_shared<dai::ImageManipConfig>();
    config->setOutputSize(640, 480, dai::ImageManipConfig::ResizeMode::LETTERBOX);
    config->setFrameType(dai::ImgFrame::Type::GRAY8);
    config->setUndistort(undistort);
    manip->initialConfig = config;
    auto inputQueue = manip->inputImage.createInputQueue();
    auto outputQueue = manip->out.createOutputQueue();
    pipeline.start();

    auto input = std::make_shared<dai::ImgFrame>();
    input->setCvFrame(cv::Mat(400, 640, CV_8UC1, cv::Scalar(128)), dai::ImgFrame::Type::GRAY8);
    const std::array<std::array<float, 3>, 3> intrinsics = {{{800, 0, 640}, {0, 800, 400}, {0, 0, 1}}};
    input->transformation =
        dai::ImgTransformation(1280, 800, intrinsics, dai::CameraModel::Perspective, std::vector<float>{-0.05f, 0.01f, 0, 0, 0}).addScale(0.5f, 0.5f);
    inputQueue->send(input);
    auto output = nextFrame(*outputQueue);

    CHECK_FALSE(output->transformation.getDstMaskPt(320, 10));
    CHECK_FALSE(output->transformation.getDstMaskPt(320, 470));
    CHECK(output->transformation.getDstMaskPt(320, 240));
    CHECK(output->transformation.getDstMaskPt(480, 360));
}
