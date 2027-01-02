#include "depthai/common/CameraModel.hpp"
#include "depthai/common/Extrinsics.hpp"
#include "depthai/common/ImgTransformations.hpp"
#include "depthai/pipeline/datatype/StreamMessageParser.hpp"
#include "depthai/utility/ImageManipImpl.hpp"
#include "depthai/utility/Serialization.hpp"
#include "pipeline/utilities/Alignment/AlignmentUtilities.hpp"
#ifdef DEPTHAI_ENABLE_PROTOBUF
    #include "depthai/schemas/ImgFrame.pb.h"
    #include "utility/ProtoSerialize.hpp"
#endif
#define CATCH_CONFIG_MAIN

#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <iostream>
#include <limits>
#include <numeric>
#include <thread>

#include "depthai/depthai.hpp"

int testPadding() {
    auto sourceImageFrame = std::make_shared<dai::ImgFrame>();
    sourceImageFrame->setWidth(1920);
    sourceImageFrame->setHeight(1080);
    sourceImageFrame->setSourceSize(1920, 1080);
    sourceImageFrame->transformation = dai::ImgTransformation(1920, 1080);
    sourceImageFrame->transformation.addPadding(100, 200, 300, 400);
    sourceImageFrame->setWidth(2620);
    sourceImageFrame->setHeight(1380);
    REQUIRE(sourceImageFrame->validateTransformations());

    dai::Rect sourceRect{0.3, 0.7, 0.1, 0.1};
    auto outRect = sourceImageFrame->remapRectToSource(sourceRect);
    REQUIRE_THAT(0.25, Catch::Matchers::WithinAbs(outRect.x, 0.01));
    REQUIRE_THAT(0.80, Catch::Matchers::WithinAbs(outRect.y, 0.01));
    REQUIRE_THAT(0.13, Catch::Matchers::WithinAbs(outRect.width, 0.01));
    REQUIRE_THAT(0.12, Catch::Matchers::WithinAbs(outRect.height, 0.01));
    auto reverseBackRect = sourceImageFrame->remapRectFromSource(outRect);
    REQUIRE_THAT(reverseBackRect.x, Catch::Matchers::WithinAbs(sourceRect.x, 0.01));
    REQUIRE_THAT(reverseBackRect.y, Catch::Matchers::WithinAbs(sourceRect.y, 0.01));
    REQUIRE_THAT(reverseBackRect.width, Catch::Matchers::WithinAbs(sourceRect.width, 0.01));
    REQUIRE_THAT(reverseBackRect.height, Catch::Matchers::WithinAbs(sourceRect.height, 0.01));
    return 0;
}

int testFlipping() {
    auto sourceImageFrame = std::make_shared<dai::ImgFrame>();
    sourceImageFrame->setWidth(1920);
    sourceImageFrame->setHeight(1080);
    sourceImageFrame->setSourceSize(1920, 1080);
    sourceImageFrame->transformation = dai::ImgTransformation(1920, 1080);
    sourceImageFrame->transformation.addFlipHorizontal();
    REQUIRE(sourceImageFrame->validateTransformations());
    dai::Rect sourceRect{100, 0, 300, 300};
    auto outRect = sourceImageFrame->remapRectToSource(sourceRect);
    REQUIRE_THAT(1520, Catch::Matchers::WithinAbs(outRect.x, 0.01));
    REQUIRE_THAT(0, Catch::Matchers::WithinAbs(outRect.y, 0.01));
    REQUIRE_THAT(300, Catch::Matchers::WithinAbs(outRect.width, 0.01));
    REQUIRE_THAT(300, Catch::Matchers::WithinAbs(outRect.height, 0.01));
    auto reverseBackRect = sourceImageFrame->remapRectFromSource(outRect);
    REQUIRE_THAT(reverseBackRect.x, Catch::Matchers::WithinAbs(sourceRect.x, 0.01));
    REQUIRE_THAT(reverseBackRect.y, Catch::Matchers::WithinAbs(sourceRect.y, 0.01));
    REQUIRE_THAT(reverseBackRect.width, Catch::Matchers::WithinAbs(sourceRect.width, 0.01));
    REQUIRE_THAT(reverseBackRect.height, Catch::Matchers::WithinAbs(sourceRect.height, 0.01));
    return 0;
}

int testRotation(dai::Point2f inPoint,
                 float angle,
                 dai::Point2f outPointCheck,
                 dai::Point2f rotationPoint = dai::Point2f(960, 540),
                 dai::Point2f backPointCheck = dai::Point2f(0, 0)) {
    auto sourceImageFrame = std::make_shared<dai::ImgFrame>();
    sourceImageFrame->setWidth(1920);
    sourceImageFrame->setHeight(1080);
    sourceImageFrame->setSourceSize(1920, 1080);
    sourceImageFrame->transformation = dai::ImgTransformation(1920, 1080);
    sourceImageFrame->transformation.addRotation(angle, rotationPoint);
    REQUIRE(sourceImageFrame->validateTransformations());

    auto outPoint = sourceImageFrame->remapPointToSource(inPoint);
    REQUIRE_THAT(outPointCheck.x, Catch::Matchers::WithinAbs(outPoint.x, 0.01));
    REQUIRE_THAT(outPointCheck.y, Catch::Matchers::WithinAbs(outPoint.y, 0.01));
    auto reverseBackPoint = sourceImageFrame->remapPointFromSource(outPoint);
    if(backPointCheck.x != 0 || backPointCheck.y != 0) {
        inPoint = backPointCheck;
    }
    REQUIRE_THAT(reverseBackPoint.x, Catch::Matchers::WithinAbs(inPoint.x, 0.01));
    REQUIRE_THAT(reverseBackPoint.y, Catch::Matchers::WithinAbs(inPoint.y, 0.01));
    return 0;
}

TEST_CASE("A mirrored and flipped frame keeps its field of view") {
    // fx = fy = 500 at 640x480. A mirror and a flip make both focal lengths negative but don't change the field of view.
    const dai::ImgTransformation upright(640, 480, std::array<std::array<float, 3>, 3>{{{500.0f, 0.0f, 320.0f}, {0.0f, 500.0f, 240.0f}, {0.0f, 0.0f, 1.0f}}});
    dai::ImgTransformation rotated = upright;
    rotated.addFlipHorizontal().addFlipVertical();
    REQUIRE(rotated.getIntrinsicMatrix()[0][0] < 0.0f);
    REQUIRE(rotated.getIntrinsicMatrix()[1][1] < 0.0f);
    CHECK_THAT(rotated.getHFov(), Catch::Matchers::WithinAbs(upright.getHFov(), 1e-4));
    CHECK_THAT(rotated.getVFov(), Catch::Matchers::WithinAbs(upright.getVFov(), 1e-4));
    CHECK_THAT(rotated.getDFov(), Catch::Matchers::WithinAbs(upright.getDFov(), 1e-4));
    CHECK_THAT(upright.getHFov(), Catch::Matchers::WithinAbs(65.24, 0.01));
}

TEST_CASE("testPadding") {
    testPadding();
}

TEST_CASE("testFlip") {
    testFlipping();
}

TEST_CASE("cloneFrame") {
    dai::ImgFrame f1;
    f1.setSourceSize(1920, 1080);
    f1.setSize(1920, 1080);

    f1.transformation = dai::ImgTransformation(1920, 1080);
    f1.transformation.addScale(1.25f, 0.75f);

    unsigned newW = std::round(1920 * 1.25f);
    unsigned newH = std::round(1080 * 0.75f);
    f1.setSize(newW, newH);

    REQUIRE(f1.validateTransformations());

    auto f2 = f1.clone();
    REQUIRE(f2->validateTransformations());
    REQUIRE(f2->getWidth() == f1.getWidth());

    REQUIRE(f2->remapPointToSource({10, 10}).x == f1.remapPointToSource({10, 10}).x);

    f1.setSize(100, 100);
    REQUIRE(f2->getWidth() != 100);
}

TEST_CASE("testRotation") {
    auto transformation = dai::ImgTransformation(1920, 1080);
    transformation.addRotation(49, dai::Point2f(102, 303));
    auto pt = dai::Point2f(56, 44);
    auto ptTr = transformation.transformPoint(pt);
    auto ptBack = transformation.invTransformPoint(ptTr);
    REQUIRE_THAT(ptBack.x, Catch::Matchers::WithinAbs(pt.x, 0.01));
    REQUIRE_THAT(ptBack.y, Catch::Matchers::WithinAbs(pt.y, 0.01));

    testRotation(dai::Point2f(960, 540), 0, dai::Point2f(960, 540));
    testRotation(dai::Point2f(0, 0), 0, dai::Point2f(0, 0));
    testRotation(dai::Point2f(1000, 1000), 0, dai::Point2f(1000, 1000));
    testRotation(dai::Point2f(420, 1080), -90, dai::Point2f(420, 0));
    testRotation(dai::Point2f(420, 1080), 90, dai::Point2f(1500, 1080));
    testRotation(dai::Point2f(1920, 0), 90, dai::Point2f(420, -420));
    testRotation(dai::Point2f(0, 0), 90, dai::Point2f(0, 0), dai::Point2f(0, 0), dai::Point2f(0, 0));
}

TEST_CASE("ImageManip four point transform validates points") {
    const std::array<dai::Point2f, 4> points = {dai::Point2f{0.0F, 0.0F}, dai::Point2f{1.0F, 0.0F}, dai::Point2f{1.0F, 1.0F}, dai::Point2f{0.0F, 1.0F}};

    dai::ImageManipConfig config;
    REQUIRE_NOTHROW(config.addTransformFourPoints(points, points, true));

    auto nonFinite = points;
    nonFinite[1].x = std::numeric_limits<float>::infinity();
    REQUIRE_THROWS_AS(config.addTransformFourPoints(nonFinite, points, false), std::invalid_argument);

    auto collinearSource = points;
    collinearSource[1] = {0.5F, 0.5F};
    collinearSource[2] = {1.0F, 1.0F};
    REQUIRE_THROWS_AS(config.addTransformFourPoints(collinearSource, points, true), std::invalid_argument);

    auto nearlyCollinearSource = points;
    nearlyCollinearSource[1] = {0.5F, 0.5F + std::numeric_limits<float>::epsilon() / 4.0F};
    nearlyCollinearSource[2] = {1.0F, 1.0F};
    REQUIRE_THROWS_AS(config.addTransformFourPoints(nearlyCollinearSource, points, true), std::invalid_argument);

    auto collinearDestination = points;
    collinearDestination[1] = {0.5F, 0.5F};
    collinearDestination[2] = {1.0F, 1.0F};
    REQUIRE_THROWS_AS(config.addTransformFourPoints(points, collinearDestination, true), std::invalid_argument);
}

TEST_CASE("ImageManip CropRotated maps the requested rectangle to the output") {
    constexpr float inputWidth = 1000.0f;
    constexpr float inputHeight = 800.0f;
    const dai::RotatedRect crop{{400.0f, 300.0f}, {240.0f, 120.0f}, 30.0f};

    dai::ImageManipConfig config;
    config.addCropRotatedRect(crop);

    REQUIRE(config.base.getOperations().size() == 2);
    REQUIRE(std::holds_alternative<dai::CropRotated>(config.base.getOperations()[1].op));

    dai::ImageManipConfig configCopy;
    dai::utility::deserialize(dai::utility::serialize(config), configCopy);
    REQUIRE(configCopy.base.getOperations().size() == 2);
    const auto& serializedCrop = std::get<dai::CropRotated>(configCopy.base.getOperations()[1].op);
    REQUIRE(serializedCrop.width == crop.size.width);
    REQUIRE(serializedCrop.height == crop.size.height);
    REQUIRE(serializedCrop.angle == crop.angle);
    REQUIRE_FALSE(serializedCrop.normalized);

    auto [matrix, imageCorners, srcCorners] = dai::impl::getTransform(config.base.getOperations(), inputWidth, inputHeight, 0, 0);
    const auto cropCorners = crop.getPoints();
    const std::array<std::array<float, 2>, 4> expected = {
        {{0.0f, 0.0f}, {crop.size.width, 0.0f}, {crop.size.width, crop.size.height}, {0.0f, crop.size.height}}};

    for(size_t i = 0; i < cropCorners.size(); ++i) {
        const auto transformed = dai::impl::matvecmul(matrix, {cropCorners[i].x, cropCorners[i].y});
        REQUIRE_THAT(transformed[0], Catch::Matchers::WithinAbs(expected[i][0], 1e-3f));
        REQUIRE_THAT(transformed[1], Catch::Matchers::WithinAbs(expected[i][1], 1e-3f));
    }
    REQUIRE(imageCorners == expected);
    REQUIRE(srcCorners.size() == 1);
}

TEST_CASE("A crop that covers only padding leaves no valid pixel", "[ImgTransformation]") {
    // A 200 pixel wide sensor scaled to 100 pixels and padded by 40 pixels on the right.
    // A crop of the padding at x = 110..130 of that frame is x = 220..260 on the sensor, outside of it.
    dai::ImgTransformation transformation(200, 100);
    transformation.addScale(0.5f, 0.5f);
    transformation.addPadding(0, 0, 0, 40);
    REQUIRE(transformation.getSize() == std::pair<size_t, size_t>(140, 50));
    transformation.addSrcCrops({dai::RotatedRect(dai::Point2f(240.0f, 50.0f), dai::Size2f(40.0f, 100.0f), 0.0f)});

    CHECK_FALSE(transformation.getSrcMaskPt(0, 0));
    CHECK_FALSE(transformation.getSrcMaskPt(100, 50));
    CHECK_FALSE(transformation.getSrcMaskPt(240, 50));
    CHECK_FALSE(transformation.getDstMaskPt(0, 0));
    CHECK_FALSE(transformation.getDstMaskPt(70, 25));
}

TEST_CASE("Crops next to the origin stay in pixels", "[ImageManip][ImgTransformation]") {
    dai::ImgTransformation transformation(64, 48);
    transformation.addCrop(0, 0, 1, 2);
    CHECK(transformation.getSrcMaskPt(0, 1));
    CHECK_FALSE(transformation.getSrcMaskPt(2, 1));

    dai::ImgFrame frame;
    frame.setWidth(65);
    frame.setHeight(49);
    frame.setType(dai::ImgFrame::Type::GRAY8);
    dai::ImageManipConfig config;
    config.addCrop(32, 24, 32, 24);  // Moves the center of the frame to (0.5, 0.5)
    dai::impl::ImageManipOperations<dai::impl::ImageManipMemory, dai::impl::ColorChangeH, dai::impl::WarpH> manip(dai::ImageManipProperties{});
    CHECK_NOTHROW(manip.build(config.base, config.outputFrameType, dai::impl::getSrcFrameSpecs(frame.fb), frame.getType()));
}

TEST_CASE("ImageManip source crops map to sensor pixels", "[ImageManip][ImgTransformation]") {
    dai::ImgFrame frame;
    frame.setWidth(400);
    frame.setHeight(300);
    frame.setType(dai::ImgFrame::Type::GRAY8);
    dai::ImageManipConfig config;
    config.addCrop(100, 50, 200, 100);
    dai::impl::ImageManipOperations<dai::impl::ImageManipMemory, dai::impl::ColorChangeH, dai::impl::WarpH> manip(dai::ImageManipProperties{});
    manip.build(config.base, config.outputFrameType, dai::impl::getSrcFrameSpecs(frame.fb), frame.getType());
    dai::ImgTransformation input(800, 600);
    input.addScale(0.5f, 0.5f);

    const auto crops = manip.getSrcCrops(input);
    REQUIRE_FALSE(crops.empty());
    for(const auto& crop : crops) {
        CHECK(crop.center.x == Catch::Approx(400.0f));
        CHECK(crop.center.y == Catch::Approx(200.0f));
        CHECK(crop.size.width == Catch::Approx(400.0f));
        CHECK(crop.size.height == Catch::Approx(200.0f));
    }
}

namespace {

using GeometryMatrix = std::array<std::array<float, 3>, 3>;

struct CalibrationReferenceCase {
    const char* name;
    unsigned int width;
    unsigned int height;
    GeometryMatrix intrinsics;
    int cropX;
    int cropY;
    int cropWidth;
    int cropHeight;
    float scaleX;
    float scaleY;
};

// One physical 640x480 sensor, represented by five calibration image grids.
// The cropped reference starts off-center at (40,24); binning may differ per axis.
const std::array<CalibrationReferenceCase, 5> CALIBRATION_REFERENCES = {{
    {"full", 640, 480, {{{800, 0, 347}, {0, 900, 219}, {0, 0, 1}}}, 96, 80, 320, 240, 0.5f, 0.25f},
    {"cropped", 512, 384, {{{800, 0, 307}, {0, 900, 195}, {0, 0, 1}}}, 56, 56, 320, 240, 0.5f, 0.25f},
    {"binned", 320, 240, {{{400, 0, 173.25f}, {0, 450, 109.25f}, {0, 0, 1}}}, 48, 40, 160, 120, 1.0f, 0.5f},
    {"cropped and binned", 256, 192, {{{400, 0, 153.25f}, {0, 450, 97.25f}, {0, 0, 1}}}, 28, 28, 160, 120, 1.0f, 0.5f},
    {"2x4 binning", 320, 120, {{{400, 0, 173.25f}, {0, 225, 54.375f}, {0, 0, 1}}}, 48, 20, 160, 60, 1.0f, 1.0f},
}};

const GeometryMatrix OUTPUT_INTRINSICS = {{{400, 0, 125.25f}, {0, 225, 34.375f}, {0, 0, 1}}};

dai::ImgTransformation makeCalibrationReference(const CalibrationReferenceCase& reference, dai::CameraModel model) {
    dai::Extrinsics pose({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {1, 2, 3}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::CENTIMETER);
    pose.toDeviceId = "geometry-reference";
    return dai::ImgTransformation(reference.width, reference.height, reference.intrinsics, model, {0.1f, 0, 0, 0, 0, 0, 0, 0}, pose);
}

void checkOutputIntrinsics(const dai::ImgTransformation& transformation) {
    REQUIRE(transformation.getSize() == std::make_pair(size_t{160}, size_t{60}));
    const auto actual = transformation.getIntrinsicMatrix();
    for(size_t row = 0; row < 3; ++row) {
        for(size_t column = 0; column < 3; ++column) {
            CHECK(actual[row][column] == Catch::Approx(OUTPUT_INTRINSICS[row][column]).margin(1e-4f));
        }
    }
}

}  // namespace

TEST_CASE("Frame transport preserves calibration after crop and binning", "[calibration-geometry]") {
    const auto index = GENERATE(0, 1, 2, 3, 4);
    const auto model = GENERATE(dai::CameraModel::Perspective, dai::CameraModel::Fisheye);
    const auto& reference = CALIBRATION_REFERENCES[index];
    CAPTURE(reference.name, model);
    auto transformation = makeCalibrationReference(reference, model);
    transformation.addCrop(reference.cropX, reference.cropY, reference.cropWidth, reference.cropHeight);
    transformation.addScale(reference.scaleX, reference.scaleY);

    dai::ImgFrame frame;
    frame.setType(dai::ImgFrame::Type::GRAY8);
    frame.setSize(160, 60);
    frame.setSourceSize(reference.width, reference.height);
    frame.setTransformation(transformation);
    frame.setSequenceNum(17);
    std::vector<std::uint8_t> pixels(160 * 60);
    std::iota(pixels.begin(), pixels.end(), std::uint8_t{0});
    frame.setData(pixels);
    REQUIRE(frame.validateTransformations());

    auto checkReceived = [&](dai::ImgFrame& received) {
        CHECK(received.getWidth() == 160);
        CHECK(received.getHeight() == 60);
        CHECK(received.getSequenceNum() == 17);
        CHECK(received.getType() == dai::ImgFrame::Type::GRAY8);
        const auto result = received.getTransformation();
        CHECK(result.getSourceSize() == std::make_pair(size_t{reference.width}, size_t{reference.height}));
        checkOutputIntrinsics(result);
        CHECK(result.getSourceIntrinsicMatrix() == reference.intrinsics);
        CHECK(result.getDistortionModel() == model);
        CHECK(result.getDistortionCoefficients() == transformation.getDistortionCoefficients());
        CHECK(result.getExtrinsics().isEqualExtrinsics(transformation.getExtrinsics()));
        CHECK(result.getExtrinsics().toCameraSocket == dai::CameraBoardSocket::CAM_A);
        CHECK(result.getExtrinsics().toDeviceId == "geometry-reference");
        CHECK(received.validateTransformations());
    };

    SECTION("Device stream framing") {
        const auto metadata = dai::StreamMessageParser::serializeMetadata(frame);
        auto packetBytes = pixels;
        packetBytes.insert(packetBytes.end(), metadata.begin(), metadata.end());
        streamPacketDesc_t packet{};
        packet.data = packetBytes.data();
        packet.length = packetBytes.size();
        packet.fd = -1;
        auto received = std::dynamic_pointer_cast<dai::ImgFrame>(dai::StreamMessageParser::parseMessage(&packet));
        REQUIRE(received != nullptr);
        checkReceived(*received);
        const auto receivedPixels = received->getData();
        REQUIRE(receivedPixels.size() == pixels.size());
        CHECK(std::equal(receivedPixels.begin(), receivedPixels.end(), pixels.begin()));
    }
#ifdef DEPTHAI_ENABLE_PROTOBUF
    SECTION("Protobuf metadata") {
        const auto serialized = frame.serializeProto();
        dai::proto::img_frame::ImgFrame message;
        REQUIRE(message.ParseFromArray(serialized.data(), static_cast<int>(serialized.size())));
        dai::ImgFrame received;
        dai::utility::setProtoMessage(received, &message, false);
        checkReceived(received);
    }
#endif
}

TEST_CASE("ImgTransformation::addCrop records source crops in source coordinates", "[ImgTransformation]") {
    SECTION("Direct crop on an unscaled frame") {
        dai::ImgTransformation t(200, 120);
        t.addCrop(40, 20, 80, 60);

        const auto crops = t.getSrcCrops();
        REQUIRE(crops.size() == 1);
        CHECK(crops[0].center.x == Catch::Approx(80.0f));
        CHECK(crops[0].center.y == Catch::Approx(50.0f));
        CHECK(crops[0].size.width == Catch::Approx(80.0f));
        CHECK(crops[0].size.height == Catch::Approx(60.0f));

        CHECK(t.getSrcMaskPt(80, 50));
        CHECK(t.getSrcMaskPt(41, 21));
        CHECK(t.getSrcMaskPt(119, 79));
        CHECK_FALSE(t.getSrcMaskPt(10, 10));
        CHECK_FALSE(t.getSrcMaskPt(150, 90));
        CHECK(t.getDstMaskPt(40, 30));
    }

    SECTION("Scale followed by crop maps back to sensor coordinates and satisfies mask equivariance") {
        dai::ImgTransformation t(800, 600);
        t.addScale(0.5f, 0.5f);
        t.addCrop(100, 50, 200, 100);

        const auto crops = t.getSrcCrops();
        REQUIRE(crops.size() == 1);
        CHECK(crops[0].center.x == Catch::Approx(400.0f));
        CHECK(crops[0].center.y == Catch::Approx(200.0f));
        CHECK(crops[0].size.width == Catch::Approx(400.0f));
        CHECK(crops[0].size.height == Catch::Approx(200.0f));

        CHECK(t.getSrcMaskPt(400, 200));
        CHECK_FALSE(t.getSrcMaskPt(100, 50));
        CHECK_FALSE(t.getSrcMaskPt(700, 400));

        for(const auto& dstPt : {dai::Point2f(20.0f, 20.0f), dai::Point2f(100.0f, 50.0f), dai::Point2f(180.0f, 80.0f)}) {
            const auto srcPt = t.invTransformPoint(dstPt);
            CAPTURE(dstPt.x, dstPt.y, srcPt.x, srcPt.y);
            CHECK(t.getSrcMaskPt(static_cast<size_t>(std::lround(srcPt.x)), static_cast<size_t>(std::lround(srcPt.y)))
                  == t.getDstMaskPt(static_cast<size_t>(dstPt.x), static_cast<size_t>(dstPt.y)));
            CHECK(t.getDstMaskPt(static_cast<size_t>(dstPt.x), static_cast<size_t>(dstPt.y)));
        }
    }

    SECTION("Padding followed by crop covering only padding produces an empty valid mask") {
        dai::ImgTransformation t(200, 100);
        t.addScale(0.5f, 0.5f);
        t.addPadding(0, 0, 0, 40);
        t.addCrop(110, 0, 20, 50);

        CHECK_FALSE(t.getSrcMaskPt(0, 0));
        CHECK_FALSE(t.getSrcMaskPt(100, 50));
        CHECK_FALSE(t.getDstMaskPt(10, 25));
    }
}

TEST_CASE("ImgTransformation remapRectTo preserves the fitter's angle and side ordering", "[ImgTransformation]") {
    const std::array<std::array<float, 3>, 3> intrinsics = {{{256.0f, 0.0f, 256.0f}, {0.0f, 256.0f, 128.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::array<std::array<float, 4>, 4> identity = {{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}};
    const dai::ImgTransformation t(512, 256, intrinsics, dai::CameraModel::Perspective, {}, dai::Extrinsics(identity, dai::CameraBoardSocket::CAM_A));
    const bool normalized = GENERATE(false, true);
    const dai::RotatedRect pixels(dai::Point2f(256, 128, false), dai::Size2f(100, 40, false), 60);
    const auto result = t.remapRectTo(t, normalized ? pixels.normalize(512, 256) : pixels);
    REQUIRE(result.isNormalized() == normalized);
    const auto box = result.denormalize(512, 256);
    REQUIRE_THAT(box.center.x, Catch::Matchers::WithinAbs(256, .001));
    REQUIRE_THAT(box.center.y, Catch::Matchers::WithinAbs(128, .001));
    REQUIRE_THAT(box.size.width, Catch::Matchers::WithinAbs(100, .001));
    REQUIRE_THAT(box.size.height, Catch::Matchers::WithinAbs(40, .001));
    REQUIRE_THAT(box.angle, Catch::Matchers::WithinAbs(60, .001));
}

TEST_CASE("rayToPixel distinguishes unprojectable pinhole rays from panorama directions", "[ImgTransformation]") {
    const std::array<std::array<float, 3>, 3> intrinsics = {{{256.0f, 0.0f, 256.0f}, {0.0f, 256.0f, 256.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::array<std::array<float, 4>, 4> identity = {{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}};
    dai::ImgTransformation target(512, 512, intrinsics, dai::CameraModel::Perspective, {}, dai::Extrinsics(identity, dai::CameraBoardSocket::CAM_A));
    const float z = GENERATE(-1.0f, 0.0f, 1.0f);
    const auto point = rayToPixel({1, 0, z}, target);
    if(z <= 0) {
        REQUIRE(std::isnan(point.x));
        REQUIRE(std::isnan(point.y));
    } else {
        REQUIRE_THAT(point.x, Catch::Matchers::WithinAbs(512, .001));
        REQUIRE_THAT(point.y, Catch::Matchers::WithinAbs(256, .001));
    }
    const auto model = GENERATE(dai::CameraModel::Equirectangular, dai::CameraModel::Cylindrical);
    target.setDistortionModel(model);
    const auto panorama = rayToPixel({1, 0, z}, target);
    REQUIRE(std::isfinite(panorama.x));
    REQUIRE(std::isfinite(panorama.y));
    REQUIRE_THAT(panorama.x, Catch::Matchers::WithinAbs(256 + 256 * std::atan2(1.0f, z), .001));
    REQUIRE_THAT(panorama.y, Catch::Matchers::WithinAbs(256, .001));
}

TEST_CASE("The camera matrix of a resized, flipped or turned frame counts from pixel centers", "[calibration-geometry]") {
    const std::array<std::array<float, 3>, 3> intrinsics{{{500, 0, 600}, {0, 500, 300}, {0, 0, 1}}};
    const auto check = [&](const dai::ImgTransformation& transformation, float cx, float cy, float fx, float fy) {
        const auto k = transformation.getIntrinsicMatrix();
        CHECK(k[0][0] == Catch::Approx(fx));
        CHECK(k[1][1] == Catch::Approx(fy));
        CHECK(k[0][2] == Catch::Approx(cx));
        CHECK(k[1][2] == Catch::Approx(cy));
        const auto identity = dai::matrix::matMul(k, transformation.getIntrinsicMatrixInv());
        CHECK(identity[0][2] == Catch::Approx(0).margin(1e-4));
        CHECK(identity[1][2] == Catch::Approx(0).margin(1e-4));
    };
    check(dai::ImgTransformation(1280, 800, intrinsics).addScale(0.5f, 0.5f), 299.75f, 149.75f, 250, 250);
    check(dai::ImgTransformation(1280, 800, intrinsics).addFlipHorizontal(), 679, 300, -500, 500);
    check(dai::ImgTransformation(1280, 800, intrinsics).addRotation(180, dai::Point2f(640, 400)), 679, 499, -500, -500);
    check(dai::ImgTransformation(1280, 800, intrinsics).addCrop(100, 50, 640, 400), 500, 250, 500, 500);
}

namespace {
struct ManipResult {
    uint32_t width;
    uint32_t height;
    std::array<float, 2> srcOrigin;
};

ManipResult getManipResult(dai::ImageManipConfig config, size_t inputWidth, size_t inputHeight) {
    std::vector<dai::ManipOp> outputOps;
    auto [matrix, imageCorners, srcCorners] = dai::impl::getFullTransform<std::vector<dai::ManipOp>>(
        config.base, inputWidth, inputHeight, dai::ImgFrame::Type::GRAY8, dai::ImgFrame::Type::GRAY8, outputOps);
    return {config.base.outputWidth, config.base.outputHeight, dai::impl::matvecmul(dai::matrix::getMatrixInverse(matrix), {0.0f, 0.0f})};
}
}  // namespace

TEST_CASE("ImageManip keeps output size above 4000x3000 unless an unbounded perspective transform is used", "[ImageManip]") {
    constexpr size_t inputWidth = 8000;
    constexpr size_t inputHeight = 6000;

    SECTION("pixel crop") {
        dai::ImageManipConfig config;
        config.addCrop(100, 200, 5000, 4000);
        const auto result = getManipResult(config, inputWidth, inputHeight);
        REQUIRE(result.width == 5000);
        REQUIRE(result.height == 4000);
        REQUIRE_THAT(result.srcOrigin[0], Catch::Matchers::WithinAbs(100.0f, 1e-2f));
        REQUIRE_THAT(result.srcOrigin[1], Catch::Matchers::WithinAbs(200.0f, 1e-2f));
    }
    SECTION("normalized crop") {
        dai::ImageManipConfig config;
        config.addCrop(dai::Rect(0.0f, 0.0f, 1.0f, 1.0f), true);
        const auto result = getManipResult(config, inputWidth, inputHeight);
        REQUIRE(result.width == inputWidth);
        REQUIRE(result.height == inputHeight);
        REQUIRE_THAT(result.srcOrigin[0], Catch::Matchers::WithinAbs(0.0f, 1e-2f));
        REQUIRE_THAT(result.srcOrigin[1], Catch::Matchers::WithinAbs(0.0f, 1e-2f));
    }
    SECTION("rotated crop") {
        dai::ImageManipConfig config;
        config.addCropRotatedRect(dai::RotatedRect({4000.0f, 3000.0f}, {6000.0f, 4500.0f}, 0.0f));
        const auto result = getManipResult(config, inputWidth, inputHeight);
        REQUIRE(result.width == 6000);
        REQUIRE(result.height == 4500);
    }
    SECTION("crop then 90 degree rotation") {
        dai::ImageManipConfig config;
        config.addCrop(0, 0, 5000, 4000);
        config.addRotateDeg(90);
        const auto result = getManipResult(config, inputWidth, inputHeight);
        REQUIRE(result.width == 4000);
        REQUIRE(result.height == 5000);
    }
    SECTION("crop then 45 degree rotation") {
        dai::ImageManipConfig config;
        config.addCrop(0, 0, 5000, 4000);
        config.addRotateDeg(45);
        const auto result = getManipResult(config, inputWidth, inputHeight);
        REQUIRE(result.width >= 6363);
        REQUIRE(result.width <= 6365);
        REQUIRE(result.height >= 6363);
        REQUIRE(result.height <= 6365);
    }
    SECTION("crop then upscale") {
        dai::ImageManipConfig config;
        config.addCrop(0, 0, 5000, 4000);
        config.addScale(2.0f, 2.0f);
        const auto result = getManipResult(config, inputWidth, inputHeight);
        REQUIRE(result.width == 10000);
        REQUIRE(result.height == 8000);
    }
    SECTION("crop then downscale") {
        dai::ImageManipConfig config;
        config.addCrop(0, 0, 5000, 4000);
        config.addScale(0.5f, 0.5f);
        const auto result = getManipResult(config, inputWidth, inputHeight);
        REQUIRE(result.width == 2500);
        REQUIRE(result.height == 2000);
    }
    SECTION("crop without output centering") {
        dai::ImageManipConfig config;
        config.addCrop(100, 200, 5000, 4000);
        config.setOutputCenter(false);
        const auto result = getManipResult(config, inputWidth, inputHeight);
        REQUIRE(result.width == 5000);
        REQUIRE(result.height == 4000);
        REQUIRE_THAT(result.srcOrigin[0], Catch::Matchers::WithinAbs(100.0f, 1e-2f));
        REQUIRE_THAT(result.srcOrigin[1], Catch::Matchers::WithinAbs(200.0f, 1e-2f));
    }
    SECTION("explicit output size wins") {
        dai::ImageManipConfig config;
        config.addCrop(0, 0, 5000, 4000);
        config.setOutputSize(1000, 800);
        const auto result = getManipResult(config, inputWidth, inputHeight);
        REQUIRE(result.width == 1000);
        REQUIRE(result.height == 800);
    }
    SECTION("flip on 8000x6000 keeps full size") {
        dai::ImageManipConfig config;
        config.addFlipHorizontal();
        const auto result = getManipResult(config, inputWidth, inputHeight);
        REQUIRE(result.width == inputWidth);
        REQUIRE(result.height == inputHeight);
    }
    SECTION("90 degree rotation on 4000x3000 keeps 3000x4000") {
        dai::ImageManipConfig config;
        config.addRotateDeg(90);
        const auto result = getManipResult(config, 4000, 3000);
        REQUIRE(result.width == 3000);
        REQUIRE(result.height == 4000);
    }
    SECTION("exploding perspective transform is clamped to automatic limit") {
        dai::ImageManipConfig config;
        config.addTransformPerspective({1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, -0.000124f, 0.0f, 1.0f});
        const auto result = getManipResult(config, inputWidth, inputHeight);
        REQUIRE(result.width == 4000);
        REQUIRE(result.height == 3000);
    }
    SECTION("perspective transform followed by crop keeps crop size") {
        dai::ImageManipConfig config;
        config.addTransformPerspective({1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.00001f, 0.0f, 1.0f});
        config.addCrop(0, 0, 5000, 4000);
        const auto result = getManipResult(config, inputWidth, inputHeight);
        REQUIRE(result.width == 5000);
        REQUIRE(result.height == 4000);
    }
    SECTION("explicit output width on perspective keeps height limit") {
        dai::ImageManipConfig config;
        config.addTransformPerspective({1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, -0.000124f, 0.0f, 1.0f});
        config.setOutputSize(8000, 0);
        const auto result = getManipResult(config, inputWidth, inputHeight);
        REQUIRE(result.width == 8000);
        REQUIRE(result.height == 3000);
    }
}
