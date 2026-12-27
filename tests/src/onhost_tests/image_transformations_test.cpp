// Add test case for every transformation + edge cases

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

bool approxIdentity(const std::array<std::array<float, 3>, 3>& mat, float eps = 1e-4f) {
    for(int i = 0; i < 3; i++) {
        for(int j = 0; j < 3; j++) {
            float expected = (i == j) ? 1.0f : 0.0f;
            if(std::abs(mat[i][j] - expected) > eps) return false;
        }
    }
    return true;
}

inline std::array<std::array<float, 3>, 3> matmul(std::array<std::array<float, 3>, 3> A, std::array<std::array<float, 3>, 3> B) {
    return {{{A[0][0] * B[0][0] + A[0][1] * B[1][0] + A[0][2] * B[2][0],
              A[0][0] * B[0][1] + A[0][1] * B[1][1] + A[0][2] * B[2][1],
              A[0][0] * B[0][2] + A[0][1] * B[1][2] + A[0][2] * B[2][2]},
             {A[1][0] * B[0][0] + A[1][1] * B[1][0] + A[1][2] * B[2][0],
              A[1][0] * B[0][1] + A[1][1] * B[1][1] + A[1][2] * B[2][1],
              A[1][0] * B[0][2] + A[1][1] * B[1][2] + A[1][2] * B[2][2]},
             {A[2][0] * B[0][0] + A[2][1] * B[1][0] + A[2][2] * B[2][0],
              A[2][0] * B[0][1] + A[2][1] * B[1][1] + A[2][2] * B[2][1],
              A[2][0] * B[0][2] + A[2][1] * B[1][2] + A[2][2] * B[2][2]}}};
}

inline std::array<float, 2> matvecmul(std::array<std::array<float, 3>, 3> M, std::array<float, 2> vec) {
    auto x = M[0][0] * vec[0] + M[0][1] * vec[1] + M[0][2];
    auto y = M[1][0] * vec[0] + M[1][1] * vec[1] + M[1][2];
    auto z = M[2][0] * vec[0] + M[2][1] * vec[1] + M[2][2];
    return {x / z, y / z};
}

TEST_CASE("ImgTransformation equality detects every alignment-relevant change") {
    constexpr size_t width = 640;
    constexpr size_t height = 480;
    const std::array<std::array<float, 3>, 3> intrinsics = {{{400.0f, 0.0f, width / 2.0f}, {0.0f, 400.0f, height / 2.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::vector<std::vector<float>> identityRotation = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const dai::Extrinsics extrinsics(identityRotation, {1.0f, 2.0f, 3.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation base(width, height, intrinsics, dai::CameraModel::Perspective, {0.1f}, extrinsics);

    REQUIRE(base.isEqualTransformation(base));

    auto requireDifferent = [&](auto mutate) {
        auto changed = base;
        mutate(changed);
        REQUIRE_FALSE(base.isEqualTransformation(changed));
    };

    requireDifferent([width, height](auto& transformation) { transformation.addRotation(1.0f, {width / 2.0f, height / 2.0f}); });
    requireDifferent([](auto& transformation) {
        auto changedIntrinsics = transformation.getSourceIntrinsicMatrix();
        changedIntrinsics[0][0] += 1.0f;
        transformation.setIntrinsicMatrix(changedIntrinsics);
    });
    requireDifferent([](auto& transformation) { transformation.setDistortionModel(dai::CameraModel::Fisheye); });
    requireDifferent([](auto& transformation) { transformation.setDistortionCoefficients({0.2f}); });
    requireDifferent([](auto& transformation) {
        auto changedExtrinsics = transformation.getExtrinsics();
        changedExtrinsics.setTranslationVector({2.0f, 2.0f, 3.0f}, dai::LengthUnit::MILLIMETER);
        transformation.setExtrinsics(changedExtrinsics);
    });
    requireDifferent([width, height](auto& transformation) { transformation.setSize(width - 1, height); });
    requireDifferent([width, height](auto& transformation) { transformation.setSourceSize(width - 1, height); });
}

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

int testCropping() {
    auto sourceImageFrame = std::make_shared<dai::ImgFrame>();
    sourceImageFrame->setWidth(1920);
    sourceImageFrame->setHeight(1080);
    sourceImageFrame->setSourceSize(1920, 1080);
    float x = 100;
    float y = 200;
    float width = 300;
    float height = 400;

    sourceImageFrame->transformation = dai::ImgTransformation(1920, 1080, width, height);
    sourceImageFrame->transformation.addCrop(x, y, width, height);
    sourceImageFrame->setSize(width, height);
    REQUIRE(sourceImageFrame->validateTransformations());

    dai::Rect sourceRect{150, 250, 50, 50};
    auto outRect = sourceImageFrame->remapRectToSource(sourceRect);
    REQUIRE_THAT(250, Catch::Matchers::WithinAbs(outRect.x, 0.01));
    REQUIRE_THAT(450, Catch::Matchers::WithinAbs(outRect.y, 0.01));
    REQUIRE_THAT(50, Catch::Matchers::WithinAbs(outRect.width, 0.01));
    REQUIRE_THAT(50, Catch::Matchers::WithinAbs(outRect.height, 0.01));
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

int testScale() {
    auto sourceImageFrame = std::make_shared<dai::ImgFrame>();
    sourceImageFrame->setWidth(1920);
    sourceImageFrame->setHeight(1080);
    sourceImageFrame->setSourceSize(1920, 1080);

    sourceImageFrame->transformation = dai::ImgTransformation(1920, 1080);
    sourceImageFrame->transformation.addScale(12, 0.3);
    sourceImageFrame->setWidth(std::round(12 * 1920));
    sourceImageFrame->setHeight(std::round(0.3 * 1080));
    REQUIRE(sourceImageFrame->validateTransformations());

    dai::Rect sourceRect{0.3, 0.7, 0.1, 0.1};
    auto outRect = sourceImageFrame->remapRectToSource(sourceRect);
    REQUIRE_THAT(0.3, Catch::Matchers::WithinAbs(outRect.x, 0.01));
    REQUIRE_THAT(0.7, Catch::Matchers::WithinAbs(outRect.y, 0.01));
    REQUIRE_THAT(0.1, Catch::Matchers::WithinAbs(outRect.width, 0.01));
    REQUIRE_THAT(0.1, Catch::Matchers::WithinAbs(outRect.height, 0.01));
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

TEST_CASE("testCropping") {
    testCropping();
}

TEST_CASE("testPadding") {
    testPadding();
}

TEST_CASE("testScale") {
    testScale();
}

TEST_CASE("testFlip") {
    testFlipping();
}

// -----------------------------------------------------------------------------
// imageSizeConsistency
// Purpose:
//   Ensures that ImgFrame correctly stores and reports its width/height and
//   source width/height. Changing the frame size must update getters properly.
//   Verifies basic integrity of ImgFrame dimension handling.
// -----------------------------------------------------------------------------
TEST_CASE("imageSizeConsistency") {
    dai::ImgFrame f;
    f.setSize(1920, 1080);
    f.setSourceSize(1920, 1080);

    REQUIRE(f.getWidth() == 1920);
    REQUIRE(f.getHeight() == 1080);
    REQUIRE(f.getSourceWidth() == 1920);
    REQUIRE(f.getSourceHeight() == 1080);

    f.setSize(1280, 720);
    REQUIRE(f.getWidth() == 1280);
    REQUIRE(f.getHeight() == 720);
}

// -----------------------------------------------------------------------------
// identityTransformation
// Purpose:
//   Verifies that a default ImgTransformation (identity mapping) does not alter
//   rectangles when remapped to/from source space. A round-trip remap of a Rect
//   should return exactly the same Rect (within floating-point tolerance).
// -----------------------------------------------------------------------------
TEST_CASE("identityTransformation") {
    dai::ImgFrame f;
    f.setSize(1920, 1080);
    f.setSourceSize(1920, 1080);
    f.transformation = dai::ImgTransformation(1920, 1080);

    dai::Rect r{100, 200, 300, 400};

    auto toSrc = f.remapRectToSource(r);
    auto back = f.remapRectFromSource(toSrc);

    REQUIRE_THAT(back.x, Catch::Matchers::WithinAbs(r.x, 1e-6));
    REQUIRE_THAT(back.y, Catch::Matchers::WithinAbs(r.y, 1e-6));
    REQUIRE_THAT(back.width, Catch::Matchers::WithinAbs(r.width, 1e-6));
    REQUIRE_THAT(back.height, Catch::Matchers::WithinAbs(r.height, 1e-6));
}

TEST_CASE("ImgTransformation target coordinate system metadata") {
    auto makeTransformation = [](const std::string& toDeviceId, dai::CameraBoardSocket toCameraSocket) {
        dai::ImgTransformation transformation(640, 480);
        auto extrinsics = transformation.getExtrinsics();
        extrinsics.toDeviceId = toDeviceId;
        extrinsics.toCameraSocket = toCameraSocket;
        transformation.setExtrinsics(extrinsics);
        return transformation;
    };

    auto source = makeTransformation("mxid-a", dai::CameraBoardSocket::CAM_A);
    REQUIRE(source.getExtrinsics().toDeviceId == "mxid-a");

    auto sameTarget = makeTransformation("mxid-a", dai::CameraBoardSocket::CAM_A);
    REQUIRE(source.getExtrinsics().hasCompatibleCoordinateSystem(sameTarget.getExtrinsics()));
    REQUIRE(source.isEqualTransformation(sameTarget));
    REQUIRE(source.isAlignedTo(sameTarget));

    auto otherDevice = makeTransformation("mxid-b", dai::CameraBoardSocket::CAM_A);
    REQUIRE_FALSE(source.getExtrinsics().hasCompatibleCoordinateSystem(otherDevice.getExtrinsics()));
    REQUIRE_FALSE(source.isEqualTransformation(otherDevice));
    REQUIRE_FALSE(source.isAlignedTo(otherDevice));
    REQUIRE_THROWS(source.getExtrinsicsTransformationMatrixTo(otherDevice));

    auto otherSocket = makeTransformation("mxid-a", dai::CameraBoardSocket::CAM_B);
    REQUIRE_FALSE(source.getExtrinsics().hasCompatibleCoordinateSystem(otherSocket.getExtrinsics()));
    REQUIRE_FALSE(source.isAlignedTo(otherSocket));
    REQUIRE_THROWS(source.getExtrinsicsTransformationMatrixTo(otherSocket));

    auto unknownDevice = makeTransformation("", dai::CameraBoardSocket::CAM_A);
    REQUIRE_FALSE(source.getExtrinsics().hasCompatibleCoordinateSystem(unknownDevice.getExtrinsics()));
    REQUIRE_FALSE(source.isAlignedTo(unknownDevice));
    REQUIRE_THROWS(source.getExtrinsicsTransformationMatrixTo(unknownDevice));

    auto otherUnknownDevice = makeTransformation("", dai::CameraBoardSocket::CAM_A);
    REQUIRE(unknownDevice.getExtrinsics().hasCompatibleCoordinateSystem(otherUnknownDevice.getExtrinsics()));
    REQUIRE(unknownDevice.isAlignedTo(otherUnknownDevice));

    auto unknownSocket = makeTransformation("mxid-a", dai::CameraBoardSocket::AUTO);
    REQUIRE(source.getExtrinsics().hasCompatibleCoordinateSystem(unknownSocket.getExtrinsics()));

    dai::Point2f point{10.0f, 20.0f};
    REQUIRE_THROWS(source.remapPointTo(otherDevice, point));
    REQUIRE_THROWS(source.remapPointTo(otherSocket, point));

    dai::ImgTransformation replayTransformation(640, 480);
    REQUIRE_FALSE(source.getExtrinsics().hasCompatibleCoordinateSystem(replayTransformation.getExtrinsics()));
    REQUIRE_FALSE(source.isEqualTransformation(replayTransformation));
    REQUIRE_FALSE(source.isAlignedTo(replayTransformation));

    const auto remappedReplayPoint = replayTransformation.remapPointTo(source, point);
    REQUIRE_THAT(remappedReplayPoint.x, Catch::Matchers::WithinAbs(point.x, 1e-6));
    REQUIRE_THAT(remappedReplayPoint.y, Catch::Matchers::WithinAbs(point.y, 1e-6));

    const auto serialized = dai::utility::serialize(source);
    dai::ImgTransformation deserialized;
    dai::utility::deserialize(serialized, deserialized);
    REQUIRE(deserialized.getExtrinsics().toDeviceId == "mxid-a");
    REQUIRE(deserialized.isEqualTransformation(source));

#ifdef DEPTHAI_ENABLE_PROTOBUF
    dai::ImgFrame frame;
    frame.transformation = source;
    const auto serializedProto = frame.serializeProto();
    dai::proto::img_frame::ImgFrame protoFrame;
    REQUIRE(protoFrame.ParseFromArray(serializedProto.data(), static_cast<int>(serializedProto.size())));

    dai::ImgFrame deserializedProtoFrame;
    dai::utility::setProtoMessage(deserializedProtoFrame, &protoFrame, false);
    const auto& deserializedProtoTransformation = deserializedProtoFrame.transformation;
    REQUIRE(deserializedProtoTransformation.getExtrinsics().toDeviceId == "mxid-a");
    REQUIRE(deserializedProtoTransformation.isEqualTransformation(source));
#endif
}

// -----------------------------------------------------------------------------
// invalidTransformations
// Purpose:
//   Confirms that validateTransformations() correctly flags invalid operations.
//   Here, adding a crop region completely outside the image must invalidate the
//   transformation chain. Ensures robust error detection for misconfigured ops.
// -----------------------------------------------------------------------------
TEST_CASE("invalidTransformations") {
    dai::ImgFrame f;
    f.setSize(1920, 1080);
    f.setSourceSize(1920, 1080);

    f.transformation = dai::ImgTransformation(1920, 1080);
    f.transformation.addCrop(2000, 2000, 100, 100);  // outside frame
    REQUIRE(!f.validateTransformations());
}

// -----------------------------------------------------------------------------
// strideAndPlaneHeight
// Purpose:
//   Ensures that ImgFrame computes plane height and stride correctly for
//   YUV420p images. Plane height must match image height, and stride must be
//   ≥ width to satisfy alignment/padding requirements.
// -----------------------------------------------------------------------------
TEST_CASE("strideAndPlaneHeight") {
    dai::ImgFrame f;
    f.setSize(1920, 1080);
    f.setType(dai::ImgFrame::Type::YUV420p);

    REQUIRE(f.getPlaneHeight() == 1080);
    REQUIRE(f.getStride() >= 1920);  // Y plane
}

// -----------------------------------------------------------------------------
// cloneFrame
// Purpose:
//   Tests deep copy behavior of ImgFrame:
//     • Transformation and size information must be preserved in the clone.
//     • Both original and clone must remain independently valid.
//     • Changing the original must NOT affect the clone (deep copy).
//   Also verifies round-trip mapping consistency after scaling.
// -----------------------------------------------------------------------------
TEST_CASE("cloneFrame") {
    dai::ImgFrame f1;
    f1.setSourceSize(1920, 1080);
    f1.setSize(1920, 1080);

    f1.transformation = dai::ImgTransformation(1920, 1080);
    f1.transformation.addScale(1.25f, 0.75f);

    // YOU MUST UPDATE OUTPUT SIZE!
    unsigned newW = std::round(1920 * 1.25f);
    unsigned newH = std::round(1080 * 0.75f);
    f1.setSize(newW, newH);

    REQUIRE(f1.validateTransformations());

    auto f2 = f1.clone();
    REQUIRE(f2->validateTransformations());
    REQUIRE(f2->getWidth() == f1.getWidth());

    REQUIRE(f2->remapPointToSource({10, 10}).x == f1.remapPointToSource({10, 10}).x);

    // Deep copy check:
    f1.setSize(100, 100);
    REQUIRE(f2->getWidth() != 100);
}

// -----------------------------------------------------------------------------
// testRotation
// Purpose:
//   Validates rotation behavior in ImgTransformation:
//     1. transformPoint() followed by invTransformPoint() must return the
//        original point (numerical invertibility).
//     2. The helper testRotation() is used to verify known rotation results
//        for various points and angles, ensuring rotation math correctness.
//
//   Confirms stable handling of arbitrary rotation centers, angles, and edge
//   cases (e.g., 0°, ±90°, off-center rotations).
// -----------------------------------------------------------------------------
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

// -----------------------------------------------------------------------------
// interFrameRemap
// Purpose:
//   Validates full cross-frame geometric remapping between two ImgFrames that
//   each have different intrinsic matrices, different output resolutions, and
//   different transformations (including rotations).
//
//   This test checks two key properties:
//
//   1. Forward mapping correctness:
//        - A point in frame1 is remapped to frame2.
//        - The result must match the manually constructed reference transform:
//            mat2 * intr2 * intr1inv * mat1inv
//        (This is the full chain: frame1 → sensor → normalized → sensor2 → frame2.)
//
//   2. Round-trip invertibility:
//        - Mapping point: frame1 → frame2 → frame1
//        - The result must return to the original point (within tolerance).
//
//   This test ensures:
//      • Intrinsic/inverse intrinsic usage is correct.
//      • Matrix composition (M2 * K2 * K1⁻¹ * M1⁻¹) matches library behavior.
//      • remapPointBetweenFrames() produces accurate, invertible mappings.
//      • Transformations involving rotations and differing resolutions remain
//        mathematically consistent.
// -----------------------------------------------------------------------------
TEST_CASE("interFrameRemap") {
    std::array<std::array<float, 3>, 3> intr1 = {{{784.8082885742188, 0.0, 652.2084350585938}, {0.0, 786.7345581054688, 406.1820373535156}, {0.0, 0.0, 1.0}}};
    auto intr1inv = dai::matrix::getMatrixInverse(intr1);
    std::array<std::array<float, 3>, 3> intr2 = {{{3105.2021484375, 0.0, 1877.4822998046875}, {0.0, 3113.031494140625, 1128.080078125}, {0.0, 0.0, 1.0}}};
    auto intr2inv = dai::matrix::getMatrixInverse(intr2);
    dai::Extrinsics extrinsics{{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}, dai::CameraBoardSocket::CAM_A};
    auto tr1 = dai::ImgTransformation(1920, 1080, intr1, dai::CameraModel::Perspective, {}, extrinsics);
    auto tr2 = dai::ImgTransformation(1280, 720, intr2, dai::CameraModel::Perspective, {}, extrinsics);

    tr1.addRotation(90, dai::Point2f(960, 540));
    tr2.addRotation(30, dai::Point2f(300, 400));

    dai::ImgFrame frame1;
    frame1.setSize(1920, 1080);
    frame1.setSourceSize(1920, 1080);
    frame1.setInstanceNum(1);
    frame1.transformation = tr1;

    dai::ImgFrame frame2;
    frame2.setSize(1280, 720);
    frame2.setSourceSize(1280, 720);
    frame1.setInstanceNum(2);
    frame2.transformation = tr2;

    auto mat1inv = tr1.getMatrixInv();
    auto mat2 = tr2.getMatrix();

    auto mat3 = matmul(mat2, matmul(intr2, matmul(intr1inv, mat1inv)));

    dai::Point2f pt(222, 333);
    auto pt1 = frame1.remapPointBetweenFrames(pt, frame1, frame2);
    auto pt2 = frame2.remapPointBetweenFrames(pt1, frame2, frame1);

    auto ptref = matvecmul(mat3, {pt.x, pt.y});

    REQUIRE_THAT(ptref[0], Catch::Matchers::WithinAbs(pt1.x, 0.01));
    REQUIRE_THAT(ptref[1], Catch::Matchers::WithinAbs(pt1.y, 0.01));

    REQUIRE_THAT(pt.x, Catch::Matchers::WithinAbs(pt2.x, 0.01));
}

// -----------------------------------------------------------------------------
// transformationCompositionOrder
// Purpose:
//   Verifies correct ordering and combination of ImgTransformation operations.
//   A sequence of crop → flip → padding → rotation → scale must still allow
//   round-trip point mapping (point → source → point). Confirms transform
//   composition math is correct and stable across mixed operations.
// -----------------------------------------------------------------------------
TEST_CASE("transformationCompositionOrder") {
    dai::ImgFrame f;
    f.setSize(1920, 1080);
    f.setSourceSize(1920, 1080);
    f.transformation = dai::ImgTransformation(1920, 1080);

    // Apply in this order:
    f.transformation.addCrop(100, 200, 1000, 500);
    f.transformation.addFlipHorizontal();
    f.transformation.addPadding(10, 20, 30, 40);
    f.transformation.addRotation(17, dai::Point2f(600, 300));
    f.transformation.addScale(1.25f, 0.75f);

    // 🔹 Sync ImgFrame size with transformation size
    {
        auto [tw, th] = f.transformation.getSize();
        f.setSize(static_cast<unsigned>(tw), static_cast<unsigned>(th));
    }

    REQUIRE(f.validateTransformations());

    dai::Point2f p{300, 400};
    auto p1 = f.remapPointToSource(p);
    auto p2 = f.remapPointFromSource(p1);

    REQUIRE_THAT(p2.x, Catch::Matchers::WithinAbs(p.x, 0.01f));
    REQUIRE_THAT(p2.y, Catch::Matchers::WithinAbs(p.y, 0.01f));
}

// -----------------------------------------------------------------------------
// doubleRotation
// Purpose:
//   Ensures numerical stability and correctness when transformations undo
//   each other. Rotating by +30° then -30° about the same center should yield
//   an identity effect. Round-trip point mapping should return the input point
//   (within tolerance). Confirms rotation-inverse math works properly.
// -----------------------------------------------------------------------------
TEST_CASE("doubleRotation") {
    dai::ImgFrame f;
    f.setSourceSize(1920, 1080);
    f.setSize(1920, 1080);
    f.transformation = dai::ImgTransformation(1920, 1080);

    f.transformation.addRotation(30, {960, 540});
    f.transformation.addRotation(-30, {960, 540});

    REQUIRE(f.validateTransformations());

    dai::Point2f p{100, 200};
    auto back = f.remapPointFromSource(f.remapPointToSource(p));

    REQUIRE_THAT(back.x, Catch::Matchers::WithinAbs(p.x, 0.1));
    REQUIRE_THAT(back.y, Catch::Matchers::WithinAbs(p.y, 0.1));
}

// -----------------------------------------------------------------------------
// flipRotateFlip
// Purpose:
//   Tests complex symmetry relationships. A flip → rotation → flip sequence
//   should behave as a rotation around a mirrored frame. Round-trip point
//   mapping must still return original point. This verifies correct handling
//   of transforms with sign inversions (flips) and rotation combined.
// -----------------------------------------------------------------------------
TEST_CASE("flipRotateFlip") {
    dai::ImgFrame f;
    f.setSourceSize(1920, 1080);
    f.setSize(1920, 1080);
    f.transformation = dai::ImgTransformation(1920, 1080);

    f.transformation.addFlipHorizontal();
    f.transformation.addRotation(90, {960, 540});
    f.transformation.addFlipHorizontal();

    REQUIRE(f.validateTransformations());

    dai::Point2f p{300, 400};
    auto p1 = f.remapPointToSource(p);
    auto p2 = f.remapPointFromSource(p1);

    REQUIRE_THAT(p2.x, Catch::Matchers::WithinAbs(p.x, 0.01));
    REQUIRE_THAT(p2.y, Catch::Matchers::WithinAbs(p.y, 0.01));
}

// -----------------------------------------------------------------------------
// Purpose:
//  Compares the custom getOuterRotatedRect implementation against OpenCV's
//  minAreaRect to ensure they produce similar results.
// -----------------------------------------------------------------------------
TEST_CASE("Get outer rect opencv comparison") {
    for(auto i = 0u; i < 10000u; ++i) {
        // Generate random rect
        float x = static_cast<float>(rand() % 1000);
        float y = static_cast<float>(rand() % 1000);
        float w = static_cast<float>(rand() % 500 + 1);
        float h = static_cast<float>(rand() % 500 + 1);
        float angle = static_cast<float>(rand() % 360);
        std::vector<std::array<float, 2>> pointsArr;
        std::vector<cv::Point2f> cvPointsArr;
        dai::RotatedRect rr{dai::Point2f{x + w / 2.0f, y + h / 2.0f}, dai::Size2f{w, h}, angle};
        for(const auto& p : rr.getPoints()) {
            pointsArr.push_back({p.x, p.y});
            cvPointsArr.emplace_back(p.x, p.y);
        }
        auto rrImpl = dai::impl::getOuterRotatedRect(pointsArr);
        auto rrCv = cv::minAreaRect(cvPointsArr);
        while(rrCv.angle >= 90.f) {
            rrCv.angle -= 90.f;
            std::swap(rrCv.size.width, rrCv.size.height);
        }
        REQUIRE_THAT(rrImpl.center.x, Catch::Matchers::WithinAbs(rrCv.center.x, 0.01));
        REQUIRE_THAT(rrImpl.center.y, Catch::Matchers::WithinAbs(rrCv.center.y, 0.01));
        REQUIRE_THAT(rrImpl.size.width, Catch::Matchers::WithinAbs(rrCv.size.width, 0.01));
        REQUIRE_THAT(rrImpl.size.height, Catch::Matchers::WithinAbs(rrCv.size.height, 0.01));
        REQUIRE_THAT(rrImpl.angle, Catch::Matchers::WithinAbs(rrCv.angle, 0.01));
    }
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

    CHECK_FALSE(transformation.getSrcMaskPt(0, 0));     // the empty crop has no size, also at the origin
    CHECK_FALSE(transformation.getSrcMaskPt(100, 50));  // inside the sensor
    CHECK_FALSE(transformation.getSrcMaskPt(240, 50));  // inside the padding crop
    CHECK_FALSE(transformation.getDstMaskPt(0, 0));
    CHECK_FALSE(transformation.getDstMaskPt(70, 25));  // output centre
}

TEST_CASE("ImageManip source crops map to sensor pixels", "[ImageManip][ImgTransformation]") {
    // A 400x300 frame of an 800x600 sensor, cropped at (100, 50) with size 200x100, which is (200, 100) with size 400x200 on the sensor
    dai::ImgFrame frame;
    frame.setWidth(400);
    frame.setHeight(300);
    frame.setType(dai::ImgFrame::Type::GRAY8);
    dai::ImageManipConfig config;
    config.addCrop(100, 50, 200, 100);
    dai::impl::ImageManipOperations<dai::impl::_ImageManipMemory, dai::impl::ColorChangeH, dai::impl::WarpH> manip(dai::ImageManipProperties{});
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
    {"binned", 320, 240, {{{400, 0, 173.5f}, {0, 450, 109.5f}, {0, 0, 1}}}, 48, 40, 160, 120, 1.0f, 0.5f},
    {"cropped and binned", 256, 192, {{{400, 0, 153.5f}, {0, 450, 97.5f}, {0, 0, 1}}}, 28, 28, 160, 120, 1.0f, 0.5f},
    {"2x4 binning", 320, 120, {{{400, 0, 173.5f}, {0, 225, 54.75f}, {0, 0, 1}}}, 48, 20, 160, 60, 1.0f, 1.0f},
}};

const GeometryMatrix OUTPUT_INTRINSICS = {{{400, 0, 125.5f}, {0, 225, 34.75f}, {0, 0, 1}}};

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

TEST_CASE("Calibrated crops and binning preserve physical ray projections", "[calibration-geometry]") {
    const auto index = GENERATE(0, 1, 2, 3, 4);
    const auto& reference = CALIBRATION_REFERENCES[index];
    CAPTURE(reference.name);
    const auto source = makeCalibrationReference(reference, dai::CameraModel::Perspective);
    const auto fullSensor = makeCalibrationReference(CALIBRATION_REFERENCES.front(), dai::CameraModel::Perspective);
    auto output = source;
    output.addCrop(reference.cropX, reference.cropY, reference.cropWidth, reference.cropHeight);
    // A pure pixel crop translates the principal point and preserves focal lengths.
    CHECK(output.getIntrinsicMatrix()[0][0] == reference.intrinsics[0][0]);
    CHECK(output.getIntrinsicMatrix()[1][1] == reference.intrinsics[1][1]);
    output.addScale(reference.scaleX, reference.scaleY);
    CHECK(output.getDistortionModel() == source.getDistortionModel());
    CHECK(output.getDistortionCoefficients() == source.getDistortionCoefficients());
    CHECK(output.getExtrinsics().isEqualExtrinsics(source.getExtrinsics()));
    checkOutputIntrinsics(output);

    // Independently calculated projections: k1=0.1, followed by the physical
    // sensor crop (96,80,320,240) and a nonuniform resize to 160x60.
    const std::array<dai::Point3f, 4> points = {{{-200, -100, 1000}, {-100, -50, 500}, {0, 0, 1000}, {50, -25, 1000}}};
    const std::array<dai::Point2f, 4> expected = {{{45.1f, 12.1375f}, {45.1f, 12.1375f}, {125.5f, 34.75f}, {145.50625f, 29.123242f}}};
    for(size_t i = 0; i < points.size(); ++i) {
        const auto projected = output.project3DPoint(points[i]);
        CHECK(projected.x == Catch::Approx(expected[i].x).margin(1e-3f));
        CHECK(projected.y == Catch::Approx(expected[i].y).margin(1e-3f));
        // Cross-reference remapping must also work when the source calibration
        // grid differs from the full-sensor frame's grid.
        const auto sensorPixel = fullSensor.project3DPoint(points[i]);
        const auto remapped = fullSensor.remapPointTo(output, sensorPixel);
        CHECK(remapped.x == Catch::Approx(expected[i].x).margin(1e-3f));
        CHECK(remapped.y == Catch::Approx(expected[i].y).margin(1e-3f));
    }
}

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
        packet.fd = -1;  // Inline transport payload, not shared-memory backing.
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

        // In 400x300 scaled space, crop is [100..300] x [50..150] -> in 800x600 source space, [200..600] x [100..300].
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
