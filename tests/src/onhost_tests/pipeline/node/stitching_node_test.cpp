#include <algorithm>
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <chrono>
#include <cmath>
#include <depthai/pipeline/Pipeline.hpp>
#include <depthai/pipeline/datatype/ImgFrame.hpp>
#include <depthai/pipeline/node/ImgDetectionsFilter.hpp>
#include <depthai/pipeline/node/Stitching.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <utility>
#include <vector>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

constexpr int VIEW_WIDTH = 640;
constexpr int VIEW_HEIGHT = 480;
constexpr double FOCAL = 600.0;

/**
 * Render the view a pinhole camera with the given yaw would see of a distant scene, so that the
 * resulting images are related by a pure rotation and can be stitched with the panorama model.
 */
cv::Mat renderView(const cv::Mat& scene, double yawDegrees) {
    cv::Mat viewIntrinsics = (cv::Mat_<double>(3, 3) << FOCAL, 0, VIEW_WIDTH / 2.0, 0, FOCAL, VIEW_HEIGHT / 2.0, 0, 0, 1);
    cv::Mat sceneIntrinsics = (cv::Mat_<double>(3, 3) << FOCAL, 0, scene.cols / 2.0, 0, FOCAL, scene.rows / 2.0, 0, 0, 1);

    const double yaw = yawDegrees * CV_PI / 180.0;
    cv::Mat rotation = (cv::Mat_<double>(3, 3) << std::cos(yaw), 0, std::sin(yaw), 0, 1, 0, -std::sin(yaw), 0, std::cos(yaw));

    cv::Mat view;
    cv::warpPerspective(
        scene, view, sceneIntrinsics * rotation * viewIntrinsics.inv(), cv::Size(VIEW_WIDTH, VIEW_HEIGHT), cv::INTER_LINEAR | cv::WARP_INVERSE_MAP);
    return view;
}

std::shared_ptr<dai::ImgFrame> toFrame(const cv::Mat& image, int64_t sequenceNum) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setCvFrame(image, dai::ImgFrame::Type::BGR888i);
    frame->setSequenceNum(sequenceNum);
    frame->setTimestamp(std::chrono::steady_clock::now());
    return frame;
}

dai::ImgTransformation calibratedTransformation(double yawDegrees,
                                                const std::string& originDeviceId = "reference-device",
                                                std::vector<float> distortionCoefficients = {},
                                                double rigPitchDegrees = 0.0) {
    const double yaw = yawDegrees * CV_PI / 180.0;
    const double pitch = rigPitchDegrees * CV_PI / 180.0;
    const double cosYaw = std::cos(yaw);
    const double sinYaw = std::sin(yaw);
    const double cosPitch = std::cos(pitch);
    const double sinPitch = std::sin(pitch);
    const std::vector<std::vector<float>> rotation = {
        {static_cast<float>(cosYaw), 0.0f, static_cast<float>(sinYaw)},
        {static_cast<float>(sinPitch * sinYaw), static_cast<float>(cosPitch), static_cast<float>(-sinPitch * cosYaw)},
        {static_cast<float>(-cosPitch * sinYaw), static_cast<float>(sinPitch), static_cast<float>(cosPitch * cosYaw)},
    };
    // Deliberately different centers: calibrated panorama mode must ignore translation.
    dai::Extrinsics extrinsics(rotation, {static_cast<float>(yawDegrees), 50.0f, -25.0f}, dai::CameraBoardSocket::CAM_A);
    extrinsics.toDeviceId = originDeviceId;
    const std::array<std::array<float, 3>, 3> intrinsics = {
        {{static_cast<float>(FOCAL), 0.0f, VIEW_WIDTH / 2.0f}, {0.0f, static_cast<float>(FOCAL), VIEW_HEIGHT / 2.0f}, {0.0f, 0.0f, 1.0f}}};
    return {VIEW_WIDTH, VIEW_HEIGHT, intrinsics, dai::CameraModel::Perspective, std::move(distortionCoefficients), extrinsics};
}

std::shared_ptr<dai::ImgFrame> toCalibratedFrame(const cv::Mat& image, double yawDegrees, int64_t sequenceNum, double rigPitchDegrees = 0.0) {
    auto frame = toFrame(image, sequenceNum);
    frame->getTransformation() = calibratedTransformation(yawDegrees, "reference-device", {}, rigPitchDegrees);
    return frame;
}

std::shared_ptr<dai::ImgFrame> composeCalibratedPanorama(const std::vector<cv::Mat>& images,
                                                         const std::vector<double>& yaws,
                                                         const std::vector<double>& pitches,
                                                         dai::CameraModel cameraModel,
                                                         dai::node::Stitching::SeamFinder seamFinder = dai::node::Stitching::SeamFinder::NONE) {
    REQUIRE(images.size() == yaws.size());
    REQUIRE(images.size() == pitches.size());

    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>()->build(images.size());
    stitching->setUseInputCalibration(true);
    stitching->setCameraModel(cameraModel);
    stitching->setSeamFinder(seamFinder);
    stitching->setSyncThreshold(std::chrono::seconds(1));

    std::vector<std::shared_ptr<dai::InputQueue>> inputs;
    inputs.reserve(images.size());
    for(size_t i = 0; i < images.size(); ++i) {
        inputs.push_back(stitching->inputs["input" + std::to_string(i)].createInputQueue());
    }
    auto output = stitching->out.createOutputQueue();

    std::vector<std::shared_ptr<dai::ImgFrame>> inputFrames;
    std::vector<std::vector<uint8_t>> originalPixels;
    pipeline.start();
    for(size_t i = 0; i < images.size(); ++i) {
        auto frame = toCalibratedFrame(images[i], yaws[i], 1, pitches[i]);
        const auto pixels = frame->getData();
        originalPixels.emplace_back(pixels.begin(), pixels.end());
        inputFrames.push_back(frame);
        inputs[i]->send(frame);
    }
    bool timedOut = false;
    auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
    pipeline.stop();

    REQUIRE_FALSE(timedOut);
    REQUIRE(panorama != nullptr);
    for(size_t i = 0; i < inputFrames.size(); ++i) {
        REQUIRE(std::equal(originalPixels[i].begin(), originalPixels[i].end(), inputFrames[i]->getData().begin()));
    }
    return panorama;
}

cv::Mat composeCalibratedCylindricalPanorama(const std::vector<cv::Mat>& images, const std::vector<double>& yaws, const std::vector<double>& pitches) {
    return composeCalibratedPanorama(images, yaws, pitches, dai::CameraModel::Cylindrical)->getCvFrame();
}

double rotationAngleDegrees(const dai::Extrinsics& extrinsics) {
    REQUIRE(extrinsics.hasValidRotationMatrix());
    const auto& rotation = extrinsics.rotationMatrix;
    const double trace = rotation[0][0] + rotation[1][1] + rotation[2][2];
    const double cosine = std::clamp((trace - 1.0) / 2.0, -1.0, 1.0);
    return std::acos(cosine) * 180.0 / CV_PI;
}

/// Pixel a direction in the virtual camera frame projects to, following the projection formulas documented for dai::CameraModel.
cv::Point2d projectDirection(const dai::ImgTransformation& transformation, const cv::Vec3d& direction) {
    const auto intrinsics = transformation.getIntrinsicMatrix();
    const double fx = intrinsics[0][0];
    const double fy = intrinsics[1][1];
    const double cx = intrinsics[0][2];
    const double cy = intrinsics[1][2];
    const double x = direction[0];
    const double y = direction[1];
    const double z = direction[2];
    switch(transformation.getDistortionModel()) {
        case dai::CameraModel::Perspective:
            return {fx * x / z + cx, fy * y / z + cy};
        case dai::CameraModel::Cylindrical:
            return {fx * std::atan2(x, z) + cx, fy * y / std::sqrt(x * x + z * z) + cy};
        case dai::CameraModel::Equirectangular:
            return {fx * std::atan2(x, z) + cx, fy * std::asin(y / cv::norm(direction)) + cy};
        default:
            FAIL("Unexpected camera model " << dai::toString(transformation.getDistortionModel()));
            return {};
    }
}

/// Direction with the given yaw about the Y axis, rising by `slope` per unit of horizontal distance.
cv::Vec3d rayAt(double yawDegrees, double slope) {
    const double yaw = yawDegrees * CV_PI / 180.0;
    return {std::sin(yaw), slope, std::cos(yaw)};
}

void requireSizeMatches(const dai::ImgTransformation& transformation, const dai::ImgFrame& frame) {
    REQUIRE(transformation.isValid());
    REQUIRE(transformation.getSize() == std::make_pair(static_cast<size_t>(frame.getWidth()), static_cast<size_t>(frame.getHeight())));
    REQUIRE(transformation.getSourceSize() == transformation.getSize());
}

}  // namespace

TEST_CASE("Stitching rejects fewer than two inputs", "[Stitching]") {
    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>();

    REQUIRE_THROWS(stitching->build(1));
}

TEST_CASE("Stitching stitches calibrated panoramas by default", "[Stitching]") {
    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>();

    REQUIRE(stitching->getMode() == dai::node::Stitching::Mode::PANORAMA);
    REQUIRE(stitching->getUseInputCalibration());
}

TEST_CASE("Stitching uses input calibration to compose a cylindrical panorama", "[Stitching]") {
    const std::vector<double> yaws = {-15.0, 0.0, 15.0};
    const std::vector<cv::Mat> featurelessViews = {
        cv::Mat(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, cv::Scalar(40, 60, 80)),
        cv::Mat(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, cv::Scalar(80, 60, 40)),
        cv::Mat(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, cv::Scalar(60, 80, 40)),
    };

    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>()->build(featurelessViews.size());
    stitching->setUseInputCalibration(true);
    stitching->setCameraModel(dai::CameraModel::Cylindrical);
    stitching->setSeamFinder(dai::node::Stitching::SeamFinder::NONE);
    stitching->setSyncThreshold(std::chrono::seconds(1));
    REQUIRE(stitching->getUseInputCalibration());

    std::vector<std::shared_ptr<dai::InputQueue>> inputQueues;
    for(size_t i = 0; i < featurelessViews.size(); ++i) {
        inputQueues.push_back(stitching->inputs["input" + std::to_string(i)].createInputQueue());
    }
    auto output = stitching->out.createOutputQueue();

    pipeline.start();
    for(size_t i = 0; i < featurelessViews.size(); ++i) {
        inputQueues[i]->send(toCalibratedFrame(featurelessViews[i], yaws[i], 11));
    }

    bool timedOut = false;
    auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
    pipeline.stop();

    REQUIRE_FALSE(timedOut);
    REQUIRE(panorama != nullptr);
    REQUIRE(panorama->getSequenceNum() == 11);
    REQUIRE(panorama->getWidth() > static_cast<unsigned int>(VIEW_WIDTH));
    REQUIRE(panorama->getWidth() < static_cast<unsigned int>(2 * VIEW_WIDTH));
    REQUIRE(panorama->getHeight() >= static_cast<unsigned int>(VIEW_HEIGHT * 0.95));
    REQUIRE(panorama->getHeight() <= static_cast<unsigned int>(VIEW_HEIGHT));
}

TEST_CASE("Calibrated cylindrical panorama uses the mean camera Y axis", "[Stitching]") {
    const std::vector<double> yaws = {-30.0, -15.0, 0.0, 15.0, 30.0};
    const std::vector<double> levelRigPitches = {-10.0, -5.0, 0.0, 5.0, 10.0};
    const std::vector<double> pitchedRigPitches = {10.0, 15.0, 20.0, 25.0, 30.0};
    const std::vector<cv::Mat> views = {
        cv::Mat(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, cv::Scalar(20, 40, 60)),
        cv::Mat(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, cv::Scalar(50, 70, 90)),
        cv::Mat(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, cv::Scalar(80, 100, 120)),
        cv::Mat(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, cv::Scalar(110, 130, 150)),
        cv::Mat(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, cv::Scalar(140, 160, 180)),
    };

    const auto levelRig = composeCalibratedCylindricalPanorama(views, yaws, levelRigPitches);
    const auto pitchedRig = composeCalibratedCylindricalPanorama(views, yaws, pitchedRigPitches);

    // These symmetric pitch offsets have mean Y aligned with panorama Y. OpenCV determines the
    // cylindrical canvas from a variable ROI, so only require non-empty, bounded geometry here.
    REQUIRE_FALSE(levelRig.empty());
    REQUIRE(levelRig.cols <= static_cast<int>(views.size()) * VIEW_WIDTH);
    REQUIRE(levelRig.rows <= static_cast<int>(views.size()) * VIEW_HEIGHT);
    REQUIRE(pitchedRig.size() == levelRig.size());
    const double meanAbsoluteDifference = cv::norm(pitchedRig, levelRig, cv::NORM_L1) / static_cast<double>(pitchedRig.total() * pitchedRig.channels());
    REQUIRE(meanAbsoluteDifference < 1e-3);

    // The virtual camera reports the tilt: its Y axis is the mean input Y axis, 20 degrees off the destination frame
    const auto pitched = composeCalibratedPanorama(views, yaws, pitchedRigPitches, dai::CameraModel::Cylindrical);
    const auto& rotation = pitched->getTransformation().getExtrinsics().rotationMatrix;
    REQUIRE(rotation.size() == 3);
    const double tilt = 20.0 * CV_PI / 180.0;
    REQUIRE_THAT(rotation[0][1], WithinAbs(0.0, 1e-4));
    REQUIRE_THAT(rotation[1][1], WithinAbs(std::cos(tilt), 1e-4));
    REQUIRE_THAT(rotation[2][1], WithinAbs(std::sin(tilt), 1e-4));
}

TEST_CASE("Calibrated panorama describes the virtual camera that rendered it", "[Stitching]") {
    const std::vector<double> yaws = {-15.0, 0.0, 15.0};
    const std::vector<double> pitches = {0.0, 0.0, 0.0};
    const std::vector<cv::Vec3b> colors = {{40, 60, 80}, {80, 60, 40}, {60, 80, 40}};
    std::vector<cv::Mat> views;
    for(const auto& color : colors) views.emplace_back(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, color);

    const auto check = [&](dai::CameraModel cameraModel) {
        const auto panorama = composeCalibratedPanorama(views, yaws, pitches, cameraModel);
        const auto& transformation = panorama->getTransformation();
        requireSizeMatches(transformation, *panorama);
        REQUIRE(transformation.getDistortionModel() == cameraModel);
        REQUIRE(transformation.getDistortionCoefficients().empty());

        // The inputs share one focal length, which becomes the radius of the projection surface
        const auto intrinsics = transformation.getIntrinsicMatrix();
        REQUIRE_THAT(intrinsics[0][0], WithinAbs(FOCAL, 1e-3));
        REQUIRE_THAT(intrinsics[1][1], WithinAbs(FOCAL, 1e-3));

        // Expressed in the destination frame of the inputs, looking along its Z axis from the mean of the input centers
        const auto extrinsics = transformation.getExtrinsics();
        REQUIRE(extrinsics.toCameraSocket == dai::CameraBoardSocket::CAM_A);
        REQUIRE(extrinsics.toDeviceId == "reference-device");
        REQUIRE(rotationAngleDegrees(extrinsics) < 1e-3);
        const auto translation = extrinsics.getTranslationVector(false, dai::LengthUnit::CENTIMETER);
        REQUIRE_THAT(translation[0], WithinAbs(0.0, 1e-3));
        REQUIRE_THAT(translation[1], WithinAbs(50.0, 1e-3));
        REQUIRE_THAT(translation[2], WithinAbs(-25.0, 1e-3));

        // Directions only the outer inputs see project onto their colors, so the intrinsics place the content correctly
        const auto image = panorama->getCvFrame();
        const auto sample = [&](const cv::Vec3d& direction) {
            const auto pixel = projectDirection(transformation, direction);
            const cv::Point rounded(static_cast<int>(std::lround(pixel.x)), static_cast<int>(std::lround(pixel.y)));
            REQUIRE(rounded.x >= 0);
            REQUIRE(rounded.x < image.cols);
            REQUIRE(rounded.y >= 0);
            REQUIRE(rounded.y < image.rows);
            return image.at<cv::Vec3b>(rounded);
        };
        REQUIRE(sample(rayAt(-35.0, 0.0)) == colors[0]);
        REQUIRE(sample(rayAt(-35.0, 0.3)) == colors[0]);
        REQUIRE(sample(rayAt(35.0, 0.0)) == colors[2]);
        REQUIRE(sample(rayAt(35.0, -0.3)) == colors[2]);
    };

    SECTION("cylindrical") {
        check(dai::CameraModel::Cylindrical);
    }
    SECTION("equirectangular") {
        check(dai::CameraModel::Equirectangular);
    }
    SECTION("perspective") {
        check(dai::CameraModel::Perspective);
    }
}

TEST_CASE("Stitching rejects camera models it cannot warp onto", "[Stitching]") {
    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>()->build(2);
    REQUIRE(stitching->getCameraModel() == dai::CameraModel::Equirectangular);
    REQUIRE_THROWS_AS(stitching->setCameraModel(dai::CameraModel::Fisheye), std::invalid_argument);
    REQUIRE_THROWS_AS(stitching->setCameraModel(dai::CameraModel::RadialDivision), std::invalid_argument);
    REQUIRE(stitching->getCameraModel() == dai::CameraModel::Equirectangular);
    stitching->setCameraModel(dai::CameraModel::Perspective);
    REQUIRE(stitching->getCameraModel() == dai::CameraModel::Perspective);
}

TEST_CASE("Calibrated panorama directly copies overlapping inputs", "[Stitching]") {
    const cv::Vec3b firstColor(20, 40, 60);
    const cv::Vec3b secondColor(180, 200, 220);
    const cv::Mat firstImage(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, firstColor);
    const cv::Mat secondImage(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, secondColor);

    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>()->build(2);
    stitching->setUseInputCalibration(true);
    stitching->setCameraModel(dai::CameraModel::Cylindrical);
    stitching->setSeamFinder(dai::node::Stitching::SeamFinder::NONE);
    stitching->setSyncThreshold(std::chrono::seconds(1));

    auto firstInput = stitching->inputs["input0"].createInputQueue();
    auto secondInput = stitching->inputs["input1"].createInputQueue();
    auto output = stitching->out.createOutputQueue();

    pipeline.start();
    firstInput->send(toCalibratedFrame(firstImage, 0.0, 12));
    secondInput->send(toCalibratedFrame(secondImage, 0.0, 12));

    bool timedOut = false;
    auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
    pipeline.stop();

    REQUIRE_FALSE(timedOut);
    REQUIRE(panorama != nullptr);
    const auto result = panorama->getCvFrame();
    REQUIRE(result.at<cv::Vec3b>(result.rows / 2, result.cols / 2) == secondColor);
}

TEST_CASE("Calibrated panorama composes 16-bit inputs", "[Stitching]") {
    const cv::Mat image(VIEW_HEIGHT, VIEW_WIDTH, CV_16UC3, cv::Scalar::all(100));
    for(const auto seamFinder : {dai::node::Stitching::SeamFinder::NONE, dai::node::Stitching::SeamFinder::VORONOI}) {
        dai::Pipeline pipeline(false);
        auto stitching = pipeline.create<dai::node::Stitching>()->build(2);
        stitching->setUseInputCalibration(true);
        stitching->setCameraModel(dai::CameraModel::Cylindrical);
        stitching->setSeamFinder(seamFinder);
        stitching->setSyncThreshold(std::chrono::seconds(1));
        auto firstInput = stitching->inputs["input0"].createInputQueue();
        auto secondInput = stitching->inputs["input1"].createInputQueue();
        auto output = stitching->out.createOutputQueue();

        pipeline.start();
        for(const auto& [input, yaw] : {std::make_pair(firstInput, -20.0), std::make_pair(secondInput, 20.0)}) {
            auto frame = toCalibratedFrame(cv::Mat(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3), yaw, 1);
            frame->setCvFrame(image, dai::ImgFrame::Type::RGB161616);
            input->send(frame);
        }
        bool timedOut = false;
        auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
        pipeline.stop();

        REQUIRE_FALSE(timedOut);
        REQUIRE(panorama != nullptr);
        const auto result = panorama->getCvFrame();
        REQUIRE(result.at<cv::Vec3b>(result.rows / 2, result.cols / 2) == cv::Vec3b(100, 100, 100));
    }
}

TEST_CASE("Calibrated panorama blends overlapping inputs when seam finding is enabled", "[Stitching]") {
    const cv::Vec3b firstColor(20, 40, 60);
    const cv::Vec3b secondColor(180, 200, 220);
    const cv::Mat firstImage(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, firstColor);
    const cv::Mat secondImage(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, secondColor);

    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>()->build(2);
    stitching->setUseInputCalibration(true);
    stitching->setCameraModel(dai::CameraModel::Cylindrical);
    stitching->setSeamFinder(dai::node::Stitching::SeamFinder::GRAPHCUT_COLOR);
    stitching->setSyncThreshold(std::chrono::seconds(1));

    auto firstInput = stitching->inputs["input0"].createInputQueue();
    auto secondInput = stitching->inputs["input1"].createInputQueue();
    auto output = stitching->out.createOutputQueue();

    pipeline.start();
    firstInput->send(toCalibratedFrame(firstImage, 0.0, 14));
    secondInput->send(toCalibratedFrame(secondImage, 0.0, 14));

    bool timedOut = false;
    auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
    pipeline.stop();

    REQUIRE_FALSE(timedOut);
    REQUIRE(panorama != nullptr);
    const auto result = panorama->getCvFrame();
    const auto center = result.at<cv::Vec3b>(result.rows / 2, result.cols / 2);
    REQUIRE(center != firstColor);
    REQUIRE(center != secondColor);
}

TEST_CASE("Calibrated panorama matches the exposure of overlapping inputs", "[Stitching]") {
    const cv::Mat scene = cv::imread(KITCHEN_IMAGE_PATH);
    REQUIRE(!scene.empty());
    const std::vector<double> yaws = {-10.0, 10.0};
    const std::vector<double> pitches = {0.0, 0.0};
    const std::vector<cv::Mat> views = {renderView(scene, yaws[0]), renderView(scene, yaws[1])};
    cv::Mat darker;
    cv::multiply(views[1], cv::Scalar(0.6, 0.7, 0.8), darker);

    const auto edgeRatio = [](const cv::Mat& panorama) {
        const int edge = panorama.cols * 15 / 100;
        const auto mean = [&](int x) {
            const cv::Mat part = panorama(cv::Rect(x, 0, edge, panorama.rows));
            cv::Mat gray;
            cv::cvtColor(part, gray, cv::COLOR_BGR2GRAY);
            return cv::mean(part, gray > 0);
        };
        const cv::Scalar left = mean(0);
        const cv::Scalar right = mean(panorama.cols - edge);
        return cv::Vec3d(right[0] / left[0], right[1] / left[1], right[2] / left[2]);
    };
    const auto compose = [&](const std::vector<cv::Mat>& images) {
        return composeCalibratedPanorama(images, yaws, pitches, dai::CameraModel::Cylindrical, dai::node::Stitching::SeamFinder::GRAPHCUT_COLOR)->getCvFrame();
    };

    const cv::Vec3d reference = edgeRatio(compose(views));
    const cv::Vec3d compensated = edgeRatio(compose({views[0], darker}));
    for(int channel = 0; channel < 3; ++channel) {
        REQUIRE_THAT(compensated[channel], WithinRel(reference[channel], 0.05));
    }
}

TEST_CASE("Calibrated cylindrical panorama masks inputs crossing the wrap boundary", "[Stitching]") {
    const cv::Vec3b referenceColor(20, 80, 140);
    const cv::Vec3b wrappedColor(180, 100, 40);
    const cv::Mat referenceImage(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, referenceColor);
    const cv::Mat wrappedImage(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, wrappedColor);

    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>()->build(2);
    stitching->setUseInputCalibration(true);
    stitching->setCameraModel(dai::CameraModel::Cylindrical);
    stitching->setSeamFinder(dai::node::Stitching::SeamFinder::NONE);
    stitching->setSyncThreshold(std::chrono::seconds(1));

    auto referenceInput = stitching->inputs["input0"].createInputQueue();
    auto wrappedInput = stitching->inputs["input1"].createInputQueue();
    auto output = stitching->out.createOutputQueue();

    pipeline.start();
    referenceInput->send(toCalibratedFrame(referenceImage, 0.0, 13));
    wrappedInput->send(toCalibratedFrame(wrappedImage, 170.0, 13));

    bool timedOut = false;
    auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
    pipeline.stop();

    REQUIRE_FALSE(timedOut);
    REQUIRE(panorama != nullptr);
    const auto result = panorama->getCvFrame();
    REQUIRE(result.at<cv::Vec3b>(result.rows / 2, result.cols / 2) == referenceColor);
}

TEST_CASE("Calibrated panorama rejects camera geometry changes after preparation", "[Stitching]") {
    const cv::Mat image(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, cv::Scalar(40, 60, 80));

    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>()->build(2);
    stitching->setUseInputCalibration(true);
    stitching->setSyncThreshold(std::chrono::seconds(1));

    auto firstInput = stitching->inputs["input0"].createInputQueue();
    auto secondInput = stitching->inputs["input1"].createInputQueue();
    auto output = stitching->out.createOutputQueue();

    pipeline.start();
    firstInput->send(toCalibratedFrame(image, -10.0, 20));
    secondInput->send(toCalibratedFrame(image, 10.0, 20));

    bool timedOut = false;
    auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(panorama != nullptr);

    firstInput->send(toCalibratedFrame(image, -10.0, 21));
    secondInput->send(toCalibratedFrame(image, 15.0, 21));
    panorama = output->get<dai::ImgFrame>(std::chrono::milliseconds(200), timedOut);
    pipeline.stop();

    REQUIRE(timedOut);
    REQUIRE(panorama == nullptr);
}

TEST_CASE("Calibrated panorama rejects distorted inputs", "[Stitching]") {
    const cv::Mat image(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, cv::Scalar(40, 60, 80));

    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>()->build(2);
    stitching->setUseInputCalibration(true);
    stitching->setSyncThreshold(std::chrono::seconds(1));

    auto firstInput = stitching->inputs["input0"].createInputQueue();
    auto secondInput = stitching->inputs["input1"].createInputQueue();
    auto output = stitching->out.createOutputQueue();

    auto distorted = toCalibratedFrame(image, 10.0, 30);
    distorted->getTransformation() = calibratedTransformation(10.0, "reference-device", {0.1f, 0.0f, 0.0f, 0.0f});

    pipeline.start();
    firstInput->send(toCalibratedFrame(image, -10.0, 30));
    secondInput->send(distorted);

    bool timedOut = false;
    auto panorama = output->get<dai::ImgFrame>(std::chrono::milliseconds(200), timedOut);
    pipeline.stop();

    REQUIRE(timedOut);
    REQUIRE(panorama == nullptr);
}

TEST_CASE("Calibrated panorama rejects inputs with different destination origins", "[Stitching]") {
    const cv::Mat image(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, cv::Scalar(40, 60, 80));

    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>()->build(2);
    stitching->setUseInputCalibration(true);
    stitching->setSeamFinder(dai::node::Stitching::SeamFinder::NONE);
    stitching->setSyncThreshold(std::chrono::seconds(1));

    auto firstInput = stitching->inputs["input0"].createInputQueue();
    auto secondInput = stitching->inputs["input1"].createInputQueue();
    auto output = stitching->out.createOutputQueue();

    pipeline.start();
    firstInput->send(toCalibratedFrame(image, -10.0, 0));
    auto mismatched = toCalibratedFrame(image, 10.0, 0);
    auto mismatchedTransformation = calibratedTransformation(10.0);
    auto mismatchedExtrinsics = mismatchedTransformation.getExtrinsics();
    SECTION("device ID") {
        mismatchedExtrinsics.toDeviceId = "different-device";
    }
    SECTION("camera socket") {
        mismatchedExtrinsics.toCameraSocket = dai::CameraBoardSocket::CAM_B;
    }
    mismatchedTransformation.setExtrinsics(mismatchedExtrinsics);
    mismatched->getTransformation() = mismatchedTransformation;
    secondInput->send(mismatched);

    bool timedOut = false;
    auto panorama = output->get<dai::ImgFrame>(std::chrono::milliseconds(200), timedOut);
    REQUIRE(timedOut);
    REQUIRE(panorama == nullptr);

    firstInput->send(toCalibratedFrame(image, -10.0, 1));
    secondInput->send(toCalibratedFrame(image, 10.0, 1));
    panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(panorama != nullptr);
    REQUIRE(panorama->getSequenceNum() == 1);

    firstInput->send(toCalibratedFrame(image, -10.0, 2));
    auto changedOrigin = toCalibratedFrame(image, 10.0, 2);
    auto changedTransformation = calibratedTransformation(10.0, "changed-after-preparation");
    changedOrigin->getTransformation() = changedTransformation;
    secondInput->send(changedOrigin);
    panorama = output->get<dai::ImgFrame>(std::chrono::milliseconds(200), timedOut);
    pipeline.stop();

    REQUIRE(timedOut);
    REQUIRE(panorama == nullptr);
}

TEST_CASE("Stitching combines three rotated views into a wider panorama", "[Stitching]") {
    const cv::Mat scene = cv::imread(KITCHEN_IMAGE_PATH);
    REQUIRE(!scene.empty());

    const std::vector<cv::Mat> views = {renderView(scene, -15.0), renderView(scene, 0.0), renderView(scene, 15.0)};

    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>()->build(views.size());
    stitching->setUseInputCalibration(false);
    stitching->setCameraModel(dai::CameraModel::Cylindrical);
    stitching->setEstimationFrames(1);
    stitching->setSyncThreshold(std::chrono::seconds(1));

    std::vector<std::shared_ptr<dai::InputQueue>> inputQueues;
    for(size_t i = 0; i < views.size(); ++i) {
        inputQueues.push_back(stitching->inputs["input" + std::to_string(i)].createInputQueue());
    }
    auto output = stitching->out.createOutputQueue();

    pipeline.start();
    for(size_t i = 0; i < views.size(); ++i) {
        inputQueues[i]->send(toFrame(views[i], 0));
    }

    bool timedOut = false;
    auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
    REQUIRE_FALSE(timedOut);
    pipeline.stop();

    REQUIRE(panorama != nullptr);
    REQUIRE(panorama->getType() == dai::ImgFrame::Type::BGR888i);
    // A panorama of three views 15 degrees apart is wider than a single view, but a degenerate
    // registration blows the canvas up to many times the view size
    REQUIRE(panorama->getWidth() > static_cast<unsigned int>(VIEW_WIDTH));
    REQUIRE(panorama->getWidth() < static_cast<unsigned int>(2 * VIEW_WIDTH));
    REQUIRE(panorama->getHeight() > static_cast<unsigned int>(VIEW_HEIGHT * 3 / 4));
}

TEST_CASE("Registered panorama describes the virtual camera through its first input", "[Stitching]") {
    const cv::Mat scene = cv::imread(KITCHEN_IMAGE_PATH);
    REQUIRE(!scene.empty());

    const std::vector<double> yaws = {-15.0, 0.0, 15.0};
    std::vector<cv::Mat> views;
    for(const auto yaw : yaws) views.push_back(renderView(scene, yaw));

    const auto stitch = [&](bool calibratedInputs) {
        dai::Pipeline pipeline(false);
        auto stitching = pipeline.create<dai::node::Stitching>()->build(views.size());
        stitching->setUseInputCalibration(false);
        stitching->setCameraModel(dai::CameraModel::Cylindrical);
        stitching->setEstimationFrames(1);
        stitching->setSyncThreshold(std::chrono::seconds(1));

        std::vector<std::shared_ptr<dai::InputQueue>> inputQueues;
        for(size_t i = 0; i < views.size(); ++i) {
            inputQueues.push_back(stitching->inputs["input" + std::to_string(i)].createInputQueue());
        }
        auto output = stitching->out.createOutputQueue();

        pipeline.start();
        for(size_t i = 0; i < views.size(); ++i) {
            inputQueues[i]->send(calibratedInputs ? toCalibratedFrame(views[i], yaws[i], 0) : toFrame(views[i], 0));
        }

        bool timedOut = false;
        auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
        REQUIRE_FALSE(timedOut);
        pipeline.stop();
        REQUIRE(panorama != nullptr);

        const auto& transformation = panorama->getTransformation();
        requireSizeMatches(transformation, *panorama);
        REQUIRE(transformation.getDistortionModel() == dai::CameraModel::Cylindrical);
        // The registration recovers the focal length the views were rendered with
        REQUIRE_THAT(transformation.getIntrinsicMatrix()[0][0], WithinRel(FOCAL, 0.15));
        return panorama;
    };

    SECTION("inputs without extrinsics are related to the first input's camera") {
        const auto extrinsics = stitch(false)->getTransformation().getExtrinsics();
        REQUIRE(extrinsics.toCameraSocket == dai::CameraBoardSocket::AUTO);
        REQUIRE(extrinsics.toDeviceId.empty());
        // The first input looks 15 degrees away from the middle of the panorama
        REQUIRE_THAT(rotationAngleDegrees(extrinsics), WithinAbs(15.0, 2.0));
        const auto translation = extrinsics.getTranslationVector(false, dai::LengthUnit::CENTIMETER);
        REQUIRE(translation == std::vector<float>{0.0f, 0.0f, 0.0f});
    }

    SECTION("inputs with extrinsics put the panorama in their destination frame") {
        const auto extrinsics = stitch(true)->getTransformation().getExtrinsics();
        REQUIRE(extrinsics.toCameraSocket == dai::CameraBoardSocket::CAM_A);
        REQUIRE(extrinsics.toDeviceId == "reference-device");
        // The first input's extrinsics undo its 15 degree yaw, so the panorama looks along the destination Z axis from its center
        REQUIRE(rotationAngleDegrees(extrinsics) < 2.0);
        const auto translation = extrinsics.getTranslationVector(false, dai::LengthUnit::CENTIMETER);
        REQUIRE_THAT(translation[0], WithinAbs(-15.0, 1e-3));
        REQUIRE_THAT(translation[1], WithinAbs(50.0, 1e-3));
        REQUIRE_THAT(translation[2], WithinAbs(-25.0, 1e-3));
    }
}

TEST_CASE("Stitching rejects panoramas larger than the configured canvas", "[Stitching]") {
    const cv::Mat scene = cv::imread(KITCHEN_IMAGE_PATH);
    REQUIRE(!scene.empty());

    const std::vector<cv::Mat> views = {renderView(scene, -6.0), renderView(scene, 6.0)};

    for(const bool continuous : {false, true}) {
        CAPTURE(continuous);
        dai::Pipeline pipeline(false);
        auto stitching = pipeline.create<dai::node::Stitching>()->build(views.size());
        stitching->setUseInputCalibration(false);
        stitching->setContinuous(continuous);
        stitching->setEstimationFrames(1);
        stitching->setMaxPanoramaSize(320, 240);
        stitching->setSyncThreshold(std::chrono::seconds(1));

        std::vector<std::shared_ptr<dai::InputQueue>> inputQueues;
        for(size_t i = 0; i < views.size(); ++i) {
            inputQueues.push_back(stitching->inputs["input" + std::to_string(i)].createInputQueue());
        }
        auto output = stitching->out.createOutputQueue();

        pipeline.start();
        for(size_t i = 0; i < views.size(); ++i) {
            inputQueues[i]->send(toFrame(views[i], 0));
        }

        bool timedOut = false;
        auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
        pipeline.stop();
        pipeline.wait();

        REQUIRE(timedOut);
        REQUIRE(panorama == nullptr);
    }
}

TEST_CASE("Stitching re-estimates every frame when continuous", "[Stitching]") {
    const cv::Mat scene = cv::imread(KITCHEN_IMAGE_PATH);
    REQUIRE(!scene.empty());

    const std::vector<cv::Mat> views = {renderView(scene, -6.0), renderView(scene, 6.0)};

    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>()->build(views.size());
    stitching->setUseInputCalibration(false);
    stitching->setContinuous(true);
    stitching->setSyncThreshold(std::chrono::seconds(1));

    std::vector<std::shared_ptr<dai::InputQueue>> inputQueues;
    for(size_t i = 0; i < views.size(); ++i) {
        inputQueues.push_back(stitching->inputs["input" + std::to_string(i)].createInputQueue());
    }
    auto output = stitching->out.createOutputQueue();

    pipeline.start();
    for(size_t i = 0; i < views.size(); ++i) {
        inputQueues[i]->send(toFrame(views[i], 7));
    }

    bool timedOut = false;
    auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
    REQUIRE_FALSE(timedOut);
    pipeline.stop();

    REQUIRE(panorama != nullptr);
    REQUIRE(panorama->getWidth() > static_cast<unsigned int>(VIEW_WIDTH));
    REQUIRE(panorama->getWidth() < static_cast<unsigned int>(2 * VIEW_WIDTH));
    // Metadata comes from the first input
    REQUIRE(panorama->getSequenceNum() == 7);
    // The default spherical surface is an equirectangular camera
    requireSizeMatches(panorama->getTransformation(), *panorama);
    REQUIRE(panorama->getTransformation().getDistortionModel() == dai::CameraModel::Equirectangular);
}

TEST_CASE("Stitching reuses the selected transform once the estimation frames are consumed", "[Stitching]") {
    const cv::Mat scene = cv::imread(KITCHEN_IMAGE_PATH);
    REQUIRE(!scene.empty());

    const std::vector<cv::Mat> views = {renderView(scene, -6.0), renderView(scene, 6.0)};
    // Views the transform is deliberately not estimated for, to show it is no longer re-estimated
    const std::vector<cv::Mat> unseenViews = {renderView(scene, -10.0), renderView(scene, 10.0)};
    constexpr uint32_t ESTIMATION_FRAMES = 2;
    constexpr int64_t NUM_GROUPS = 4;

    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>()->build(views.size());
    stitching->setUseInputCalibration(false);
    stitching->setContinuous(false);
    stitching->setEstimationFrames(ESTIMATION_FRAMES);
    stitching->setSyncThreshold(std::chrono::seconds(1));

    std::vector<std::shared_ptr<dai::InputQueue>> inputQueues;
    for(size_t i = 0; i < views.size(); ++i) {
        inputQueues.push_back(stitching->inputs["input" + std::to_string(i)].createInputQueue());
    }
    auto output = stitching->out.createOutputQueue();

    pipeline.start();

    unsigned int fixedWidth = 0;
    std::optional<dai::ImgTransformation> fixedView;
    for(int64_t group = 0; group < NUM_GROUPS; ++group) {
        const bool panoramaExpected = group + 1 >= ESTIMATION_FRAMES;
        // Once the transform is fixed, images the node never estimated on still get warped by it
        const auto& groupViews = group == NUM_GROUPS - 1 ? unseenViews : views;
        for(size_t i = 0; i < groupViews.size(); ++i) {
            inputQueues[i]->send(toFrame(groupViews[i], group));
        }

        if(!panoramaExpected) continue;
        bool timedOut = false;
        auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(panorama != nullptr);
        REQUIRE(panorama->getSequenceNum() == group);

        if(fixedWidth == 0) {
            fixedWidth = panorama->getWidth();
            fixedView = panorama->getTransformation();
            requireSizeMatches(*fixedView, *panorama);
        } else {
            REQUIRE(panorama->getWidth() == fixedWidth);
            REQUIRE(panorama->getTransformation().isEqualTransformation(*fixedView));
        }
    }

    pipeline.stop();
}

TEST_CASE("Stitching rebuilds fixed panorama composition on request", "[Stitching]") {
    const cv::Mat scene = cv::imread(KITCHEN_IMAGE_PATH);
    REQUIRE(!scene.empty());

    const std::vector<cv::Mat> views = {renderView(scene, -6.0), renderView(scene, 6.0)};

    dai::Pipeline pipeline(false);
    auto stitching = pipeline.create<dai::node::Stitching>()->build(views.size());
    stitching->setUseInputCalibration(false);
    stitching->setContinuous(false);
    stitching->setEstimationFrames(1);
    stitching->setSyncThreshold(std::chrono::seconds(1));

    std::vector<std::shared_ptr<dai::InputQueue>> inputQueues;
    for(size_t i = 0; i < views.size(); ++i) {
        inputQueues.push_back(stitching->inputs["input" + std::to_string(i)].createInputQueue());
    }
    auto output = stitching->out.createOutputQueue();

    pipeline.start();
    cv::Size fixedSize;
    for(int64_t group = 0; group < 3; ++group) {
        if(group == 2) stitching->resetTransform();
        for(size_t i = 0; i < views.size(); ++i) {
            inputQueues[i]->send(toFrame(views[i], group));
        }

        bool timedOut = false;
        const auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(panorama != nullptr);
        REQUIRE(panorama->getSequenceNum() == group);
        const cv::Size size(panorama->getWidth(), panorama->getHeight());
        if(group == 0) {
            fixedSize = size;
        } else if(group == 1) {
            REQUIRE(size == fixedSize);
        } else {
            // A fresh ORB registration can differ by a rounding pixel even for the same images.
            REQUIRE(std::abs(size.width - fixedSize.width) <= 1);
            REQUIRE(std::abs(size.height - fixedSize.height) <= 1);
        }
    }
    pipeline.stop();
}

TEST_CASE("Stitching freezes the strongest of multiple estimation candidates", "[Stitching]") {
    const cv::Mat scene = cv::imread(KITCHEN_IMAGE_PATH);
    REQUIRE(!scene.empty());

    const std::vector<cv::Mat> strongViews = {renderView(scene, -6.0), renderView(scene, 6.0)};
    std::vector<cv::Mat> weakViews = {renderView(scene, -18.0), renderView(scene, 18.0)};
    for(auto& view : weakViews) {
        cv::GaussianBlur(view, view, cv::Size(9, 9), 3.0);
    }

    std::optional<cv::Size> selectedSize;
    for(const bool strongFirst : {true, false}) {
        CAPTURE(strongFirst);
        const std::array<const std::vector<cv::Mat>*, 2> candidates = strongFirst ? std::array<const std::vector<cv::Mat>*, 2>{&strongViews, &weakViews}
                                                                                  : std::array<const std::vector<cv::Mat>*, 2>{&weakViews, &strongViews};
        dai::Pipeline pipeline(false);
        auto stitching = pipeline.create<dai::node::Stitching>()->build(strongViews.size());
        stitching->setUseInputCalibration(false);
        stitching->setCameraModel(dai::CameraModel::Perspective);
        stitching->setContinuous(false);
        stitching->setEstimationFrames(2);
        stitching->setSyncThreshold(std::chrono::seconds(1));

        std::vector<std::shared_ptr<dai::InputQueue>> inputQueues;
        for(size_t i = 0; i < strongViews.size(); ++i) {
            inputQueues.push_back(stitching->inputs["input" + std::to_string(i)].createInputQueue());
        }
        auto output = stitching->out.createOutputQueue();

        pipeline.start();
        const auto sendGroup = [&](const std::vector<cv::Mat>& views, int64_t sequenceNum) {
            for(size_t i = 0; i < views.size(); ++i) {
                inputQueues[i]->send(toFrame(views[i], sequenceNum));
            }
        };

        sendGroup(*candidates[0], 0);
        sendGroup(*candidates[1], 1);
        bool timedOut = false;
        const auto selectedPanorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
        REQUIRE_FALSE(timedOut);
        sendGroup(strongViews, 2);
        timedOut = false;
        const auto fixedPanorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
        REQUIRE_FALSE(timedOut);
        pipeline.stop();

        REQUIRE(selectedPanorama != nullptr);
        REQUIRE(fixedPanorama != nullptr);
        REQUIRE(selectedPanorama->getSequenceNum() == 1);
        REQUIRE(fixedPanorama->getSequenceNum() == 2);
        REQUIRE(fixedPanorama->getWidth() == selectedPanorama->getWidth());
        REQUIRE(fixedPanorama->getHeight() == selectedPanorama->getHeight());

        const cv::Size currentSize(selectedPanorama->getWidth(), selectedPanorama->getHeight());
        if(selectedSize.has_value()) {
            // Pinhole composition leaves wave correction disabled, so equivalent registrations can differ by a couple
            // of rounding pixels at the canvas boundary.
            REQUIRE(std::abs(currentSize.width - selectedSize->width) <= 2);
            REQUIRE(std::abs(currentSize.height - selectedSize->height) <= 2);
        } else {
            selectedSize = currentSize;
        }
    }
}

TEST_CASE("Stitching renders all of an input that sees a pole of the sphere", "[Stitching]") {
    const double pitch = GENERATE(-100.0, -80.0, 80.0, 100.0);  // One pole in each half of the input
    CAPTURE(pitch);
    const std::vector<double> yaws = {-5.0, 5.0};
    const cv::Vec3b color(40, 60, 80);
    const std::vector<cv::Mat> views(yaws.size(), cv::Mat(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, color));
    const auto panorama = composeCalibratedPanorama(views, yaws, {pitch, pitch}, dai::CameraModel::Equirectangular);
    const auto pixels = panorama->getCvFrame();
    CHECK(pixels.rows < pixels.cols / 4);                       // Not up to the opposite pole
    CHECK(pixels.cols >= 2 * static_cast<int>(CV_PI * FOCAL));  // The full turn around the pole
    for(const double yaw : yaws) {
        const auto rotation = calibratedTransformation(yaw, "reference-device", {}, pitch).getExtrinsics().rotationMatrix;
        for(int y = 20; y < VIEW_HEIGHT; y += 40) {
            for(int x = 20; x < VIEW_WIDTH; x += 40) {
                const cv::Vec3d ray((x - VIEW_WIDTH / 2.0) / FOCAL, (y - VIEW_HEIGHT / 2.0) / FOCAL, 1.0);
                cv::Vec3d direction;
                for(int row = 0; row < 3; ++row) direction[row] = cv::Vec3d(rotation[row][0], rotation[row][1], rotation[row][2]).dot(ray);
                const cv::Point pixel(projectDirection(panorama->getTransformation(), direction));
                CAPTURE(yaw, x, y, pixel.x, pixel.y, pixels.cols, pixels.rows);
                REQUIRE(cv::Rect(cv::Point(), pixels.size()).contains(pixel));
                CHECK(pixels.at<cv::Vec3b>(pixel) == color);
            }
        }
    }
}

TEST_CASE("ImgDetectionsFilter boxes land on their calibrated panorama image content", "[Stitching][ImgDetectionsFilter]") {
    const std::vector<double> yaws = {-15, 15}, pitches = {0, 0};
    const std::vector<cv::Vec3b> colors = {{40, 60, 80}, {80, 60, 40}};
    const std::vector<cv::Mat> views = {cv::Mat(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, colors[0]), cv::Mat(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, colors[1])};
    for(const auto model : {dai::CameraModel::Perspective, dai::CameraModel::Cylindrical, dai::CameraModel::Equirectangular}) {
        const auto panorama = composeCalibratedPanorama(views, yaws, pitches, model);
        dai::Pipeline pipeline(false);
        auto filter = pipeline.create<dai::node::ImgDetectionsFilter>();
        filter->initialConfig->reference = panorama->getTransformation();
        auto left = filter->inputs["left"].createInputQueue(), right = filter->inputs["right"].createInputQueue();
        auto output = filter->out.createOutputQueue();
        pipeline.start();
        for(std::size_t i = 0; i < 2; ++i) {
            auto detections = std::make_shared<dai::ImgDetections>();
            detections->setTransformation(calibratedTransformation(yaws[i]));
            const auto box =
                dai::RotatedRect(dai::Point2f(i == 0 ? 80.f : 560.f, 240, false), dai::Size2f(40, 60, false), 0).normalize(VIEW_WIDTH, VIEW_HEIGHT);
            detections->detections.emplace_back(box, .9f, static_cast<std::uint32_t>(i));
            (i == 0 ? left : right)->send(detections);
        }
        bool timeout = false;
        const auto result = output->get<dai::ImgDetections>(std::chrono::seconds(2), timeout);
        REQUIRE_FALSE(timeout);
        REQUIRE(result);
        REQUIRE(result->detections.size() == 2);
        const auto image = panorama->getCvFrame();
        for(std::size_t i = 0; i < 2; ++i) {
            const auto center = result->detections[i].getBoundingBox().denormalize(image.cols, image.rows).center;
            REQUIRE(center.x >= 0);
            REQUIRE(center.y >= 0);
            REQUIRE(center.x < image.cols);
            REQUIRE(center.y < image.rows);
            REQUIRE(image.at<cv::Vec3b>(cvRound(center.y), cvRound(center.x)) == colors[i]);
        }
        pipeline.stop();
    }
}

namespace {
std::shared_ptr<dai::ImgFrame> toCalibratedNv12Frame(const cv::Mat& bgr, double yawDegrees, int64_t sequenceNum) {
    cv::Mat i420;
    cv::cvtColor(bgr, i420, cv::COLOR_BGR2YUV_I420);
    const int width = bgr.cols;
    const int height = bgr.rows;
    const int ySize = width * height;
    const int uvWidth = width / 2;
    const int uvHeight = height / 2;
    std::vector<uint8_t> nv12(static_cast<size_t>(ySize + ySize / 2));
    std::memcpy(nv12.data(), i420.data, static_cast<size_t>(ySize));
    const uint8_t* uPlane = i420.data + ySize;
    const uint8_t* vPlane = uPlane + (ySize / 4);
    uint8_t* uvDst = nv12.data() + ySize;
    for(int i = 0; i < uvWidth * uvHeight; ++i) {
        uvDst[i * 2] = uPlane[i];
        uvDst[i * 2 + 1] = vPlane[i];
    }
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setData(std::move(nv12));
    frame->setType(dai::ImgFrame::Type::NV12);
    frame->setSize(width, height);
    frame->setSequenceNum(sequenceNum);
    frame->setTimestamp(std::chrono::steady_clock::now());
    frame->setTransformation(calibratedTransformation(yawDegrees));
    return frame;
}
}  // namespace

TEST_CASE("Stitching decodes multi-camera NV12 inputs cleanly", "[Stitching]") {
    const std::vector<double> yaws = {-15.0, 0.0, 15.0};
    const std::vector<cv::Vec3b> colors = {{40, 60, 80}, {60, 120, 60}, {80, 60, 40}};
    std::vector<cv::Mat> views;
    for(const auto& color : colors) views.emplace_back(VIEW_HEIGHT, VIEW_WIDTH, CV_8UC3, color);

    const auto stitchFrames = [&](bool useNv12) {
        dai::Pipeline pipeline(false);
        auto stitching = pipeline.create<dai::node::Stitching>()->build(views.size());
        stitching->setUseInputCalibration(true);
        stitching->setCameraModel(dai::CameraModel::Cylindrical);
        stitching->setSyncThreshold(std::chrono::seconds(1));

        std::vector<std::shared_ptr<dai::InputQueue>> inputQueues;
        for(size_t i = 0; i < views.size(); ++i) {
            inputQueues.push_back(stitching->inputs["input" + std::to_string(i)].createInputQueue());
        }
        auto output = stitching->out.createOutputQueue();

        pipeline.start();
        for(size_t i = 0; i < views.size(); ++i) {
            const bool sendNv12 = useNv12;
            inputQueues[i]->send(sendNv12 ? toCalibratedNv12Frame(views[i], yaws[i], 3) : toCalibratedFrame(views[i], yaws[i], 3));
        }

        bool timedOut = false;
        auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
        REQUIRE_FALSE(timedOut);
        pipeline.stop();
        REQUIRE(panorama != nullptr);
        REQUIRE(panorama->getType() == dai::ImgFrame::Type::BGR888i);
        REQUIRE(panorama->getSequenceNum() == 3);
        return panorama;
    };

    const auto bgrPano = stitchFrames(false);
    const auto nv12Pano = stitchFrames(true);
    REQUIRE(nv12Pano->getWidth() == bgrPano->getWidth());
    REQUIRE(nv12Pano->getHeight() == bgrPano->getHeight());

    SECTION("mixed NV12 and BGR888i inputs decode sequentially to the same size") {
        dai::Pipeline pipeline(false);
        auto stitching = pipeline.create<dai::node::Stitching>()->build(views.size());
        stitching->setUseInputCalibration(true);
        stitching->setCameraModel(dai::CameraModel::Cylindrical);
        stitching->setSyncThreshold(std::chrono::seconds(1));

        std::vector<std::shared_ptr<dai::InputQueue>> inputQueues;
        for(size_t i = 0; i < views.size(); ++i) {
            inputQueues.push_back(stitching->inputs["input" + std::to_string(i)].createInputQueue());
        }
        auto output = stitching->out.createOutputQueue();

        pipeline.start();
        for(size_t i = 0; i < views.size(); ++i) {
            inputQueues[i]->send(i == 0 ? toCalibratedNv12Frame(views[i], yaws[i], 4) : toCalibratedFrame(views[i], yaws[i], 4));
        }

        bool timedOut = false;
        auto panorama = output->get<dai::ImgFrame>(std::chrono::seconds(2), timedOut);
        REQUIRE_FALSE(timedOut);
        pipeline.stop();
        REQUIRE(panorama != nullptr);
        REQUIRE(panorama->getSequenceNum() == 4);
        REQUIRE(panorama->getWidth() == bgrPano->getWidth());
        REQUIRE(panorama->getHeight() == bgrPano->getHeight());
    }
}
