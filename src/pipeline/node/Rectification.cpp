#include "depthai/pipeline/node/Rectification.hpp"

#include <array>
#include <chrono>
#include <string>
#include <vector>

#include "common/Extrinsics.hpp"
#include "common/ImgTransformations.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/BsplineUtils.hpp"
#include "utility/ImgFrameView.hpp"
#include "utility/matrixOps.hpp"

#if defined(DEPTHAI_HAVE_OPENCV_SUPPORT)
    #include <opencv2/calib3d.hpp>
    #include <opencv2/core.hpp>
#endif

namespace dai {
namespace node {

Rectification& Rectification::setOutputSize(uint32_t width, uint32_t height) {
    properties.outputWidth = width;
    properties.outputHeight = height;
    return *this;
}

void Rectification::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
}

bool Rectification::runOnHost() const {
    return runOnHostVar;
}

#if !defined(DEPTHAI_HAVE_OPENCV_SUPPORT)
void Rectification::run() {
    throw std::runtime_error("Rectification node requires OpenCV support to run. Please enable OpenCV support in your build configuration.");
}
#else   // DEPTHAI_HAVE_OPENCV_SUPPORT

namespace {

cv::Mat vecToCvMat(int rows, int cols, int type, const std::vector<float>& orig) {
    cv::Mat cvMat = cv::Mat(rows, cols, type);
    memcpy(cvMat.data, orig.data(), orig.size() * sizeof(orig[0]));
    return cvMat;
}

cv::Mat arrayToCvMat(int rows, int cols, int type, const std::array<std::array<float, 3>, 3>& orig) {
    cv::Mat cvMat = cv::Mat(rows, cols, type);
    memcpy(cvMat.data, orig.data(), orig.size() * sizeof(orig[0]));
    return cvMat;
}

std::pair<cv::Mat, cv::Mat> computeRectificationMatrices(cv::Mat M1, cv::Mat d1, cv::Mat M2, cv::Mat d2, cv::Size imageSize, cv::Mat R, cv::Mat T) {
    cv::Mat R1, R2, P1, P2, Q;
    cv::Mat _cv_M1, _cv_M2, _cv_d1, _cv_d2, _cv_R, _cv_T;
    M1.convertTo(_cv_M1, CV_64FC1);
    M2.convertTo(_cv_M2, CV_64FC1);
    d1.convertTo(_cv_d1, CV_64FC1);
    d2.convertTo(_cv_d2, CV_64FC1);
    R.convertTo(_cv_R, CV_64FC1);
    T.convertTo(_cv_T, CV_64FC1);
    _cv_T = _cv_T.t();

    cv::stereoRectify(
        _cv_M1, _cv_d1, _cv_M2, _cv_d2, imageSize, _cv_R, _cv_T, R1, R2, P1, P2, Q);  // todo expose alpha param to user for increased fov, maybe flags?

    cv::Mat cv_R1, cv_R2;
    R1.convertTo(cv_R1, CV_32FC1);
    R2.convertTo(cv_R2, CV_32FC1);

    return std::make_pair(cv_R1, cv_R2);
}

void bsplineRectifyMap(const BsplineCameraCalibration& lens, const cv::Mat& rotation, const cv::Mat& targetK, cv::Size size, cv::Mat& mapX, cv::Mat& mapY) {
    cv::Mat rotation64, targetK64;
    rotation.convertTo(rotation64, CV_64F);
    targetK.convertTo(targetK64, CV_64F);
    const cv::Matx33d rectifiedToRaw = cv::Matx33d(cv::Mat((targetK64 * rotation64).inv()));
    mapX.create(size, CV_32FC1);
    mapY.create(size, CV_32FC1);
    for(int y = 0; y < size.height; ++y) {
        for(int x = 0; x < size.width; ++x) {
            const cv::Vec3d ray = rectifiedToRaw * cv::Vec3d(x, y, 1);
            const auto pixel = utility::projectBspline(lens, {{ray[0], ray[1], ray[2]}});
            mapX.at<float>(y, x) = static_cast<float>(pixel[0]);
            mapY.at<float>(y, x) = static_cast<float>(pixel[1]);
        }
    }
}

BsplineCameraCalibration inputLens(const CalibrationHandler& calibration, const ImgFrame& frame) {
    const auto socket = static_cast<CameraBoardSocket>(frame.getInstanceNum());
    const auto lens = calibration.getBsplineCameraCalibration(
        socket, frame.transformation.getIntrinsicMatrix(), static_cast<int>(frame.getWidth()), static_cast<int>(frame.getHeight()));
    if(!lens) throw std::runtime_error("BSPLINE rectification selected but camera " + std::to_string(static_cast<int>(socket)) + " has no B-spline lens model");
    return *lens;
}

std::string matToString(const cv::Mat& mat) {
    std::ostringstream oss;
    oss << mat;
    return oss.str();
}

}  // namespace

std::vector<std::vector<float> > applyRectificationMatrix(const dai::Extrinsics& extrinsics, const cv::Mat& rectificationMatrix) {
    cv::Mat rectificationMatrixInv;
    cv::invert(rectificationMatrix, rectificationMatrixInv);
    std::array<std::array<float, 3>, 3> arrayR1Inv = dai::matrix::cvMatToMatrix3x3(rectificationMatrixInv);
    std::array<std::array<float, 3>, 3> inputRotationMatrix = dai::matrix::vectorMatrixToMatrix3x3(extrinsics.getRotationMatrix());

    return dai::matrix::matrix3x3ToVectorMatrix(dai::matrix::matMul(inputRotationMatrix, arrayR1Inv));
}

dai::ImgTransformation createRectifiedImgTransformation(const dai::Extrinsics& extrinsics,
                                                        const cv::Mat& cvIntrinsicMatrix,
                                                        uint32_t outputWidth,
                                                        uint32_t outputHeight) {
    dai::ImgTransformation outputImgTransformation;
    outputImgTransformation.setSourceSize(outputWidth, outputHeight);  // Rectified frame is a new camera: source size equals output size
    outputImgTransformation.setSize(outputWidth, outputHeight);
    outputImgTransformation.setIntrinsicMatrix(dai::matrix::cvMatToMatrix3x3(cvIntrinsicMatrix));
    outputImgTransformation.setExtrinsics(extrinsics);
    outputImgTransformation.setDistortionCoefficients({});
    return outputImgTransformation;
}

void Rectification::run() {
    auto& logger = pimpl->logger;
    using namespace std::chrono;
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");
    if(runOnHost()) {
        auto platformDevice = device ? device : getParentPipeline().getDefaultDevice();
        if(platformDevice && platformDevice->getPlatform() != Platform::RVC4) {
            throw std::runtime_error("Rectification node is only supported on RVC4 platform");
        }
    }

    bool initialized = false;
    cv::Mat cv_rectificationMap1X, cv_rectificationMap1Y;
    cv::Mat cv_rectificationMap2X, cv_rectificationMap2Y;

    cv::Mat cv_targetCameraMatrix1, cv_targetCameraMatrix2;
    std::array<std::array<float, 3>, 3> targetM1, targetM2;
    dai::ImgTransformation output1ImgTransformation;
    dai::ImgTransformation output2ImgTransformation;
    dai::ImgTransformation previousInput1Transformation;
    dai::ImgTransformation previousInput2Transformation;
    while(mainLoop()) {
        auto tAbsoluteBeginning = steady_clock::now();
        std::shared_ptr<dai::ImgFrame> input1Frame;
        std::shared_ptr<dai::ImgFrame> input2Frame;
        {
            auto blockEvent = this->inputBlockEvent();
            input1Frame = input1.get<dai::ImgFrame>();
            input2Frame = input2.get<dai::ImgFrame>();
        }
        auto tGotInput = steady_clock::now();
        uint32_t output1FrameWidth;
        uint32_t output1FrameHeight;
        uint32_t output2FrameWidth;
        uint32_t output2FrameHeight;

        if(properties.outputWidth.has_value() && properties.outputHeight.has_value()) {
            output1FrameWidth = properties.outputWidth.value();
            output1FrameHeight = properties.outputHeight.value();
            output2FrameWidth = properties.outputWidth.value();
            output2FrameHeight = properties.outputHeight.value();
        } else {
            output1FrameWidth = input1Frame->getWidth();
            output1FrameHeight = input1Frame->getHeight();
            output2FrameWidth = input2Frame->getWidth();
            output2FrameHeight = input2Frame->getHeight();
        }

        if(!previousInput1Transformation.isEqualTransformation(input1Frame->transformation)
           || !previousInput2Transformation.isEqualTransformation(input2Frame->transformation)) {
            initialized = false;
        }

        if(!initialized) {
            dai::ImgTransformation input1ImgTransformation = input1Frame->transformation;
            dai::ImgTransformation input2ImgTransformation = input2Frame->transformation;

            auto M1 = input1Frame->transformation.getIntrinsicMatrix();
            auto M2 = input2Frame->transformation.getIntrinsicMatrix();

            auto cv_M1 = arrayToCvMat(3, 3, CV_32FC1, M1);
            auto cv_M2 = arrayToCvMat(3, 3, CV_32FC1, M2);

            auto d1 = input1Frame->transformation.getDistortionCoefficients();
            auto d2 = input2Frame->transformation.getDistortionCoefficients();

            auto cv_d1 = vecToCvMat(1, d1.size(), CV_32FC1, d1);
            auto cv_d2 = vecToCvMat(1, d2.size(), CV_32FC1, d2);

            const auto extrinsics = input1Frame->transformation.getExtrinsicsTransformationMatrixTo(input2Frame->transformation);
            const auto R = dai::matrix::getRotationMatrixFromProjection4x4(extrinsics);
            const auto cv_R = arrayToCvMat(3, 3, CV_32FC1, R);
            const std::vector<float> T = {extrinsics[0][3], extrinsics[1][3], extrinsics[2][3]};
            const auto cv_T = vecToCvMat(1, 3, CV_32FC1, T);

            cv::Mat cv_R1, cv_R2;
            cv::Size imageSize = cv::Size(input1Frame->getWidth(), input1Frame->getHeight());
            std::tie(cv_R1, cv_R2) = computeRectificationMatrices(cv_M1, cv_d1, cv_M2, cv_d2, imageSize, cv_R, cv_T);

            targetM1 = M1;
            targetM2 = M2;

            if(properties.outputWidth.has_value() && properties.outputHeight.has_value()) {
                auto scale1X = static_cast<float>(output1FrameWidth) / static_cast<float>(input1Frame->getWidth());
                auto scale1Y = static_cast<float>(output1FrameHeight) / static_cast<float>(input1Frame->getHeight());
                auto scale2X = static_cast<float>(output2FrameWidth) / static_cast<float>(input2Frame->getWidth());
                auto scale2Y = static_cast<float>(output2FrameHeight) / static_cast<float>(input2Frame->getHeight());
                input1ImgTransformation.addScale(scale1X, scale1Y);
                input2ImgTransformation.addScale(scale2X, scale2Y);

                targetM1 = input1ImgTransformation.getIntrinsicMatrix();
                targetM2 = input2ImgTransformation.getIntrinsicMatrix();
            }

            targetM2 = targetM1;  // TODO alignment target

            auto cv_targetCameraMatrix1 = arrayToCvMat(3, 3, CV_32FC1, targetM1);
            auto cv_targetCameraMatrix2 = arrayToCvMat(3, 3, CV_32FC1, targetM2);

            if(properties.enableRectification == false) {
                cv_R1 = cv::Mat::eye(3, 3, CV_32FC1);
                cv_R2 = cv::Mat::eye(3, 3, CV_32FC1);
                cv_d1 = cv::Mat::zeros(1, d1.size(), CV_32FC1);
                cv_d2 = cv::Mat::zeros(1, d2.size(), CV_32FC1);
            }

            dai::Extrinsics output1Extrinsics = input1ImgTransformation.getExtrinsics();
            dai::Extrinsics output2Extrinsics = input2ImgTransformation.getExtrinsics();
            output1Extrinsics.rotationMatrix = applyRectificationMatrix(output1Extrinsics, cv_R1);
            output2Extrinsics.rotationMatrix = applyRectificationMatrix(output2Extrinsics, cv_R2);

            if(properties.enableRectification && properties.rectificationModel == RectificationModel::BSPLINE) {
                const auto calibration = [&] {
                    auto pipeline = getParentPipeline();
                    if(pipeline.isCalibrationDataAvailable()) return pipeline.getCalibrationData();
    #ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
                    if(device) return device->getCalibration();
    #endif
                    throw std::runtime_error("BSPLINE rectification needs the calibration of the pipeline or device");
                }();
                bsplineRectifyMap(inputLens(calibration, *input1Frame),
                                  cv_R1,
                                  cv_targetCameraMatrix1,
                                  cv::Size(output1FrameWidth, output1FrameHeight),
                                  cv_rectificationMap1X,
                                  cv_rectificationMap1Y);
                bsplineRectifyMap(inputLens(calibration, *input2Frame),
                                  cv_R2,
                                  cv_targetCameraMatrix2,
                                  cv::Size(output2FrameWidth, output2FrameHeight),
                                  cv_rectificationMap2X,
                                  cv_rectificationMap2Y);
            } else {
                cv::initUndistortRectifyMap(cv_M1,
                                            cv_d1,
                                            cv_R1,
                                            cv_targetCameraMatrix1,
                                            cv::Size(output1FrameWidth, output1FrameHeight),
                                            CV_32FC1,
                                            cv_rectificationMap1X,
                                            cv_rectificationMap1Y);
                cv::initUndistortRectifyMap(cv_M2,
                                            cv_d2,
                                            cv_R2,
                                            cv_targetCameraMatrix2,
                                            cv::Size(output2FrameWidth, output2FrameHeight),
                                            CV_32FC1,
                                            cv_rectificationMap2X,
                                            cv_rectificationMap2Y);
            }

            output1ImgTransformation = createRectifiedImgTransformation(output1Extrinsics, cv_targetCameraMatrix1, output1FrameWidth, output1FrameHeight);
            output2ImgTransformation = createRectifiedImgTransformation(output2Extrinsics, cv_targetCameraMatrix2, output2FrameWidth, output2FrameHeight);

            logger->debug("R = {}", matToString(cv_R));
            logger->debug("T = {}", matToString(cv_T));
            logger->debug("M1 = {}", matToString(cv_M1));
            logger->debug("M2 = {}", matToString(cv_M2));
            logger->debug("R1 = {}", matToString(cv_R1));
            logger->debug("R2 = {}", matToString(cv_R2));
            logger->debug("TARGET_MATRIX1 = {}", matToString(cv_targetCameraMatrix1));
            logger->debug("TARGET_MATRIX2 = {}", matToString(cv_targetCameraMatrix2));

            initialized = true;
            previousInput1Transformation = input1Frame->transformation;
            previousInput2Transformation = input2Frame->transformation;
        }

        std::shared_ptr<dai::ImgFrame> rectifiedFrame1 = std::make_shared<dai::ImgFrame>();
        size_t frameSize1 = output1FrameWidth * output1FrameHeight;
        rectifiedFrame1->setData(std::vector<uint8_t>(frameSize1));

        rectifiedFrame1->setMetadata(*input1Frame);
        rectifiedFrame1->setWidth(output1FrameWidth);
        rectifiedFrame1->setHeight(output1FrameHeight);
        rectifiedFrame1->sourceFb.width = output1FrameWidth;
        rectifiedFrame1->sourceFb.height = output1FrameHeight;
        rectifiedFrame1->setType(dai::ImgFrame::Type::RAW8);
        rectifiedFrame1->fb.stride = rectifiedFrame1->fb.width * rectifiedFrame1->getBytesPerPixel();

        std::shared_ptr<dai::ImgFrame> rectifiedFrame2 = std::make_shared<dai::ImgFrame>();

        size_t frameSize2 = output2FrameWidth * output2FrameHeight;
        rectifiedFrame2->setData(std::vector<uint8_t>(frameSize2));

        rectifiedFrame2->setMetadata(*input2Frame);
        rectifiedFrame2->setWidth(output2FrameWidth);
        rectifiedFrame2->setHeight(output2FrameHeight);
        rectifiedFrame2->sourceFb.width = output2FrameWidth;
        rectifiedFrame2->sourceFb.height = output2FrameHeight;
        rectifiedFrame2->setType(dai::ImgFrame::Type::RAW8);
        rectifiedFrame2->fb.stride = rectifiedFrame2->fb.width * rectifiedFrame2->getBytesPerPixel();

        const auto grayInput = [](const cv::Mat& input) {
            if(input.channels() != 3) return input;
            cv::Mat gray;
            cv::cvtColor(input, gray, cv::COLOR_BGR2GRAY);
            return gray;
        };
        const cv::Mat cv_input1 = grayInput(utility::getCvFrameView(*input1Frame));
        const cv::Mat cv_input2 = grayInput(utility::getCvFrameView(*input2Frame));

        cv::remap(
            cv_input1, rectifiedFrame1->getFrame(), cv_rectificationMap1X, cv_rectificationMap1Y, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
        cv::remap(
            cv_input2, rectifiedFrame2->getFrame(), cv_rectificationMap2X, cv_rectificationMap2Y, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));

        rectifiedFrame1->transformation = output1ImgTransformation;
        rectifiedFrame2->transformation = output2ImgTransformation;

        auto tProcessed = steady_clock::now();
        {
            auto blockEvent = this->outputBlockEvent();
            output1.send(rectifiedFrame1);
            output2.send(rectifiedFrame2);

            passthrough1.send(input1Frame);
            passthrough2.send(input2Frame);
        }
        auto tAbsoluteEnd = steady_clock::now();
        this->logTiming(logger, tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);
    }
}
#endif  // DEPTHAI_HAVE_OPENCV_SUPPORT

}  // namespace node
}  // namespace dai
