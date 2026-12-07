#include "depthai/pipeline/node/Rectification.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

#include "common/Extrinsics.hpp"
#include "common/ImgTransformations.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/ImgFrameView.hpp"
#include "utility/RectificationAlpha.hpp"
#include "utility/matrixOps.hpp"

#if defined(DEPTHAI_HAVE_OPENCV_SUPPORT)
    #include <opencv2/calib3d.hpp>
    #include <opencv2/core.hpp>

    #include "pipeline/node/RectificationRemapFrame.hpp"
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

Rectification& Rectification::setBackend(Backend backend) {
    properties.backend = backend;
    return *this;
}

Rectification& Rectification::setAlphaScaling(float alpha) {
    if(!std::isfinite(alpha)) throw std::invalid_argument("Rectification alphaScaling must be finite");
    properties.alphaScaling = alpha;
    return *this;
}

bool Rectification::runOnHost() const {
    return runOnHostVar;
}

void Rectification::remapPair(const RemapFrame& left, const RemapFrame& right, bool) {
    remapFrame(left);
    remapFrame(right);
}

#if !defined(DEPTHAI_HAVE_OPENCV_SUPPORT)
void Rectification::remapFrame(const RemapFrame&) {
    throw std::runtime_error("Rectification node requires OpenCV support");
}

void Rectification::run() {
    throw std::runtime_error("Rectification node requires OpenCV support to run. Please enable OpenCV support in your build configuration.");
}
#else   // DEPTHAI_HAVE_OPENCV_SUPPORT

namespace {

cv::Mat vecToCvMat(int rows, int cols, int type, const std::vector<float>& orig) {
    cv::Mat cvMat = cv::Mat(rows, cols, type);
    if(!orig.empty()) memcpy(cvMat.data, orig.data(), orig.size() * sizeof(orig[0]));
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
        _cv_M1, _cv_d1, _cv_M2, _cv_d2, imageSize, _cv_R, _cv_T, R1, R2, P1, P2, Q);  // Alpha scaling is applied to the target matrix in computeMaps

    cv::Mat cv_R1, cv_R2;
    R1.convertTo(cv_R1, CV_32FC1);
    R2.convertTo(cv_R2, CV_32FC1);

    return std::make_pair(cv_R1, cv_R2);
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

void Rectification::remapFrame(const RemapFrame& frame) {
    const auto& input = frame.input;
    const auto& output = frame.output;
    auto image = utility::getCvFrameView(*input);
    const cv::Rect area(0, 0, output->getWidth(), output->getHeight());
    if(image.channels() == 3 || image.depth() != CV_8U) {
        cv::Mat remapped;
        cv::remap(image, remapped, frame.mapX(area), frame.mapY(area), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
        output->fb.p1Offset = output->fb.p2Offset = output->fb.p3Offset = 0;
        output->setCvFrame(remapped, rectifiedOutputType(input->getType()));
        return;
    }
    output->setData(std::vector<uint8_t>(static_cast<size_t>(output->getWidth()) * output->getHeight()));
    cv::remap(image, output->getFrame(), frame.mapX(area), frame.mapY(area), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
}

namespace {

struct OutputSize {
    uint32_t width = 0;
    uint32_t height = 0;
};

OutputSize outputSize(const RectificationProperties& properties, const ImgFrame& input) {
    if(properties.outputWidth.has_value() && properties.outputHeight.has_value()) return {*properties.outputWidth, *properties.outputHeight};
    return {input.getWidth(), input.getHeight()};
}

struct RectificationMaps {
    bool bypass = false;  // Already rectified at the output size: forward the inputs unchanged
    cv::Mat map1X, map1Y, map2X, map2Y;
    ImgTransformation output1Transformation, output2Transformation;
};

template <typename Logger>
RectificationMaps computeMaps(
    const ImgFrame& input1, const ImgFrame& input2, OutputSize size1, OutputSize size2, const RectificationProperties& properties, const Logger& logger) {
    RectificationMaps maps;
    ImgTransformation input1ImgTransformation = input1.transformation;
    ImgTransformation input2ImgTransformation = input2.transformation;

    auto M1 = input1.transformation.getIntrinsicMatrix();
    auto M2 = input2.transformation.getIntrinsicMatrix();

    auto cv_M1 = arrayToCvMat(3, 3, CV_32FC1, M1);
    auto cv_M2 = arrayToCvMat(3, 3, CV_32FC1, M2);

    auto d1 = input1.transformation.getDistortionCoefficients();
    auto d2 = input2.transformation.getDistortionCoefficients();

    auto cv_d1 = vecToCvMat(1, d1.size(), CV_32FC1, d1);
    auto cv_d2 = vecToCvMat(1, d2.size(), CV_32FC1, d2);

    const auto extrinsics = input1.transformation.getExtrinsicsTransformationMatrixTo(input2.transformation);
    const auto R = dai::matrix::getRotationMatrixFromProjection4x4(extrinsics);
    const auto cv_R = arrayToCvMat(3, 3, CV_32FC1, R);
    const std::vector<float> T = {extrinsics[0][3], extrinsics[1][3], extrinsics[2][3]};
    const auto cv_T = vecToCvMat(1, 3, CV_32FC1, T);

    cv::Mat cv_R1, cv_R2;
    cv::Size imageSize = cv::Size(input1.getWidth(), input1.getHeight());
    std::tie(cv_R1, cv_R2) = computeRectificationMatrices(cv_M1, cv_d1, cv_M2, cv_d2, imageSize, cv_R, cv_T);

    auto targetM1 = M1;
    auto targetM2 = M2;

    if(properties.outputWidth.has_value() && properties.outputHeight.has_value()) {
        input1ImgTransformation.addScale(static_cast<float>(size1.width) / static_cast<float>(input1.getWidth()),
                                         static_cast<float>(size1.height) / static_cast<float>(input1.getHeight()));
        input2ImgTransformation.addScale(static_cast<float>(size2.width) / static_cast<float>(input2.getWidth()),
                                         static_cast<float>(size2.height) / static_cast<float>(input2.getHeight()));

        targetM1 = input1ImgTransformation.getIntrinsicMatrix();
        targetM2 = input2ImgTransformation.getIntrinsicMatrix();
    }

    if(properties.alphaScaling && properties.enableRectification) {
        if(input1ImgTransformation.getDistortionModel() != CameraModel::Perspective
           || input2ImgTransformation.getDistortionModel() != CameraModel::Perspective) {
            throw std::invalid_argument("Rectification alphaScaling requires perspective cameras");
        }
        double worstError = 0;
        const auto camera = impl::rectificationAlphaCameraMatrix(M1,
                                                                 d1,
                                                                 dai::matrix::cvMatToMatrix3x3(cv_R1),
                                                                 input1.getWidth(),
                                                                 input1.getHeight(),
                                                                 M2,
                                                                 d2,
                                                                 dai::matrix::cvMatToMatrix3x3(cv_R2),
                                                                 input2.getWidth(),
                                                                 input2.getHeight(),
                                                                 *properties.alphaScaling,
                                                                 &worstError);
        if(worstError > 16) {  // 4 px; wide lenses converge to about 2 px within the iteration limit and still give correct bounds
            logger->warn("Rectification alpha: inverse distortion did not converge everywhere (residual {} px); alpha bounds may be inaccurate",
                         std::sqrt(worstError));
        }
        cv::Mat target = arrayToCvMat(3, 3, CV_32FC1, camera);
        // (out - 1) / (in - 1), not addScale's out / in: equals evaluating the alpha bounds at the output size.
        target.row(0) *= static_cast<float>(size1.width - 1) / static_cast<float>(input1.getWidth() - 1);
        target.row(1) *= static_cast<float>(size1.height - 1) / static_cast<float>(input1.getHeight() - 1);
        targetM1 = dai::matrix::cvMatToMatrix3x3(target);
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

    const auto identity = cv::Mat::eye(3, 3, CV_32FC1);
    maps.bypass = input1.transformation.getDistortionModel() == dai::CameraModel::Perspective
                  && input2.transformation.getDistortionModel() == dai::CameraModel::Perspective && size1.width == input1.getWidth()
                  && size1.height == input1.getHeight() && size2.width == input2.getWidth() && size2.height == input2.getHeight()
                  && cv::norm(cv_d1, cv::NORM_INF) == 0 && cv::norm(cv_d2, cv::NORM_INF) == 0 && cv::norm(cv_R1, identity, cv::NORM_INF) < 1e-6
                  && cv::norm(cv_R2, identity, cv::NORM_INF) < 1e-6 && cv::norm(cv_M1, cv_targetCameraMatrix1, cv::NORM_INF) == 0
                  && cv::norm(cv_M2, cv_targetCameraMatrix2, cv::NORM_INF) == 0;

    // Built even for a bypass pair: an input whose output type differs (YUV422i) is remapped through these identity maps.
    cv::initUndistortRectifyMap(cv_M1, cv_d1, cv_R1, cv_targetCameraMatrix1, cv::Size(size1.width + 1, size1.height + 1), CV_32FC1, maps.map1X, maps.map1Y);
    cv::initUndistortRectifyMap(cv_M2, cv_d2, cv_R2, cv_targetCameraMatrix2, cv::Size(size2.width + 1, size2.height + 1), CV_32FC1, maps.map2X, maps.map2Y);

    maps.output1Transformation = createRectifiedImgTransformation(output1Extrinsics, cv_targetCameraMatrix1, size1.width, size1.height);
    maps.output2Transformation = createRectifiedImgTransformation(output2Extrinsics, cv_targetCameraMatrix2, size2.width, size2.height);

    logger->debug("R = {}", matToString(cv_R));
    logger->debug("T = {}", matToString(cv_T));
    logger->debug("M1 = {}", matToString(cv_M1));
    logger->debug("M2 = {}", matToString(cv_M2));
    logger->debug("R1 = {}", matToString(cv_R1));
    logger->debug("R2 = {}", matToString(cv_R2));
    logger->debug("TARGET_MATRIX1 = {}", matToString(cv_targetCameraMatrix1));
    logger->debug("TARGET_MATRIX2 = {}", matToString(cv_targetCameraMatrix2));
    return maps;
}

std::shared_ptr<ImgFrame> makeOutputFrame(const ImgFrame& input, OutputSize size) {
    auto output = std::make_shared<ImgFrame>();
    output->setMetadata(input);
    output->setWidth(size.width);
    output->setHeight(size.height);
    output->sourceFb.width = size.width;
    output->sourceFb.height = size.height;
    output->setType(ImgFrame::Type::RAW8);
    output->fb.stride = output->fb.width * output->getBytesPerPixel();
    return output;
}

}  // namespace

void Rectification::run() {
    auto& logger = pimpl->logger;
    using namespace std::chrono;
    if(runOnHostVar && (properties.backend == Backend::GPU || properties.backend == Backend::HW)) {
        logger->warn("Rectification: {} backend is not available on host. Using AUTO instead.", properties.backend == Backend::GPU ? "GPU" : "HW");
    }
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");
    std::optional<RectificationMaps> maps;
    ImgTransformation previousInput1Transformation, previousInput2Transformation;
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
        const auto size1 = outputSize(properties, *input1Frame);
        const auto size2 = outputSize(properties, *input2Frame);

        const bool mapsChanged = !maps || !previousInput1Transformation.isEqualTransformation(input1Frame->transformation)
                                 || !previousInput2Transformation.isEqualTransformation(input2Frame->transformation);
        if(mapsChanged) {
            maps = computeMaps(*input1Frame, *input2Frame, size1, size2, properties, logger);
            previousInput1Transformation = input1Frame->transformation;
            previousInput2Transformation = input2Frame->transformation;
        }

        const auto keepsType = [](const ImgFrame& frame) { return rectifiedOutputType(frame.getType()) == frame.getType(); };
        if(maps->bypass && keepsType(*input1Frame) && keepsType(*input2Frame)) {
            auto blockEvent = this->outputBlockEvent();
            output1.send(input1Frame);
            output2.send(input2Frame);
            passthrough1.send(input1Frame);
            passthrough2.send(input2Frame);
            continue;
        }

        auto rectifiedFrame1 = makeOutputFrame(*input1Frame, size1);
        auto rectifiedFrame2 = makeOutputFrame(*input2Frame, size2);
        remapPair({input1Frame, rectifiedFrame1, maps->map1X, maps->map1Y}, {input2Frame, rectifiedFrame2, maps->map2X, maps->map2Y}, mapsChanged);
        rectifiedFrame1->transformation = maps->output1Transformation;
        rectifiedFrame2->transformation = maps->output2Transformation;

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
