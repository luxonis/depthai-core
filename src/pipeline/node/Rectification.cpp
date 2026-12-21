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
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/DistortionRefinementUtils.hpp"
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

namespace {

float validAlphaScaling(float alpha) {
    if(!std::isfinite(alpha)) throw std::invalid_argument("Rectification alphaScaling must be finite");
    return alpha;
}

}  // namespace

Rectification& Rectification::setOutputSize(uint32_t width, uint32_t height) {
    properties.outputWidth = width;
    properties.outputHeight = height;
    return *this;
}

void Rectification::buildInternal() {
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    sync->setProcessor(ProcessorType::LEON_MSS);  // RVC2: the processor that Rectification runs on

    for(auto* input : {&input1, &input2}) {
        input->setPossibleDatatypes({{DatatypeEnum::ImgFrame, true}});
        input->setBlocking(true);
        input->setMaxSize(4);
    }

    sync->out.link(syncedInputs);
#endif
}

void Rectification::buildStage1() {
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    sync->out.unlink(syncedInputs);
    const bool pairLinked = syncedInputs.isConnected();
    const bool input1Linked = input1.isConnected();
    const bool input2Linked = input2.isConnected();
    if(pairLinked) {
        if(input1Linked || input2Linked) throw std::runtime_error("Rectification: link either 'input1' and 'input2', or 'syncedInputs', not both");
        return;
    }
    sync->out.link(syncedInputs);
    if(input1Linked != input2Linked) {
        throw std::runtime_error(std::string("Rectification requires both 'input1' and 'input2' to be linked; '") + (input1Linked ? "input2" : "input1")
                                 + "' is not");
    }
#endif
}

void Rectification::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    sync->setRunOnHost(runOnHost);
#endif
}

Rectification& Rectification::setBackend(Backend backend) {
    properties.backend = backend;
    return *this;
}

Rectification::Backend Rectification::getBackend() const {
    return properties.backend;
}

Rectification& Rectification::setAlphaScaling(float alpha) {
    properties.alphaScaling = validAlphaScaling(alpha);
    return *this;
}

std::optional<float> Rectification::getAlphaScaling() const {
    return properties.alphaScaling;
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
        output->setCvFrame(remapped, input->getType());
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

using Refinements = std::array<std::optional<DistortionRefinement>, 2>;

void refineMap(const DistortionRefinement& refinement, const std::array<std::array<float, 3>, 3>& intrinsicMatrix, cv::Mat& mapX, cv::Mat& mapY) {
    const utility::DistortionRefinementEvaluator evaluator(refinement, intrinsicMatrix);
    for(int y = 0; y < mapX.rows; ++y) {
        for(int x = 0; x < mapX.cols; ++x) {
            const auto raw = evaluator.refine({{mapX.at<float>(y, x), mapY.at<float>(y, x)}});
            mapX.at<float>(y, x) = static_cast<float>(raw[0]);
            mapY.at<float>(y, x) = static_cast<float>(raw[1]);
        }
    }
}

template <typename Logger>
RectificationMaps computeMaps(const ImgFrame& input1,
                              const ImgFrame& input2,
                              OutputSize size1,
                              OutputSize size2,
                              const RectificationProperties& properties,
                              const Refinements& refinements,
                              const Logger& logger) {
    RectificationMaps maps;
    ImgTransformation input1ImgTransformation = input1.transformation;
    ImgTransformation input2ImgTransformation = input2.transformation;

    auto M1 = input1.transformation.getIntrinsicMatrix();
    auto M2 = input2.transformation.getIntrinsicMatrix();

    auto cv_M1 = dai::matrix::matrix3x3ToCvMat(M1);
    auto cv_M2 = dai::matrix::matrix3x3ToCvMat(M2);

    auto d1 = input1.transformation.getDistortionCoefficients();
    auto d2 = input2.transformation.getDistortionCoefficients();
    impl::requireFiniteCalibration(M1, properties.enableRectification ? d1 : std::vector<float>{});
    impl::requireFiniteCalibration(M2, properties.enableRectification ? d2 : std::vector<float>{});

    auto cv_d1 = dai::matrix::vecToCvMat(d1);
    auto cv_d2 = dai::matrix::vecToCvMat(d2);

    const auto extrinsics = input1.transformation.getExtrinsicsTransformationMatrixTo(input2.transformation);
    const auto R = dai::matrix::getRotationMatrixFromProjection4x4(extrinsics);
    const auto cv_R = dai::matrix::matrix3x3ToCvMat(R);
    const std::vector<float> T = {extrinsics[0][3], extrinsics[1][3], extrinsics[2][3]};
    const auto cv_T = dai::matrix::vecToCvMat(T);

    cv::Mat cv_R1, cv_R2;
    cv::Size imageSize = cv::Size(input1.getWidth(), input1.getHeight());
    std::tie(cv_R1, cv_R2) = dai::matrix::computeRectificationMatrices(cv_M1, cv_d1, cv_M2, cv_d2, imageSize, cv_R, cv_T);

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
                                                                 *properties.alphaScaling);
        cv::Mat target = dai::matrix::matrix3x3ToCvMat(camera);
        target.row(0) *= static_cast<float>(size1.width - 1) / static_cast<float>(input1.getWidth() - 1);
        target.row(1) *= static_cast<float>(size1.height - 1) / static_cast<float>(input1.getHeight() - 1);
        targetM1 = dai::matrix::cvMatToMatrix3x3(target);
    }

    targetM2 = targetM1;  // TODO alignment target

    auto cv_targetCameraMatrix1 = dai::matrix::matrix3x3ToCvMat(targetM1);
    auto cv_targetCameraMatrix2 = dai::matrix::matrix3x3ToCvMat(targetM2);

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
    maps.bypass = !refinements[0] && !refinements[1] && input1.transformation.getDistortionModel() == dai::CameraModel::Perspective
                  && input2.transformation.getDistortionModel() == dai::CameraModel::Perspective && size1.width == input1.getWidth()
                  && size1.height == input1.getHeight() && size2.width == input2.getWidth() && size2.height == input2.getHeight()
                  && cv::norm(cv_d1, cv::NORM_INF) == 0 && cv::norm(cv_d2, cv::NORM_INF) == 0 && cv::norm(cv_R1, identity, cv::NORM_INF) < 1e-6
                  && cv::norm(cv_R2, identity, cv::NORM_INF) < 1e-6 && cv::norm(cv_M1, cv_targetCameraMatrix1, cv::NORM_INF) == 0
                  && cv::norm(cv_M2, cv_targetCameraMatrix2, cv::NORM_INF) == 0;

    if(!maps.bypass) {
        cv::initUndistortRectifyMap(cv_M1, cv_d1, cv_R1, cv_targetCameraMatrix1, cv::Size(size1.width + 1, size1.height + 1), CV_32FC1, maps.map1X, maps.map1Y);
        cv::initUndistortRectifyMap(cv_M2, cv_d2, cv_R2, cv_targetCameraMatrix2, cv::Size(size2.width + 1, size2.height + 1), CV_32FC1, maps.map2X, maps.map2Y);
        if(refinements[0]) refineMap(*refinements[0], M1, maps.map1X, maps.map1Y);
        if(refinements[1]) refineMap(*refinements[1], M2, maps.map2X, maps.map2Y);
    }

    maps.output1Transformation = createRectifiedImgTransformation(output1Extrinsics, cv_targetCameraMatrix1, size1.width, size1.height);
    maps.output2Transformation = createRectifiedImgTransformation(output2Extrinsics, cv_targetCameraMatrix2, size2.width, size2.height);

    logger->debug("R = {}", dai::matrix::matToString(cv_R));
    logger->debug("T = {}", dai::matrix::matToString(cv_T));
    logger->debug("M1 = {}", dai::matrix::matToString(cv_M1));
    logger->debug("M2 = {}", dai::matrix::matToString(cv_M2));
    logger->debug("R1 = {}", dai::matrix::matToString(cv_R1));
    logger->debug("R2 = {}", dai::matrix::matToString(cv_R2));
    logger->debug("TARGET_MATRIX1 = {}", dai::matrix::matToString(cv_targetCameraMatrix1));
    logger->debug("TARGET_MATRIX2 = {}", dai::matrix::matToString(cv_targetCameraMatrix2));
    return maps;
}

std::shared_ptr<ImgFrame> makeOutputFrame(const ImgFrame& input, OutputSize size) {
    auto output = std::make_shared<ImgFrame>();
    output->setMetadata(input);
    output->setWidth(size.width);
    output->setHeight(size.height);
    output->sourceFb.width = size.width;
    output->sourceFb.height = size.height;
    output->setType(input.getType());
    output->fb.stride = output->fb.width;  // 8-bit gray layout; the other remap paths set their own
    return output;
}

}  // namespace

void Rectification::run() {
    auto& logger = pimpl->logger;
    using namespace std::chrono;
    if(properties.alphaScaling) validAlphaScaling(*properties.alphaScaling);
    if(runOnHostVar && (properties.backend == Backend::GPU || properties.backend == Backend::HW)) {
        logger->warn("Rectification: {} backend is not available on host. Using AUTO instead.", properties.backend == Backend::GPU ? "GPU" : "HW");
    }
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");
    std::optional<RectificationMaps> maps;
    ImgTransformation previousInput1Transformation, previousInput2Transformation;
    const bool refine = getParentPipeline().isDistortionRefinementEnabled() && properties.enableRectification;
    const auto readEepromId = [this]() { return device ? getParentPipeline().getEepromId(device) : getParentPipeline().getEepromId(); };
    const auto readRefinements = [&](const ImgFrame& frame1, const ImgFrame& frame2) {
        const auto eeprom = (device ? getParentPipeline().getCalibrationData(device) : getParentPipeline().getCalibrationData()).getEepromData();
        Refinements refinements;
        for(int side = 0; side < 2; ++side) {
            const auto& frame = side == 0 ? frame1 : frame2;
            const auto socket = static_cast<CameraBoardSocket>(frame.getInstanceNum());
            refinements[side] = utility::findDistortionRefinement(eeprom, socket);
            if(refinements[side] && !utility::hasCalibratedDistortion(eeprom, socket, frame.transformation.getDistortionCoefficients())) {
                logger->warn("Rectification: input{} is not a raw image of the current calibration; the distortion refinement of {} is not applied",
                             side + 1,
                             toString(socket));
                refinements[side].reset();
            }
        }
        return refinements;
    };
    uint32_t eepromId = 0;
    const bool syncedOutputLinked = !syncedOutput.getConnections().empty() || !syncedOutput.getQueueConnections().empty();
    const auto sendOutputs =
        [&](const std::shared_ptr<dai::ImgFrame>& frame1, const std::shared_ptr<dai::ImgFrame>& frame2, SyncProperties::TimestampSource pairTimestampSource) {
            output1.send(frame1);
            output2.send(frame2);
            if(syncedOutputLinked) {
                auto group = std::make_shared<dai::MessageGroup>();
                group->add("output1", frame1);
                group->add("output2", frame2);
                group->setBufferMetadataFrom(frame1.get());
                group->setTimestampSource(pairTimestampSource);
                syncedOutput.send(group);
            }
        };
    while(mainLoop()) {
        auto tAbsoluteBeginning = steady_clock::now();
        std::shared_ptr<dai::ImgFrame> input1Frame;
        std::shared_ptr<dai::ImgFrame> input2Frame;
        SyncProperties::TimestampSource pairTimestampSource;
        {
            auto blockEvent = this->inputBlockEvent();
            auto group = syncedInputs.get<dai::MessageGroup>();
            input1Frame = group->get<dai::ImgFrame>("input1");
            input2Frame = group->get<dai::ImgFrame>("input2");
            pairTimestampSource = group->getTimestampSource();
        }
        if(input1Frame == nullptr || input2Frame == nullptr) {
            throw std::runtime_error(std::string("Rectification needs a pair of ImgFrames, but the synced MessageGroup has no ImgFrame '")
                                     + (input1Frame == nullptr ? "input1" : "input2") + "'");
        }
        requireRectifiableType(input1Frame->getType());
        requireRectifiableType(input2Frame->getType());
        auto tGotInput = steady_clock::now();
        const auto size1 = outputSize(properties, *input1Frame);
        const auto size2 = outputSize(properties, *input2Frame);

        const uint32_t latestEepromId = refine ? readEepromId() : 0;
        const bool mapsChanged = !maps || latestEepromId != eepromId || !previousInput1Transformation.isEqualTransformation(input1Frame->transformation)
                                 || !previousInput2Transformation.isEqualTransformation(input2Frame->transformation);
        if(mapsChanged) {
            maps =
                computeMaps(*input1Frame, *input2Frame, size1, size2, properties, refine ? readRefinements(*input1Frame, *input2Frame) : Refinements{}, logger);
            eepromId = latestEepromId;
            previousInput1Transformation = input1Frame->transformation;
            previousInput2Transformation = input2Frame->transformation;
        }

        if(maps->bypass) {
            auto blockEvent = this->outputBlockEvent();
            sendOutputs(input1Frame, input2Frame, pairTimestampSource);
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
            sendOutputs(rectifiedFrame1, rectifiedFrame2, pairTimestampSource);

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
