#include "depthai/pipeline/node/Rectification.hpp"

#include <algorithm>
#include <array>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <vector>

#include "common/Extrinsics.hpp"
#include "common/ImgTransformations.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "imgproc/Calib.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/Image.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/node/RectificationRemapFrame.hpp"
#include "pipeline/utilities/Alignment/StereoMatrices.hpp"
#include "utility/DistortionRefinementUtils.hpp"
#include "utility/RectificationAlpha.hpp"
#include "utility/UndistortMap.hpp"
#include "utility/matrixOps.hpp"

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

using dai::detail::Matrix3x3f;

std::vector<std::vector<float> > applyRectificationMatrix(const dai::Extrinsics& extrinsics, const Matrix3x3f& rectificationMatrix) {
    Matrix3x3f rectificationMatrixInv{};
    imgproc::invert(rectificationMatrix, rectificationMatrixInv);
    std::array<std::array<float, 3>, 3> inputRotationMatrix = dai::matrix::vectorMatrixToMatrix3x3(extrinsics.getRotationMatrix());

    return dai::matrix::matrix3x3ToVectorMatrix(dai::matrix::matMul(inputRotationMatrix, rectificationMatrixInv));
}

dai::ImgTransformation createRectifiedImgTransformation(const dai::Extrinsics& extrinsics,
                                                        const Matrix3x3f& intrinsicMatrix,
                                                        uint32_t outputWidth,
                                                        uint32_t outputHeight) {
    dai::ImgTransformation outputImgTransformation;
    outputImgTransformation.setSourceSize(outputWidth, outputHeight);  // Rectified frame is a new camera: source size equals output size
    outputImgTransformation.setSize(outputWidth, outputHeight);
    outputImgTransformation.setIntrinsicMatrix(intrinsicMatrix);
    outputImgTransformation.setExtrinsics(extrinsics);
    outputImgTransformation.setDistortionCoefficients({});
    return outputImgTransformation;
}

void Rectification::remapFrame(const RemapFrame& frame) {
    const int width = static_cast<int>(frame.output->getWidth());
    const int height = static_cast<int>(frame.output->getHeight());
    if(frame.map.frameMap.size() != imgproc::Size{width, height}) {
        const auto maps = frame.map.floatMaps();
        const imgproc::RectI area{0, 0, width, height};
        frame.map.frameMap = detail::FrameMap(maps[0].view().roi(area), maps[1].view().roi(area), {});
    }
    imgproc::prepareOutput(*frame.output, frame.input->getType(), width, height);
    detail::remapFrame(*frame.input, *frame.output, frame.map.frameMap);
}

std::array<imgproc::Image, 2> RectificationMap::floatMaps() const {
    std::array<imgproc::Image, 2> maps;
    for(auto& map : maps) map = imgproc::Image(size.width + 1, size.height + 1, imgproc::Elem::F32, 1);
    imgproc::UndistortMaps views;
    views.x = maps[0].view();
    views.y = maps[1].view();
    imgproc::initUndistortRectifyMap(params, views);
    if(refinement) impl::refineMaps(*refinement, dai::detail::toMatrix3x3f(params.camera), views.x, views.y);
    return maps;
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
    RectificationMap map1, map2;
    ImgTransformation output1Transformation, output2Transformation;
};

float maxAbsDifference(const float* a, const float* b, size_t count) {
    float result = 0.0f;
    for(size_t i = 0; i < count; ++i) result = std::max(result, std::abs(a[i] - (b ? b[i] : 0.0f)));
    return result;
}

float maxAbsDifference(const Matrix3x3f& a, const Matrix3x3f& b) {
    return maxAbsDifference(a[0].data(), b[0].data(), 9);
}

void scaleRow(std::array<float, 3>& row, float scale) {
    if(std::fabs(static_cast<double>(scale) - 1) < DBL_EPSILON) return;
    for(auto& value : row) value = value * scale + 0.0f;
}

RectificationMap rectificationMap(const Matrix3x3f& camera,
                                  const std::vector<float>& distortion,
                                  const Matrix3x3f& rotation,
                                  const Matrix3x3f& targetCamera,
                                  OutputSize size,
                                  const std::optional<DistortionRefinement>& refinement) {
    const auto target = dai::detail::toMat3(targetCamera).values();
    return {{dai::detail::toMat3(camera), {distortion.begin(), distortion.end()}, dai::detail::toMat3(rotation), {target.begin(), target.end()}},
            {static_cast<int>(size.width), static_cast<int>(size.height)},
            refinement,
            {}};
}

using Refinements = std::array<std::optional<DistortionRefinement>, 2>;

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

    auto d1 = input1.transformation.getDistortionCoefficients();
    auto d2 = input2.transformation.getDistortionCoefficients();
    impl::requireFiniteCalibration(M1, properties.enableRectification ? d1 : std::vector<float>{});
    impl::requireFiniteCalibration(M2, properties.enableRectification ? d2 : std::vector<float>{});

    const auto extrinsics = input1.transformation.getExtrinsicsTransformationMatrixTo(input2.transformation);
    const auto R = dai::matrix::getRotationMatrixFromProjection4x4(extrinsics);
    const std::vector<float> T = {extrinsics[0][3], extrinsics[1][3], extrinsics[2][3]};

    const auto rectification = dai::detail::computeRectificationMatrices(
        M1, d1, M2, d2, {static_cast<int>(input1.getWidth()), static_cast<int>(input1.getHeight())}, R, {T[0], T[1], T[2]});
    Matrix3x3f R1 = rectification.r1, R2 = rectification.r2;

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
        targetM1 = impl::rectificationAlphaCameraMatrix(
            M1, d1, R1, input1.getWidth(), input1.getHeight(), M2, d2, R2, input2.getWidth(), input2.getHeight(), *properties.alphaScaling);
        scaleRow(targetM1[0], static_cast<float>(size1.width - 1) / static_cast<float>(input1.getWidth() - 1));
        scaleRow(targetM1[1], static_cast<float>(size1.height - 1) / static_cast<float>(input1.getHeight() - 1));
    }

    targetM2 = targetM1;  // TODO alignment target

    if(properties.enableRectification == false) {
        R1 = R2 = {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};
        d1.assign(d1.size(), 0.0f);
        d2.assign(d2.size(), 0.0f);
    }

    dai::Extrinsics output1Extrinsics = input1ImgTransformation.getExtrinsics();
    dai::Extrinsics output2Extrinsics = input2ImgTransformation.getExtrinsics();
    output1Extrinsics.rotationMatrix = applyRectificationMatrix(output1Extrinsics, R1);
    output2Extrinsics.rotationMatrix = applyRectificationMatrix(output2Extrinsics, R2);

    const Matrix3x3f identity = {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};
    maps.bypass = !refinements[0] && !refinements[1] && input1.transformation.getDistortionModel() == dai::CameraModel::Perspective
                  && input2.transformation.getDistortionModel() == dai::CameraModel::Perspective && size1.width == input1.getWidth()
                  && size1.height == input1.getHeight() && size2.width == input2.getWidth() && size2.height == input2.getHeight()
                  && maxAbsDifference(d1.data(), nullptr, d1.size()) == 0 && maxAbsDifference(d2.data(), nullptr, d2.size()) == 0
                  && static_cast<double>(maxAbsDifference(R1, identity)) < 1e-6 && static_cast<double>(maxAbsDifference(R2, identity)) < 1e-6
                  && maxAbsDifference(M1, targetM1) == 0 && maxAbsDifference(M2, targetM2) == 0;

    if(!maps.bypass) {
        maps.map1 = rectificationMap(M1, d1, R1, targetM1, size1, refinements[0]);
        maps.map2 = rectificationMap(M2, d2, R2, targetM2, size2, refinements[1]);
    }

    maps.output1Transformation = createRectifiedImgTransformation(output1Extrinsics, targetM1, size1.width, size1.height);
    maps.output2Transformation = createRectifiedImgTransformation(output2Extrinsics, targetM2, size2.width, size2.height);

    logger->debug("R = {}", dai::detail::matToString(R));
    logger->debug("T = {}", dai::detail::matToString(T));
    logger->debug("M1 = {}", dai::detail::matToString(M1));
    logger->debug("M2 = {}", dai::detail::matToString(M2));
    logger->debug("R1 = {}", dai::detail::matToString(R1));
    logger->debug("R2 = {}", dai::detail::matToString(R2));
    logger->debug("TARGET_MATRIX1 = {}", dai::detail::matToString(targetM1));
    logger->debug("TARGET_MATRIX2 = {}", dai::detail::matToString(targetM2));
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
        const auto calibration = device ? getParentPipeline().getEepromData(device) : getParentPipeline().getEepromData();
        Refinements refinements;
        if(!calibration) return refinements;
        const auto& eeprom = *calibration;
        for(int side = 0; side < 2; ++side) {
            const auto& frame = side == 0 ? frame1 : frame2;
            const auto socket = static_cast<CameraBoardSocket>(frame.getInstanceNum());
            refinements[side] = utility::findDistortionRefinement(eeprom, socket);
            const auto distortion = frame.transformation.getDistortionCoefficients();
            if(refinements[side] && !utility::hasCalibratedDistortion(eeprom, socket, distortion)) {
                if(std::any_of(distortion.begin(), distortion.end(), [](float value) { return value != 0; })) {  // An undistorted image needs no refinement
                    logger->warn("Rectification: input{} is not a raw image of the current calibration; the distortion refinement of {} is not applied",
                                 side + 1,
                                 toString(socket));
                }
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
            auto newMaps =
                computeMaps(*input1Frame, *input2Frame, size1, size2, properties, refine ? readRefinements(*input1Frame, *input2Frame) : Refinements{}, logger);
            maps = std::move(newMaps);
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
        remapPair({input1Frame, rectifiedFrame1, maps->map1}, {input2Frame, rectifiedFrame2, maps->map2}, mapsChanged);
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
