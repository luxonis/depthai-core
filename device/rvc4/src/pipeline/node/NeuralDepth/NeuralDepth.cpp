#include "NeuralDepth.hpp"

#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/pipeline/datatype/NNData.hpp"
#include "depthai/pipeline/datatype/NeuralDepthConfig.hpp"
#include "imgproc/Arith.hpp"
#include "imgproc/Depth.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/Image.hpp"
#include "pipeline/NodeTiming.hpp"

namespace {

dai::imgproc::ImageView tensorView(xt::xarray<float>& x) {
    auto squeezed = xt::squeeze(x);

    if(squeezed.dimension() != 2) {
        throw std::runtime_error("tensorToMat32F: expected a 2-D tensor after squeezing, got " + std::to_string(squeezed.dimension()) + " dimensions");
    }

    int rows = static_cast<int>(squeezed.shape(0));
    int cols = static_cast<int>(squeezed.shape(1));

    const auto rowBytes = static_cast<std::int64_t>(cols) * static_cast<std::int64_t>(sizeof(float));
    return dai::imgproc::ImageView::wrap(squeezed.data(), static_cast<size_t>(rowBytes) * rows, cols, rows, rowBytes, dai::imgproc::Elem::F32, 1);
}

std::shared_ptr<dai::ImgFrame> makeOutputFrame(
    const dai::ImgFrame& metadata, const std::shared_ptr<dai::NNData>& nnResult, int width, int height, dai::ImgFrame::Type type, size_t bytesPerPixel) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->data = std::make_shared<dai::imgproc::UninitMemory>(static_cast<size_t>(width) * height * bytesPerPixel);
    frame->setMetadata(metadata);
    frame->setBufferMetadataFrom(nnResult);
    frame->setWidth(width);
    frame->setHeight(height);
    frame->sourceFb.width = width;
    frame->sourceFb.height = height;
    frame->setType(type);
    frame->fb.stride = frame->fb.width * frame->getBytesPerPixel();
    return frame;
}

struct FramePair {
    std::shared_ptr<dai::ImgFrame> left;
    std::shared_ptr<dai::ImgFrame> right;
};

FramePair framePair(const std::shared_ptr<dai::MessageGroup>& group) {
    FramePair pair{group->get<dai::ImgFrame>("output1"), group->get<dai::ImgFrame>("output2")};
    if(pair.left == nullptr || pair.right == nullptr) {
        throw std::runtime_error("The pair from the Rectification subnode needs the ImgFrames 'output1' and 'output2'");
    }
    return pair;
}

}  // namespace

namespace dai {
namespace gate {

void NeuralDepth::run() {
    logger->info("{} running on {}.", this->getName(), runOnHost() ? "host" : "device");

    float disparityToDepthMultiplier = 0.f;
    bool initialized = false;
    bool newConfigReceived = true;
    std::shared_ptr<dai::ImgFrame> alignedFrame;
    std::shared_ptr<dai::ImgFrame> latestRightFrame;
    dai::ImgTransformation leftCalibrationTransformation;
    dai::ImgTransformation rightCalibrationTransformation;
    dai::NeuralDepthConfig config = *initialConfig;
    const bool depthConnected = !depth.getConnections().empty();
    const bool mapsConnected = !disparity.getConnections().empty() || !confidence.getConnections().empty() || !edge.getConnections().empty();

    while(mainLoop()) {
        if(!initialized) {
            std::shared_ptr<dai::MessageGroup> firstPair;
            {
                auto blockEvent = this->inputBlockEvent();
                firstPair = pairInternal.get<dai::MessageGroup>();
            }
            const auto frames = framePair(firstPair);
            alignedFrame = frames.left;  // use left frame metadata for output frames
            latestRightFrame = frames.right;

            initialized = true;
            logger->info("NeuralDepth node initialized");
        }

        std::shared_ptr<dai::MessageGroup> latestPair;
        std::shared_ptr<dai::NNData> nnResult;
        std::shared_ptr<dai::NeuralDepthConfig> inputConfigMessage;
        {
            auto blockEvent = this->inputBlockEvent();
            nnResult = nnDataInput.get<dai::NNData>();
            latestPair = pairInternal.tryGet<dai::MessageGroup>();
            inputConfigMessage = inputConfig.tryGet<dai::NeuralDepthConfig>();
        }
        auto tAbsoluteBeginning = std::chrono::steady_clock::now();
        auto tGotInput = tAbsoluteBeginning;
        if(latestPair) {
            const auto frames = framePair(latestPair);  // both frames of one pair: left and right cannot come from different pairs
            alignedFrame = frames.left;
            latestRightFrame = frames.right;
        }

        if(inputConfigMessage) {
            config = *inputConfigMessage;
            newConfigReceived = true;
        }

        const auto& leftTransformation = alignedFrame->transformation;  // Transformations carry the calibration: recompute the depth scale on change
        const auto& rightTransformation = latestRightFrame->transformation;
        if(inputConfigMessage || !leftTransformation.isEqualTransformation(leftCalibrationTransformation)
           || !rightTransformation.isEqualTransformation(rightCalibrationTransformation)) {
            auto M1 = leftTransformation.getIntrinsicMatrix();

            auto T = leftTransformation.getTranslationVectorTo(rightTransformation, false, dai::LengthUnit::CENTIMETER);

            auto baselineIdx = std::abs(T[0]) >= std::abs(T[1]) ? 0 : 1;
            auto baseline = std::abs(T[baselineIdx]) / 100.f;  // meters

            auto focalLength = M1[baselineIdx][baselineIdx];

            float customMultiplier = 1000.f;
            if(config.algorithmControl.depthUnit == dai::DepthUnit::CUSTOM) {
                customMultiplier = config.algorithmControl.customDepthUnitMultiplier;
            } else {
                customMultiplier = dai::getLengthUnitMultiplier(config.algorithmControl.depthUnit);
            }
            disparityToDepthMultiplier = (baseline * customMultiplier) * focalLength;
            logger->debug("NeuralDepth baseline: {} m, focal length: {}, disparityToDepthMultiplier: {}", baseline, focalLength, disparityToDepthMultiplier);

            leftCalibrationTransformation = leftTransformation;
            rightCalibrationTransformation = rightTransformation;
        }

        auto disparityTensor = nnResult->getTensor<float>("disparity", true);
        auto confidenceTensor = nnResult->getTensor<float>("confidence", true);
        auto edgeTensor = nnResult->getTensor<float>("edge", true);

        const auto disparityView = tensorView(disparityTensor);
        const auto confidenceView = tensorView(confidenceTensor);
        const auto edgeView = tensorView(edgeTensor);

        float confidenceThreshold = config.postProcessing.confidenceThreshold / 255.0f;
        float edgeThreshold = static_cast<float>(config.postProcessing.edgeThreshold);
        const bool temporalEnabled = config.postProcessing.temporalFilter.enable;
        if(temporalEnabled || !mapsConnected) {
            dai::imgproc::neuralMask(disparityView, confidenceView, edgeView, confidenceThreshold, edgeThreshold);
        }
        if(temporalEnabled) {
            if(newConfigReceived) {
                size_t frameMemorySize = static_cast<size_t>(disparityView.width()) * disparityView.height() * sizeof(float);
                float alpha = config.postProcessing.temporalFilter.alpha;
                int delta = config.postProcessing.temporalFilter.delta;
                int persistenceMode = static_cast<int>(config.postProcessing.temporalFilter.persistencyMode);
                temporalFilter.Init(frameMemorySize, alpha, delta, persistenceMode);
            }

            uint8_t* disparityData = disparityView.data();
            size_t frameHeight = disparityView.height();
            size_t frameWidth = disparityView.width();
            temporalFilter.process(disparityData, frameHeight, frameWidth);
        }

        const int width = disparityView.width();
        const int height = disparityView.height();
        std::shared_ptr<dai::ImgFrame> depthFrame, disparityFrame, confidenceFrame, edgeFrame;
        if(mapsConnected) {
            disparityFrame = makeOutputFrame(*alignedFrame, nnResult, width, height, dai::ImgFrame::Type::RAW16, sizeof(uint16_t));
            confidenceFrame = makeOutputFrame(*alignedFrame, nnResult, width, height, dai::ImgFrame::Type::RAW8, sizeof(uint8_t));
            edgeFrame = makeOutputFrame(*alignedFrame, nnResult, width, height, dai::ImgFrame::Type::RAW8, sizeof(uint8_t));
            dai::imgproc::neuralOutputs(disparityView,
                                        confidenceView,
                                        edgeView,
                                        dai::imgproc::planeView(*disparityFrame, 0),
                                        dai::imgproc::planeView(*confidenceFrame, 0),
                                        dai::imgproc::planeView(*edgeFrame, 0),
                                        !temporalEnabled,
                                        confidenceThreshold,
                                        edgeThreshold);
        }
        if(depthConnected) {
            depthFrame = makeOutputFrame(*alignedFrame, nnResult, width, height, dai::ImgFrame::Type::RAW16, sizeof(uint16_t));
            dai::imgproc::disparityToDepth(disparityView, dai::imgproc::planeView(*depthFrame, 0), disparityToDepthMultiplier);
            if(config.postProcessing.thresholdFilter.minRange > 0 || config.postProcessing.thresholdFilter.maxRange < 65535) {
                thresholdFilter.process(depthFrame, config.postProcessing.thresholdFilter.minRange, config.postProcessing.thresholdFilter.maxRange);
            }
        }
        auto tProcessed = std::chrono::steady_clock::now();
        {
            auto blockEvent = this->outputBlockEvent();
            if(mapsConnected) {
                disparity.send(disparityFrame);
                confidence.send(confidenceFrame);
                edge.send(edgeFrame);
            }
            if(depthConnected) depth.send(depthFrame);
        }

        newConfigReceived = false;
        auto tAbsoluteEnd = std::chrono::steady_clock::now();
        dai::gate::logTiming(logger, this->getName(), tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);

    }  // while running
}

}  // namespace gate
}  // namespace dai
