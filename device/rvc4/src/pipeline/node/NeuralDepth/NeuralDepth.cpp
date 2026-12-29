#include "NeuralDepth.hpp"

#include <algorithm>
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
#include "imgproc/Convert.hpp"
#include "imgproc/Depth.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/Runtime.hpp"
#include "pipeline/NodeTiming.hpp"

namespace {

constexpr int STRIP_ROWS = 8;
constexpr double STRIP_NS_PER_PIXEL = 1.5;

void readRows(const dai::NNData& nnData, const dai::TensorInfo& tensor, int firstRow, const dai::imgproc::ImageView& rows) {
    using DataType = dai::TensorInfo::DataType;
    if(tensor.dataType != DataType::FP16 && tensor.dataType != DataType::U8F) {
        throw std::runtime_error("NeuralDepth: the tensor '" + tensor.name + "' must be FP16 or U8F");
    }
    const auto elem = tensor.dataType == DataType::FP16 ? dai::imgproc::Elem::F16 : dai::imgproc::Elem::U8;
    const auto bytes = nnData.data->getData().subspan(tensor.offset);
    const int width = tensor.getWidth();
    const auto values = dai::imgproc::ConstImageView::wrap(bytes.data(), bytes.size(), width, tensor.getHeight(), width * tensor.getDataTypeSize(), elem, 1);
    dai::imgproc::convertScale(values.roi({0, firstRow, rows.width(), rows.height()}), rows);
    if(!tensor.quantization) return;
    for(int y = 0; y < rows.height(); ++y) {
        auto* row = rows.row<float>(y);
        for(int x = 0; x < rows.width(); ++x) row[x] = (row[x] - tensor.qpZp) * tensor.qpScale;
    }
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
    dai::imgproc::Image disparityImage;
    const bool depthConnected = !depth.getConnections().empty();
    const bool disparityConnected = !disparity.getConnections().empty();
    const bool confidenceConnected = !confidence.getConnections().empty();
    const bool edgeConnected = !edge.getConnections().empty();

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

        const auto disparityTensor = nnResult->getTensorInfo("disparity").value();
        const auto confidenceTensor = nnResult->getTensorInfo("confidence").value();
        const auto edgeTensor = nnResult->getTensorInfo("edge").value();
        const int width = disparityTensor.getWidth();
        const int height = disparityTensor.getHeight();
        const auto disparityView = dai::imgproc::ensureImage(disparityImage, width, height, dai::imgproc::Elem::F32, 1);
        std::shared_ptr<dai::ImgFrame> depthFrame, disparityFrame, confidenceFrame, edgeFrame;
        if(confidenceConnected) {
            confidenceFrame = makeOutputFrame(*alignedFrame, nnResult, width, height, dai::ImgFrame::Type::RAW8, sizeof(uint8_t));
        }
        if(edgeConnected) {
            edgeFrame = makeOutputFrame(*alignedFrame, nnResult, width, height, dai::ImgFrame::Type::RAW8, sizeof(uint8_t));
        }

        const float confidenceThreshold = config.postProcessing.confidenceThreshold / 255.0f;
        const float edgeThreshold = static_cast<float>(config.postProcessing.edgeThreshold);
        const int strips = (height + STRIP_ROWS - 1) / STRIP_ROWS;
        dai::imgproc::parallelFor(strips, STRIP_NS_PER_PIXEL * width * height, [&](int strip) {
            const int firstRow = strip * STRIP_ROWS;
            const int rows = std::min(STRIP_ROWS, height - firstRow);
            const dai::imgproc::RectI stripRect{0, firstRow, width, rows};
            const auto disparityRows = disparityView.roi(stripRect);
            dai::imgproc::Image confidenceRows(width, rows, dai::imgproc::Elem::F32, 1);
            dai::imgproc::Image edgeRows(width, rows, dai::imgproc::Elem::F32, 1);
            readRows(*nnResult, disparityTensor, firstRow, disparityRows);
            readRows(*nnResult, confidenceTensor, firstRow, confidenceRows.view());
            readRows(*nnResult, edgeTensor, firstRow, edgeRows.view());
            dai::imgproc::neuralMask(disparityRows, confidenceRows.view(), edgeRows.view(), confidenceThreshold, edgeThreshold);
            if(confidenceConnected) dai::imgproc::convertScale(confidenceRows.view(), dai::imgproc::planeView(*confidenceFrame, 0).roi(stripRect), 255.0);
            if(edgeConnected) dai::imgproc::convertScale(edgeRows.view(), dai::imgproc::planeView(*edgeFrame, 0).roi(stripRect));
        });

        if(config.postProcessing.temporalFilter.enable) {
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

        if(disparityConnected) {
            disparityFrame = makeOutputFrame(*alignedFrame, nnResult, width, height, dai::ImgFrame::Type::RAW16, sizeof(uint16_t));
            dai::imgproc::convertScale(disparityView, dai::imgproc::planeView(*disparityFrame, 0), 16.0);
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
            if(disparityConnected) disparity.send(disparityFrame);
            if(confidenceConnected) confidence.send(confidenceFrame);
            if(edgeConnected) edge.send(edgeFrame);
            if(depthConnected) depth.send(depthFrame);
        }

        newConfigReceived = false;
        auto tAbsoluteEnd = std::chrono::steady_clock::now();
        dai::gate::logTiming(logger, this->getName(), tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);

    }  // while running
}

}  // namespace gate
}  // namespace dai
