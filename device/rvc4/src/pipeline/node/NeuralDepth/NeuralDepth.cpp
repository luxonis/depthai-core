#include "NeuralDepth.hpp"

#include <algorithm>
#include <chrono>
#include <iterator>
#include <memory>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "DepthRows.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/pipeline/datatype/NNData.hpp"
#include "depthai/pipeline/datatype/NeuralDepthConfig.hpp"
#include "pipeline/NodeTiming.hpp"

namespace {

struct OutputTensor {
    cv::Mat values;
    float zeroPoint = 0.f;
    float scale = 1.f;

    void readRow(int row, cv::Mat rowValues) const {
        if(values.depth() == CV_16S) {
            cv::convertFp16(values.row(row), rowValues);
        } else if(values.depth() == CV_8U) {
            dai::gate::dequantizeRow(values.ptr<uint8_t>(row), rowValues.ptr<float>(), values.cols, zeroPoint, scale);
        } else {
            values.row(row).copyTo(rowValues);
        }
    }
};

OutputTensor getOutputTensor(dai::NNData& nnData, const std::string& name) {
    const auto info = nnData.getTensorInfo(name);
    if(!info) {
        throw std::runtime_error("NeuralDepth: the network has no output tensor '" + name + "'");
    }
    std::vector<int> size;
    std::copy_if(info->dims.begin(), info->dims.end(), std::back_inserter(size), [](unsigned dim) { return dim != 1; });
    if(size.size() != 2) {
        throw std::runtime_error("NeuralDepth: expected a 2-D tensor '" + name + "' after squeezing, got " + std::to_string(size.size()) + " dimensions");
    }

    uint8_t* data = nnData.data->getData().data() + info->offset;
    if(info->dataType == dai::TensorInfo::DataType::FP16 && !info->quantization) {
        return {cv::Mat(size, CV_16S, data)};
    }
    if(info->dataType == dai::TensorInfo::DataType::U8F) {
        return info->quantization ? OutputTensor{cv::Mat(size, CV_8U, data), info->qpZp, info->qpScale} : OutputTensor{cv::Mat(size, CV_8U, data)};
    }
    auto tensor = nnData.getTensor<float>(name, true);
    return {cv::Mat(size, CV_32F, tensor.data()).clone()};
}

std::shared_ptr<dai::ImgFrame> createFrame(const dai::ImgFrame& aligned,
                                           const std::shared_ptr<dai::NNData>& nnResult,
                                           cv::Size size,
                                           dai::ImgFrame::Type type) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setMetadata(aligned);
    frame->setBufferMetadataFrom(nnResult);
    frame->setWidth(size.width);
    frame->setHeight(size.height);
    frame->sourceFb.width = size.width;
    frame->sourceFb.height = size.height;
    frame->setType(type);
    frame->fb.stride = frame->fb.width * frame->getBytesPerPixel();
    frame->setData(std::vector<uint8_t>(static_cast<size_t>(frame->fb.stride) * size.height));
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
    cv::Mat cvDisparity, confidenceRow, edgeRow;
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

        const auto disparityTensor = getOutputTensor(*nnResult, "disparity");
        const auto confidenceTensor = getOutputTensor(*nnResult, "confidence");
        const auto edgeTensor = getOutputTensor(*nnResult, "edge");
        const auto size = disparityTensor.values.size();
        if(confidenceTensor.values.size() != size || edgeTensor.values.size() != size) {
            throw std::runtime_error("NeuralDepth: the disparity, confidence and edge tensors have different sizes");
        }
        cvDisparity.create(size, CV_32F);
        confidenceRow.create(1, size.width, CV_32F);
        edgeRow.create(1, size.width, CV_32F);

        std::shared_ptr<dai::ImgFrame> depthFrame, disparityFrame, confidenceFrame, edgeFrame;
        cv::Mat confidenceU8, edgeU8;
        if(confidenceConnected) {
            confidenceFrame = createFrame(*alignedFrame, nnResult, size, dai::ImgFrame::Type::RAW8);
            confidenceU8 = confidenceFrame->getFrame();
        }
        if(edgeConnected) {
            edgeFrame = createFrame(*alignedFrame, nnResult, size, dai::ImgFrame::Type::RAW8);
            edgeU8 = edgeFrame->getFrame();
        }

        const float confidenceThreshold = config.postProcessing.confidenceThreshold / 255.0f;
        const float edgeThreshold = static_cast<float>(config.postProcessing.edgeThreshold);
        for(int row = 0; row < size.height; ++row) {
            disparityTensor.readRow(row, cvDisparity.row(row));
            confidenceTensor.readRow(row, confidenceRow);
            edgeTensor.readRow(row, edgeRow);
            invalidateRow(cvDisparity.ptr<float>(row), confidenceRow.ptr<float>(), edgeRow.ptr<float>(), size.width, confidenceThreshold, edgeThreshold);
            if(confidenceConnected) confidenceRow.convertTo(confidenceU8.row(row), CV_8U, 255.0);
            if(edgeConnected) edgeRow.convertTo(edgeU8.row(row), CV_8U);
        }

        if(config.postProcessing.temporalFilter.enable) {
            if(newConfigReceived) {
                size_t frameMemorySize = cvDisparity.total() * cvDisparity.elemSize();
                float alpha = config.postProcessing.temporalFilter.alpha;
                int delta = config.postProcessing.temporalFilter.delta;
                int persistenceMode = static_cast<int>(config.postProcessing.temporalFilter.persistencyMode);
                temporalFilter.Init(frameMemorySize, alpha, delta, persistenceMode);
            }

            uint8_t* disparityData = cvDisparity.data;
            size_t frameHeight = cvDisparity.rows;
            size_t frameWidth = cvDisparity.cols;
            temporalFilter.process(disparityData, frameHeight, frameWidth);
        }

        if(depthConnected) {
            depthFrame = createFrame(*alignedFrame, nnResult, size, dai::ImgFrame::Type::RAW16);
            auto cvDepth = depthFrame->getFrame();
            for(int row = 0; row < cvDepth.rows; ++row) {
                disparityToDepthRow(cvDisparity.ptr<float>(row), cvDepth.ptr<uint16_t>(row), cvDepth.cols, disparityToDepthMultiplier);
            }
            const auto& range = config.postProcessing.thresholdFilter;
            if(range.minRange > 0 || range.maxRange < 65535) {
                thresholdFilter.process(depthFrame, range.minRange, range.maxRange);
            }
        }
        if(disparityConnected) {
            disparityFrame = createFrame(*alignedFrame, nnResult, size, dai::ImgFrame::Type::RAW16);
            cvDisparity.convertTo(disparityFrame->getFrame(), CV_16U, 16.0);
        }
        auto tProcessed = std::chrono::steady_clock::now();
        {
            auto blockEvent = this->outputBlockEvent();
            if(disparityFrame) disparity.send(disparityFrame);
            if(confidenceFrame) confidence.send(confidenceFrame);
            if(edgeFrame) edge.send(edgeFrame);
            if(depthFrame) depth.send(depthFrame);
        }

        newConfigReceived = false;
        auto tAbsoluteEnd = std::chrono::steady_clock::now();
        dai::gate::logTiming(logger, this->getName(), tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);

    }  // while running
}

}  // namespace gate
}  // namespace dai
