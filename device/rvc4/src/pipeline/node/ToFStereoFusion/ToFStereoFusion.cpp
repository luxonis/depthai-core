#include "ToFStereoFusion.hpp"

#include <fmt/format.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace dai::gate {

namespace {

std::string findTensorName(const NNData& data, const std::string& name) {
    for(const auto& candidate : data.getAllLayerNames()) {
        const auto suffix = '/' + name;
        if(candidate == name || (candidate.size() >= suffix.size() && candidate.compare(candidate.size() - suffix.size(), suffix.size(), suffix) == 0)) {
            return candidate;
        }
    }
    return {};
}

cv::Mat frameView(const std::shared_ptr<ImgFrame>& frame, const char* name, ImgFrame::Type type, const cv::Size& size) {
    if(!frame) throw std::runtime_error(fmt::format("ToFStereoFusion: input '{}' has no frame", name));
    if(frame->getType() != type || static_cast<int>(frame->getWidth()) != size.width || static_cast<int>(frame->getHeight()) != size.height) {
        throw std::runtime_error(fmt::format("ToFStereoFusion: input '{}' must be {}x{} with frame type {}, it is {}x{} with type {}",
                                             name,
                                             size.width,
                                             size.height,
                                             static_cast<int>(type),
                                             frame->getWidth(),
                                             frame->getHeight(),
                                             static_cast<int>(frame->getType())));
    }
    const int cvType = type == ImgFrame::Type::RAW16 ? CV_16UC1 : CV_8UC1;
    const size_t rowBytes = static_cast<size_t>(size.width) * CV_ELEM_SIZE(cvType);
    const size_t stride = frame->getStride();
    const size_t offset = frame->fb.p1Offset;
    auto data = frame->getData();
    if(stride < rowBytes || data.size() < offset + stride * static_cast<size_t>(size.height - 1) + rowBytes) {
        throw std::runtime_error(fmt::format("ToFStereoFusion: the buffer of input '{}' is smaller than its image", name));
    }
    return {size.height, size.width, cvType, data.data() + offset, stride};
}

detail::ToFStereoFusionNetwork::QuantizedTensor networkOutput(const NNData& result, const std::string& name, const std::vector<unsigned>& dims) {
    const auto info = result.getTensorInfo(findTensorName(result, name));
    if(!info || info->dataType != TensorInfo::DataType::U16F || info->dims != dims) {
        throw std::runtime_error(fmt::format("ToFStereoFusion: the network has no 16-bit output '{}' with the expected size", name));
    }
    const auto data = result.getData();
    size_t size = sizeof(uint16_t);
    for(const auto dim : dims) size *= dim;
    if(data.size() < info->offset + size) throw std::runtime_error(fmt::format("ToFStereoFusion: the network output '{}' is too small", name));
    return {reinterpret_cast<const uint16_t*>(data.data() + info->offset), info->qpScale, info->qpZp};
}

void prepareFrame(ImgFrame& frame, const ImgFrame& left, const cv::Size& size, ImgFrame::Type type, const ImgTransformation& transformation) {
    frame.setMetadata(left);
    frame.setWidth(size.width);
    frame.setHeight(size.height);
    frame.setType(type);
    frame.setStride(size.width * frame.getBytesPerPixel());
    frame.fb.p1Offset = frame.fb.p2Offset = frame.fb.p3Offset = 0;
    frame.data->setSize(static_cast<size_t>(size.area()) * frame.getBytesPerPixel());
    frame.transformation = transformation;
}

double millisecondsSince(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

}  // namespace

ToFStereoFusion::Processor ToFStereoFusion::createProcessor() const {
    if(networkSize.width == 1280 && networkSize.height == 800) return detail::ToFStereoFusionProcessorOf<1280, 800>{};
    if(networkSize.width == 1024 && networkSize.height == 640) return detail::ToFStereoFusionProcessorOf<1024, 640>{};
    throw std::runtime_error(fmt::format("ToFStereoFusion: there is no fusion network for {}x{} images", networkSize.width, networkSize.height));
}

std::shared_ptr<ToFStereoFusion::NetworkInput> ToFStereoFusion::createNetworkInput() const {
    const auto image = networkSize.image(), low = networkSize.low();
    const auto imageHeight = static_cast<unsigned>(image.height), imageWidth = static_cast<unsigned>(image.width);
    const auto lowHeight = static_cast<unsigned>(low.height), lowWidth = static_cast<unsigned>(low.width);
    const size_t pixels = static_cast<size_t>(image.area()), cells = static_cast<size_t>(low.area());
    constexpr size_t kPadding = 1024;  // Tensors start at aligned offsets
    auto input = std::make_shared<NetworkInput>();
    input->processor = createProcessor();
    const auto networkInput =
        std::make_shared<NNData>(2 * pixels + cells * (sizeof(uint16_t) + Network::kGeometryChannels + 1 + 2 * Network::kHistogramBins) + kPadding);
    networkInput->data->setSize(0);
    const auto addTensor = [&networkInput](const char* name, unsigned height, unsigned width, unsigned channels, TensorInfo::DataType type) {
        TensorInfo info;
        info.name = name;
        info.dataType = type;
        info.numDimensions = 4;
        info.order = TensorInfo::StorageOrder::NHWC;
        info.dims = {1, height, width, channels};
        const unsigned element = info.getDataTypeSize();
        info.strides = {height * width * channels * element, width * channels * element, channels * element, element};
        return networkInput->emplaceTensor(info);
    };
    constexpr auto kU8 = TensorInfo::DataType::U8F;
    const auto left = addTensor("left", imageHeight, imageWidth, 1, kU8);
    const auto right = addTensor("right", imageHeight, imageWidth, 1, kU8);
    const auto disparity = addTensor("tof_d4", lowHeight, lowWidth, 1, TensorInfo::DataType::U16F);
    const auto geometry = addTensor("tof_gs4", lowHeight, lowWidth, Network::kGeometryChannels, kU8);
    const auto tofConfidence = addTensor("tof_cs4", lowHeight, lowWidth, 1, kU8);
    const auto histogram = addTensor("tof_lh4", lowHeight, lowWidth, Network::kHistogramBins, kU8);
    const auto likelihood = addTensor("tof_lik4", lowHeight, lowWidth, Network::kHistogramBins, kU8);
    if(left.data() != networkInput->getData().data()) throw std::runtime_error("ToFStereoFusion: the network input buffer moved");
    std::fill(likelihood.begin(), likelihood.end(), Network::kNeutralLikelihood);
    input->data = networkInput;
    input->left = cv::Mat(image, CV_8UC1, left.data());
    input->right = cv::Mat(image, CV_8UC1, right.data());
    input->tof = {reinterpret_cast<uint16_t*>(disparity.data()), geometry.data(), tofConfidence.data(), histogram.data()};
    return input;
}

void ToFStereoFusion::updateGeometry(const ImgFrame& left, const ImgFrame& right) {
    if(geometry && left.transformation.isEqualTransformation(geometry->left) && right.transformation.isEqualTransformation(geometry->right)) return;
    const auto translation = left.transformation.getTranslationVectorTo(right.transformation, false, LengthUnit::MILLIMETER);
    const float focalBaseline = left.transformation.getIntrinsicMatrix()[0][0] * std::abs(translation[0]);
    if(!std::isfinite(focalBaseline) || focalBaseline <= 0.0f) {
        throw std::runtime_error("ToFStereoFusion: the rectified images have no horizontal baseline. The node needs a calibrated horizontal stereo pair");
    }
    auto updated = std::make_shared<Geometry>();
    updated->focalBaseline = focalBaseline;
    updated->left = left.transformation;
    updated->right = right.transformation;
    geometry = std::move(updated);
    logger->debug("ToFStereoFusion: focal length x baseline = {} px mm", focalBaseline);
}

ToFStereoFusion::PendingFrame ToFStereoFusion::prepare(MessageGroup& group, std::shared_ptr<NetworkInput> input) {
    PendingFrame frame;
    frame.start = std::chrono::steady_clock::now();
    const auto stereoGroup = group.get<MessageGroup>("stereo");
    if(!stereoGroup) throw std::runtime_error("ToFStereoFusion: the synchronized group has no rectified stereo pair");
    frame.left = stereoGroup->get<ImgFrame>("output1");
    const auto right = stereoGroup->get<ImgFrame>("output2");
    const auto tofGroup = group.get<MessageGroup>("tof");
    if(!tofGroup) throw std::runtime_error("ToFStereoFusion: the synchronized group has no aligned ToF frames");
    const auto imageSize = networkSize.image(), tofSize = networkSize.half();
    const auto leftView = frameView(frame.left, "left", ImgFrame::Type::GRAY8, imageSize);
    const auto rightView = frameView(right, "right", ImgFrame::Type::GRAY8, imageSize);
    const auto tofDepth = frameView(tofGroup->get<ImgFrame>("depth"), "tof depth", ImgFrame::Type::RAW16, tofSize);
    const auto tofConfidence = frameView(tofGroup->get<ImgFrame>("confidence"), "tof confidence", ImgFrame::Type::RAW8, tofSize);

    updateGeometry(*frame.left, *right);
    leftView.copyTo(input->left);
    rightView.copyTo(input->right);
    std::visit(
        [&](auto& processor) {
            processor.setFocalBaseline(geometry->focalBaseline);
            processor.pack(tofDepth, tofConfidence, input->tof, prepareExecutor);
        },
        input->processor);
    input->data->setBufferMetadataFrom(frame.left);
    input->data->transformation = frame.left->transformation;
    frame.geometry = geometry;
    frame.input = std::move(input);
    logger->trace("ToF stereo fusion preprocessing took {:.3f} ms", millisecondsSince(frame.start));
    return frame;
}

void ToFStereoFusion::compose(const PendingFrame& frame, const NNData& result) {
    const auto start = std::chrono::steady_clock::now();
    const auto low = networkSize.low(), half = networkSize.half();
    const auto lowHeight = static_cast<unsigned>(low.height), lowWidth = static_cast<unsigned>(low.width);
    const auto halfHeight = static_cast<unsigned>(half.height), halfWidth = static_cast<unsigned>(half.width);
    const Network::NetworkOutputs networkOutputs{
        networkOutput(result, "disp_low", {1, lowHeight, lowWidth, 1}),
        networkOutput(result, "head9", {1, halfHeight, halfWidth, Network::kHeadChannels}),
        networkOutput(result, "conf", {1, halfHeight, halfWidth, 1}),
    };
    const cv::Rect region({0, 0}, networkSize.image());
    const auto depthFrame = depthFrames->get();
    prepareFrame(*depthFrame, *frame.left, region.size(), ImgFrame::Type::RAW16, frame.geometry->left);
    cv::Mat fusedDepth(region.size(), CV_16UC1, depthFrame->getData().data());
    std::shared_ptr<ImgFrame> confidenceFrame;
    cv::Mat fusedConfidence;  // Empty when nothing reads the confidence output
    if(confidenceLinked) {
        confidenceFrame = confidenceFrames->get();
        prepareFrame(*confidenceFrame, *frame.left, region.size(), ImgFrame::Type::RAW8, frame.geometry->left);
        fusedConfidence = cv::Mat(region.size(), CV_8UC1, confidenceFrame->getData().data());
    }
    const auto threshold = Network::confidenceThresholdToU8(initialConfig->confidenceThreshold);
    std::visit([&](auto& processor) { processor.compose(networkOutputs, threshold, region, fusedDepth, fusedConfidence, composeExecutor); },
               frame.input->processor);
    logger->debug("ToF stereo fusion timings: postprocessing {:.3f} ms, total {:.3f} ms", millisecondsSince(start), millisecondsSince(frame.start));

    auto blockEvent = outputBlockEvent();
    depth.send(depthFrame);
    if(confidenceFrame) confidence.send(confidenceFrame);
}

void ToFStereoFusion::composeLoop() {
    try {
        while(isRunning()) {
            const auto result = nnDataInput.get<NNData>();
            if(!result) continue;
            PendingFrame frame;
            {
                std::lock_guard<std::mutex> lock(mutex);
                while(!pendingFrames.empty() && pendingFrames.front().left->getSequenceNum() != result->getSequenceNum()) {
                    freeInputs.push_back(std::move(pendingFrames.front().input));  // The network gave no result for this frame
                    pendingFrames.pop_front();
                }
                if(!pendingFrames.empty()) {
                    frame = std::move(pendingFrames.front());
                    pendingFrames.pop_front();
                }
            }
            if(frame.input) {
                compose(frame, *result);
                std::lock_guard<std::mutex> lock(mutex);
                freeInputs.push_back(std::move(frame.input));
            }
            inputReturned.notify_one();
        }
    } catch(const MessageQueue::QueueException&) {
        logger->debug("ToFStereoFusion: the network output queue was closed");
    } catch(...) {
        std::lock_guard<std::mutex> lock(mutex);
        composeError = std::current_exception();
    }
    {
        std::lock_guard<std::mutex> lock(mutex);
        composeStopped = true;
    }
    inputReturned.notify_one();
}

void ToFStereoFusion::alignTargetLoop() {
    try {
        ImgTransformation current;
        bool sent = false;
        while(isRunning()) {
            const auto left = alignReference.get<ImgFrame>();
            if(!left) continue;
            if(sent && left->transformation.isEqualTransformation(current)) continue;  // Align keeps the last target
            current = left->transformation;
            const auto [width, height] = current.getSize();
            if(width == 0 || height == 0) throw std::runtime_error("ToFStereoFusion: the rectified left image has no transformation");

            auto target = std::make_shared<ImgFrame>();
            target->setBufferMetadataFrom(left);
            target->transformation = current;
            const auto tofSize = networkSize.half();
            target->transformation.addScale(static_cast<float>(tofSize.width) / static_cast<float>(width),
                                            static_cast<float>(tofSize.height) / static_cast<float>(height));
            target->transformation.setSize(tofSize.width, tofSize.height);
            target->setSize(tofSize.width, tofSize.height);
            alignTarget.send(target);
            sent = true;
        }
    } catch(const MessageQueue::QueueException&) {
        logger->debug("ToFStereoFusion: the align reference queue was closed");
    } catch(...) {
        std::lock_guard<std::mutex> lock(mutex);
        alignTargetError = std::current_exception();
    }
}

void ToFStereoFusion::run() {
    constexpr size_t kNetworkInputs = 4;  // Preparation, waiting for the network, the network and composition
    networkSize = {static_cast<int>(properties.networkWidth), static_cast<int>(properties.networkHeight)};
    const auto pixels = static_cast<size_t>(networkSize.image().area());
    depthFrames = std::make_shared<Pool<ImgFrame>>(4, pixels * sizeof(uint16_t));
    confidenceLinked = !confidence.getConnections().empty();
    if(confidenceLinked) confidenceFrames = std::make_shared<Pool<ImgFrame>>(4, pixels);
    for(size_t i = 0; i < kNetworkInputs; ++i) freeInputs.push_back(createNetworkInput());

    std::thread composeThread([this] { composeLoop(); });
    std::thread alignTargetThread([this] { alignTargetLoop(); });
    const auto stopCompose = [&] {
        nnDataInput.close();
        alignReference.close();
        composeThread.join();
        alignTargetThread.join();
    };
    try {
        while(mainLoop()) {
            std::shared_ptr<MessageGroup> group;
            {
                auto blockEvent = inputBlockEvent();
                group = syncedInputs.get<MessageGroup>();
            }
            if(!group) continue;

            std::shared_ptr<NetworkInput> input;
            {
                std::unique_lock<std::mutex> lock(mutex);
                inputReturned.wait(lock, [this] { return composeStopped || !freeInputs.empty(); });
                if(composeStopped) break;
                input = std::move(freeInputs.back());
                freeInputs.pop_back();
            }
            auto frame = prepare(*group, std::move(input));
            const auto data = frame.input->data;
            {
                std::lock_guard<std::mutex> lock(mutex);
                pendingFrames.push_back(std::move(frame));
            }
            nnInput.send(data);
        }
    } catch(...) {
        stopCompose();
        throw;
    }
    stopCompose();
    if(composeError) std::rethrow_exception(composeError);
    if(alignTargetError) std::rethrow_exception(alignTargetError);
}

}  // namespace dai::gate
