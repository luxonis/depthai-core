#include "Vpp.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/VppConfig.hpp"
#include "imgproc/Color.hpp"
#include "imgproc/Convert.hpp"
#include "imgproc/FrameViews.hpp"
#include "pipeline/NodeTiming.hpp"
#include "utility/ImgFrameView.hpp"

namespace dai {
namespace gate {

imgproc::ConstImageView Vpp::convertUintMatToFloat(const ImgFrame& frame, imgproc::Image& matFloat) {
    if(frame.getWidth() == 0 || frame.getHeight() == 0 || frame.getData().empty()) {
        throw std::invalid_argument("convertMatToFloat: Input mat image is empty.");
    }
    const auto matUint = utility::isNativeFrameView(frame.getType()) ? imgproc::planeView(frame, 0) : imgproc::ConstImageView();
    if((matUint.elem() != imgproc::Elem::U8 && matUint.elem() != imgproc::Elem::U16) || matUint.channels() != 1) {
        throw std::invalid_argument("convertMatToFloat: Unsupported input type. Expected CV_8U or CV_16U.");
    }

    if(matFloat.width() != matUint.width() || matFloat.height() != matUint.height()) {
        matFloat = imgproc::Image(matUint.width(), matUint.height(), imgproc::Elem::F32, 1);
    }
    imgproc::convertScale(matUint, matFloat.view(), 1. / 16.);

    return matFloat.view();
}

void Vpp::updateDepthToDisparityLut(double scale) {
    if(!depthToDisparityLut.empty() && scale == cachedDepthToDisparityScale) return;

    depthToDisparityLut.resize(65536);
    depthToDisparityLut[0] = 0.0f;
    for(size_t value = 1; value < depthToDisparityLut.size(); ++value) {
        const auto q4 = static_cast<uint16_t>(std::min(scale / value, 65535.0));  // Truncate to unsigned Q4 first to match the replay reference
        depthToDisparityLut[value] = q4 / 16.0f;
    }
    cachedDepthToDisparityScale = scale;
}

imgproc::ConstImageView Vpp::buildDisparityPrior(const imgproc::ConstImageView& depth, float focalLength, float baselineMm) {
    if(depth.empty()) {
        throw std::invalid_argument("VPP depth must be nonempty");
    }
    if(!std::isfinite(focalLength) || focalLength <= 0.0f) {
        throw std::invalid_argument("VPP depth prior requires a finite positive focal length");
    }
    const double numerator = static_cast<double>(focalLength) * baselineMm * 16.0;
    updateDepthToDisparityLut(numerator);
    if(disparityImage.width() != depth.width() || disparityImage.height() != depth.height()) {
        disparityImage = imgproc::Image(depth.width(), depth.height(), imgproc::Elem::F32, 1);
    }
    const auto disparity = disparityImage.view();
    for(int y = 0; y < depth.height(); ++y) {
        const auto* depthRow = depth.row<uint16_t>(y);
        auto* disparityRow = disparity.row<float>(y);
        for(int x = 0; x < depth.width(); ++x) {
            disparityRow[x] = depthToDisparityLut[depthRow[x]];
        }
    }
    return disparity;
}

float Vpp::resolveBaselineMm(const std::shared_ptr<dai::ImgFrame>& leftIn, const std::shared_ptr<dai::ImgFrame>& rightIn) {
    if(baselineMm > 0.0f) return baselineMm;

    const auto translation = leftIn->getTransformation().getTranslationVectorTo(rightIn->getTransformation(), false, LengthUnit::MILLIMETER);
    const float fromFrames = std::hypot(translation[0], translation[1], translation[2]);
    if(!std::isfinite(fromFrames) || fromFrames <= 0.0f) {
        throw std::runtime_error("VPP depth input requires a finite positive stereo baseline from frame extrinsics");
    }
    baselineMm = fromFrames;
    logger->info("VPP node: stereo baseline {:.3f} mm from frame extrinsics", baselineMm);
    return baselineMm;
}

void Vpp::sendData(const std::shared_ptr<dai::ImgFrame>& leftOutFrame, const std::shared_ptr<dai::ImgFrame>& rightOutFrame) {
    {
        auto blockEvent = this->outputBlockEvent();
        sendLeft(leftOutFrame);
        sendRight(rightOutFrame);
    }
}

std::shared_ptr<MessageGroup> Vpp::getMessageGroup() {
    return syncedInputs.get<MessageGroup>();
}

void Vpp::copyFrameToGray(const imgproc::ImageView& dst, const ImgFrame& src) {
    if(src.getWidth() == 0 || src.getHeight() == 0 || src.getData().empty()) {
        throw std::runtime_error("Vpp::copyFrameToGray: Source frame is empty.");
    }

    const auto type = src.getType();
    if(utility::framePixelsIsView(type, utility::FramePixels::Gray)) {
        imgproc::copy(imgproc::planeView(src, 0), dst);
    } else if(utility::framePixelsSupported(type, utility::FramePixels::Gray)) {
        utility::convertFramePixels(src, utility::FramePixels::Gray, dst);
    }
}

imgproc::ImageView Vpp::prepareGrayOutputFrame(std::shared_ptr<dai::ImgFrame>& outputFrame, const std::shared_ptr<dai::ImgFrame>& inputFrame) {
    if(!inputFrame) {
        throw std::invalid_argument("Vpp::prepareGrayOutputFrame: Input frame is null.");
    }

    constexpr uint32_t hwHeightAlignment = 32;
    const auto alignedHeight = (inputFrame->getHeight() + hwHeightAlignment - 1) / hwHeightAlignment * hwHeightAlignment;
    const auto width = static_cast<size_t>(inputFrame->getWidth());
    const auto outputSize = width * alignedHeight;
    outputFrame = std::make_shared<ImgFrame>(outputSize);
    outputFrame->setMetadata(inputFrame);
    outputFrame->setType(ImgFrame::Type::GRAY8);
    outputFrame->setSize(inputFrame->getWidth(), inputFrame->getHeight());
    outputFrame->setStride(inputFrame->getWidth());

    return imgproc::ImageView::wrap(outputFrame->getData().data(),
                                    outputSize,
                                    static_cast<int>(inputFrame->getWidth()),
                                    static_cast<int>(inputFrame->getHeight()),
                                    static_cast<std::int64_t>(width),
                                    imgproc::Elem::U8,
                                    1);
}

bool Vpp::loadData(imgproc::ImageView& leftImg,
                   imgproc::ImageView& rightImg,
                   imgproc::ConstImageView& disparityView,
                   imgproc::ConstImageView& confidenceView,
                   std::shared_ptr<dai::ImgFrame>& leftOutFrame,
                   std::shared_ptr<dai::ImgFrame>& rightOutFrame) {
    std::shared_ptr<MessageGroup> syncedIn;
    std::shared_ptr<dai::ImgFrame> leftIn;
    std::shared_ptr<dai::ImgFrame> rightIn;
    std::shared_ptr<dai::ImgFrame> disparityIn;
    std::shared_ptr<dai::ImgFrame> confidenceIn;
    std::shared_ptr<dai::ImgFrame> depthIn;
    {
        auto blockEvent = this->inputBlockEvent();
        syncedIn = getMessageGroup();
        if(!syncedIn) return false;
        depthIn = syncedIn->get<ImgFrame>("depth");
        leftIn = syncedIn->get<ImgFrame>(leftInputName);
        rightIn = syncedIn->get<ImgFrame>(rightInputName);
        disparityIn = syncedIn->get<ImgFrame>(disparityName);
        confidenceIn = syncedIn->get<ImgFrame>(confidenceName);
    }
    if(!leftIn || !rightIn || (!disparityIn && !depthIn)) {
        return false;
    }

    if(depthIn && disparityIn) {
        throw std::invalid_argument("VPP expects either depth or disparity, not both");
    }

    leftImg = prepareGrayOutputFrame(leftOutFrame, leftIn);
    rightImg = prepareGrayOutputFrame(rightOutFrame, rightIn);
    copyFrameToGray(leftImg, *leftIn);
    copyFrameToGray(rightImg, *rightIn);

    if(leftImg.size() != rightImg.size()) {
        throw std::runtime_error("VPP node: the left and the right image must have the same size");
    }
    if(depthIn) {
        if(depthIn->getType() != ImgFrame::Type::RAW16 || depthIn->getWidth() != leftIn->getWidth() || depthIn->getHeight() != leftIn->getHeight()) {
            throw std::invalid_argument("VPP depth must be RAW16 millimetres aligned to the full rectified left image");
        }
        const auto intrinsics = leftIn->getTransformation().getIntrinsicMatrix();
        disparityView =
            buildDisparityPrior(imgproc::planeView(static_cast<const ImgFrame&>(*depthIn), 0), intrinsics.at(0).at(0), resolveBaselineMm(leftIn, rightIn));
    } else {
        disparityView = convertUintMatToFloat(*disparityIn, disparityImage);
    }
    if(leftImg.width() < disparityView.width() || leftImg.height() < disparityView.height()) {
        throw std::runtime_error(
            "Unsupported disparity size: Disparity map is larger than the left image. "
            "Expected disparity <= left image size, but got "
            + std::to_string(disparityView.width()) + "x" + std::to_string(disparityView.height()) + " vs " + std::to_string(leftImg.width()) + "x"
            + std::to_string(leftImg.height()));
    }

    if(!confidenceIn) {
        confidenceView = imgproc::ConstImageView();
    } else {
        confidenceView = convertUintMatToFloat(*confidenceIn, confidenceImage);
        if(disparityView.size() != confidenceView.size()) {
            throw std::runtime_error("VPP node: the confidence must have the size of the disparity");
        }
    }
    return true;
}

void Vpp::run() {
    logger->info("{} running on {}.", this->getName(), runOnHost() ? "host" : "device");

    vppImpl = std::make_unique<VppImpl>(*initialConfig);

    logger->info("VPP node: Initialized with initialConfig:");

    while(mainLoop()) {
        auto tAbsoluteBeginning = std::chrono::steady_clock::now();

        auto vppConfig = inputConfig.tryGet<VppConfig>();
        if(vppConfig) {
            logger->info("VPP node: Setting config ...");
            vppImpl->setConfig(*vppConfig);
            maxFPS = vppConfig->maxFPS;
        }

        logger->trace("VPP node: loading data...");
        std::shared_ptr<dai::ImgFrame> leftOutFrame;
        std::shared_ptr<dai::ImgFrame> rightOutFrame;
        imgproc::ImageView leftOutFrameView, rightOutFrameView;
        imgproc::ConstImageView disparityView, confidenceView;

        bool loadedCorreclty = loadData(leftOutFrameView, rightOutFrameView, disparityView, confidenceView, leftOutFrame, rightOutFrame);
        if(!loadedCorreclty) {
            logger->error("VPP node : Data were not loaded correctly — skipping frame.");
            continue;
        }
        auto tGotInput = std::chrono::steady_clock::now();

        logger->trace("VPP node: data loaded; img resolution = {} x {}; disparity resolution = {} x {}",
                      leftOutFrameView.width(),
                      leftOutFrameView.height(),
                      disparityView.width(),
                      disparityView.height());

        if(vppImpl->getConfig().blending > 0.f) {
            logger->trace("Vpp node: inserting virtual patterns ...");
            vppImpl->process(leftOutFrameView, rightOutFrameView, disparityView, confidenceView);
            logger->trace("Vpp node: inserting done ...");
        }

        auto tProcessed = std::chrono::steady_clock::now();
        sendData(leftOutFrame, rightOutFrame);
        logger->trace("Vpp node: data sent ...");
        auto tAbsoluteEnd = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(tAbsoluteEnd - tAbsoluteBeginning);
        dai::gate::logTiming(logger, this->getName(), tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);

        if(maxFPS > 0) {
            int64_t targetMs = 1000 / maxFPS;
            if(elapsed.count() < targetMs) {
                std::this_thread::sleep_for(std::chrono::milliseconds(targetMs - elapsed.count()));
            }
        }
    }
}

}  // namespace gate
}  // namespace dai
