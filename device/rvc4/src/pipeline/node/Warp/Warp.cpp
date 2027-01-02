#include "Warp.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <magic_enum/magic_enum.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "pipeline/NodeTiming.hpp"
#include "utilities/AcceleratorMemory.hpp"

template <typename T>
T ALIGN_UP(T value, uintptr_t align) {
    uintptr_t val = static_cast<uintptr_t>(value);
    uintptr_t SECTION_ALIGNMENT_SIZE = align;
    return ((((val) + (SECTION_ALIGNMENT_SIZE)-1)) & ~((SECTION_ALIGNMENT_SIZE)-1));
};

namespace dai {
namespace gate {

void Warp::run() {
    using namespace std::chrono;
    logger->info("{} running on {}.", this->getName(), runOnHost() ? "host" : "device");
    std::shared_ptr<ImgFrame> outImage;

    std::optional<std::pair<unsigned int, unsigned int>> initializedFor;
    std::shared_ptr<AcceleratorMemory> inputStaging;
    auto warpConfig = properties;

    warpDispatcher = std::make_unique<WarpDispatcher>();

    std::shared_ptr<ImgFrame> inImage = nullptr;
    std::vector<double> rawGridX, rawGridY;

    if(properties.meshUri.empty()) throw std::runtime_error("Warp: RVC4 needs a warp mesh; set one with setWarpMesh");
    auto meshResource = loadResource(properties.meshUri);
    logger->info("Mesh data read {}", meshResource.size());
    WarpDispatcher::ParseMeshResourceData(meshResource, properties.meshWidth, properties.meshHeight, rawGridX, rawGridY);

    while(mainLoop()) {
        auto tAbsoluteBeginning = steady_clock::now();
        microseconds wastedTime = 0ms;

        logger->info("Waiting for image.");

        inImage = inputImage.get<ImgFrame>();
        auto tGotInput = steady_clock::now();
        const auto type = inImage->getType();
        if(type != ImgFrame::Type::GRAY8 && type != ImgFrame::Type::RAW8 && type != ImgFrame::Type::NV12 && type != ImgFrame::Type::YUV420p) {
            throw std::runtime_error("Warp: frame type " + std::string(magic_enum::enum_name(type))
                                     + " is not supported on RVC4; use GRAY8, RAW8, or NV12 or YUV420p for a GRAY8 output of the Y plane");
        }
        const auto outputType = type == ImgFrame::Type::RAW8 ? ImgFrame::Type::RAW8 : ImgFrame::Type::GRAY8;
        constexpr auto hardwareType = ImgFrame::Type::GRAY8;
        const auto inputSize = std::make_pair(inImage->getWidth(), inImage->getHeight());
        if(initializedFor != inputSize) {
            auto t1 = steady_clock::now();

            if(initializedFor) warpDispatcher->Close();
            if(properties.outputWidth == 0 || properties.outputHeight == 0) {
                warpConfig.outputWidth = static_cast<int>(inImage->getWidth());
                warpConfig.outputHeight = static_cast<int>(inImage->getHeight());
            }
            warpDispatcher->Open();
            warpDispatcher->Init(warpConfig, inImage->getWidth(), inImage->getHeight(), hardwareType, hardwareType);
            warpDispatcher->SetWarpMesh(rawGridX, rawGridY);
            initializedFor = inputSize;

            auto t2 = steady_clock::now();
            logger->info("Initialize wrap time: {}us", duration_cast<microseconds>(t2 - t1).count());
        }

        auto warpInput = std::make_shared<ImgFrame>();
        {
            auto t1 = steady_clock::now();
            warpInput->setMetadata(*inImage);
            warpInput->setType(hardwareType);
            const size_t width = inImage->getWidth();
            const size_t height = inImage->getHeight();
            const size_t stride = ALIGN_UP(width, WarpDispatcher::ROW_ALIGNMENT);
            const size_t minSize = std::max<size_t>(stride * height, warpDispatcher->getMinInImgSize());
            const bool hardwareRows = inImage->getStride() == stride && inImage->fb.p1Offset == 0;
            warpInput->data = hardwareRows ? AcceleratorMemory::convertZeroCopy(inImage->data) : nullptr;
            if(!warpInput->data || warpInput->data->getMaxSize() < minSize) {
                if(!inputStaging || inputStaging->getMaxSize() < minSize) inputStaging = AcceleratorMemory::create(minSize);
                const auto source = inImage->getData();
                if(inImage->getStride() < width || source.size() < inImage->fb.p1Offset + (height - 1) * inImage->getStride() + width) {
                    throw std::runtime_error("Warp: the input frame has less data than its size, stride and offset need");
                }
                for(size_t row = 0; row < height; ++row) {
                    std::memcpy(inputStaging->getData().data() + row * stride, source.data() + inImage->fb.p1Offset + row * inImage->getStride(), width);
                }
                warpInput->data = inputStaging;
                warpInput->setStride(stride);
                warpInput->fb.p1Offset = 0;
            }
            auto t2 = steady_clock::now();
            wastedTime += duration_cast<microseconds>(t2 - t1);
            logger->info("Input image convert time: {}us", duration_cast<microseconds>(t2 - t1).count());
        }

        logger->info("Running wrap on received image.");

        outImage = std::make_shared<ImgFrame>();
        outImage->data = dai::AcceleratorMemory::create(warpDispatcher->getMinOutImgSize());
        outImage->setBufferMetadataFrom(inImage);
        outImage->setSourceSize(inImage->fb.width, inImage->fb.height);
        outImage->setSize(warpConfig.outputWidth, warpConfig.outputHeight);
        outImage->setType(hardwareType);

        {
            auto t1 = steady_clock::now();
            warpDispatcher->Run(warpInput, outImage);
            outImage->setType(outputType);
            auto t2 = steady_clock::now();
            logger->info("Input wrap time: {}us", duration_cast<microseconds>(t2 - t1).count());
        }

        auto tProcessed = steady_clock::now();
        out.send(outImage);
        logger->info("Image sent out.");
        auto tAbsoluteEnd = steady_clock::now();
        dai::gate::logTiming(logger, this->getName(), tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);
    }

    warpDispatcher->Close();
}

}  // namespace gate
}  // namespace dai
