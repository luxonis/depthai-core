#include "Warp.hpp"

#include <algorithm>
#include <chrono>
#include <vector>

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
namespace {

std::vector<double> resampleMesh(const std::vector<double>& mesh, int width, int height, int newWidth, int newHeight) {
    std::vector<double> result;
    result.reserve(static_cast<size_t>(newWidth) * newHeight);
    const auto at = [&](int row, int col) { return mesh[static_cast<size_t>(row) * width + col]; };
    for(int row = 0; row < newHeight; ++row) {
        const double v = static_cast<double>(row) * (height - 1) / (newHeight - 1);
        const int top = std::min(static_cast<int>(v), height - 2);
        const double fy = v - top;
        for(int col = 0; col < newWidth; ++col) {
            const double u = static_cast<double>(col) * (width - 1) / (newWidth - 1);
            const int left = std::min(static_cast<int>(u), width - 2);
            const double fx = u - left;
            const double upper = (1 - fx) * at(top, left) + fx * at(top, left + 1);
            const double lower = (1 - fx) * at(top + 1, left) + fx * at(top + 1, left + 1);
            result.push_back((1 - fy) * upper + fy * lower);
        }
    }
    return result;
}

}  // namespace

void Warp::run() {
    using namespace std::chrono;
    logger->info("{} running on {}.", this->getName(), runOnHost() ? "host" : "device");
    std::shared_ptr<ImgFrame> outImage;

    bool initialized = false;

    warpDispatcher = std::make_unique<WarpDispatcher>();

    std::shared_ptr<ImgFrame> inImage = nullptr;
    std::vector<double> rawGridX, rawGridY;
    auto warpConfig = properties;

    if(!properties.meshUri.empty()) {
        auto meshResource = loadResource(properties.meshUri);
        logger->info("Mesh data read {}", meshResource.size());
        WarpDispatcher::ParseMeshResourceData(meshResource, properties.meshWidth, properties.meshHeight, rawGridX, rawGridY);
    } else {
        logger->error("No mesh data. Exit");
        return;
    }
    constexpr int minHardwareMeshPoints = 3;
    if(std::min(properties.meshWidth, properties.meshHeight) == 2) {
        warpConfig.meshWidth = std::max(properties.meshWidth, minHardwareMeshPoints);
        warpConfig.meshHeight = std::max(properties.meshHeight, minHardwareMeshPoints);
        rawGridX = resampleMesh(rawGridX, properties.meshWidth, properties.meshHeight, warpConfig.meshWidth, warpConfig.meshHeight);
        rawGridY = resampleMesh(rawGridY, properties.meshWidth, properties.meshHeight, warpConfig.meshWidth, warpConfig.meshHeight);
    }

    while(mainLoop()) {
        auto tAbsoluteBeginning = steady_clock::now();
        microseconds wastedTime = 0ms;

        logger->info("Waiting for image.");

        inImage = inputImage.get<ImgFrame>();
        auto tGotInput = steady_clock::now();
        {
            auto t1 = steady_clock::now();
            inImage->data = AcceleratorMemory::convert(inImage->data);
            auto t2 = steady_clock::now();
            wastedTime += duration_cast<microseconds>(t2 - t1);
            logger->info("Input image convert time: {}us", duration_cast<microseconds>(t2 - t1).count());
        }

        if(!initialized) {
            initialized = true;

            auto t1 = steady_clock::now();

            warpDispatcher->Open();
            warpDispatcher->Init(warpConfig, inImage->fb.width, inImage->fb.height, inImage->fb.type, inImage->fb.type);
            warpDispatcher->SetWarpMesh(rawGridX, rawGridY);

            auto t2 = steady_clock::now();
            logger->info("Initialize wrap time: {}us", duration_cast<microseconds>(t2 - t1).count());
        }

        logger->info("Running wrap on received image.");

        outImage = std::make_shared<ImgFrame>();
        outImage->data = dai::AcceleratorMemory::create(warpDispatcher->getMinOutImgSize());
        outImage->setBufferMetadataFrom(inImage);
        outImage->setSourceSize(inImage->fb.width, inImage->fb.height);
        outImage->setSize(properties.outputWidth, properties.outputHeight);
        outImage->setType(inImage->fb.type);

        {
            auto t1 = steady_clock::now();
            warpDispatcher->Run(inImage, outImage);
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
