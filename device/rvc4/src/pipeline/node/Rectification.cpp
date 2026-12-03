#include "Rectification.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace dai {
namespace gate {

Rectification::WarpState::~WarpState() {
    wait();
}

int Rectification::WarpState::wait() {
    if(!pending) return 0;
    const auto status = warp->Wait();
    pending = false;
    outputInFlight.reset();
    return status;
}

void Rectification::WarpState::reset() {
    wait();
    warp.reset();
    meshesLoaded.fill(false);
    outputPools = {};
    inputStaging = {};
}

bool Rectification::WarpState::supports(const RemapFrame& frame) {
    const auto width = frame.output->getWidth();
    const auto height = frame.output->getHeight();
    return width != 0 && height != 0 && frame.input->getWidth() == width && frame.input->getHeight() == height && width % 8 == 0 && height % 8 == 0
           && (frame.input->getType() == ImgFrame::Type::RAW8 || frame.input->getType() == ImgFrame::Type::GRAY8)
           && (frame.output->getType() == ImgFrame::Type::RAW8 || frame.output->getType() == ImgFrame::Type::GRAY8);
}

bool Rectification::WarpState::matches(const RemapFrame& frame) const {
    return !warp
           || (width == frame.input->getWidth() && height == frame.input->getHeight() && width == frame.output->getWidth()
               && height == frame.output->getHeight());
}

bool Rectification::WarpState::prepare(const RemapFrame& frame, size_t inputIndex) {
    const auto& input = frame.input;
    const auto& output = frame.output;
    const auto& mapX = frame.mapX;
    const auto& mapY = frame.mapY;
    if(pending) throw std::logic_error("Hardware remap: wait for the previous image before submitting another");
    if(!input || !output) throw std::invalid_argument("Hardware remap requires input and output frames");
    constexpr uint32_t step = 8;
    const auto width = output->getWidth();
    const auto height = output->getHeight();
    if(!supports(frame)) return false;

    if(mapX.type() != CV_32FC1 || mapY.type() != CV_32FC1 || mapX.size() != mapY.size() || mapX.cols != static_cast<int>(width + 1)
       || mapX.rows != static_cast<int>(height + 1)) {
        throw std::invalid_argument("Hardware remap requires float maps including the output's last mesh row and column");
    }
    if(!matches(frame)) reset();
    if(!warp) {
        auto dispatcher = std::make_unique<WarpDispatcher>();
        if(dispatcher->Open() != 0) throw std::runtime_error("Hardware remap: warp open failed");
        WarpProperties config;
        config.outputWidth = width;
        config.outputHeight = height;
        config.meshWidth = width / step + 1;
        config.meshHeight = height / step + 1;
        config.interpolation = Interpolation::BILINEAR;
        const auto status = dispatcher->Init(config, width, height, ImgFrame::Type::RAW8, ImgFrame::Type::RAW8);
        if(status != 0) throw std::runtime_error("Hardware remap: warp init failed: " + std::to_string(status));

        warp = std::move(dispatcher);
        this->width = width;
        this->height = height;
    }
    if(!meshesLoaded[inputIndex]) {
        auto sample = [](const cv::Mat& map, uint32_t x, uint32_t y) {
            const auto x0 = x == 0 ? 0 : x - 1;
            const auto y0 = y == 0 ? 0 : y - 1;
            const float tx = x == 0 ? -0.5f : 0.5f;
            const float ty = y == 0 ? -0.5f : 0.5f;
            const float top = (1 - tx) * map.at<float>(y0, x0) + tx * map.at<float>(y0, x0 + 1);
            const float bottom = (1 - tx) * map.at<float>(y0 + 1, x0) + tx * map.at<float>(y0 + 1, x0 + 1);
            return (1 - ty) * top + ty * bottom + 0.5f;
        };
        std::vector<double> gridX, gridY;
        const auto meshSize = static_cast<size_t>(width / step + 1) * (height / step + 1);
        gridX.reserve(meshSize);
        gridY.reserve(meshSize);
        for(uint32_t y = 0; y <= height; y += step) {
            for(uint32_t x = 0; x <= width; x += step) {
                gridX.push_back(sample(mapX, x, y));
                gridY.push_back(sample(mapY, x, y));
            }
        }
        warp->SetWarpMesh(gridX, gridY, inputIndex);
        meshesLoaded[inputIndex] = true;
    }

    return true;
}

std::shared_ptr<ImgFrame> Rectification::WarpState::prepareBuffers(const RemapFrame& frame, size_t inputIndex) {
    const auto& input = frame.input;
    const auto& output = frame.output;
    auto& dispatcher = *warp;
    auto warpInput = std::make_shared<ImgFrame>();
    warpInput->setMetadata(*input);
    warpInput->data = AcceleratorMemory::convertZeroCopy(input->data);
    if(!warpInput->data) {
        const auto size = std::max<size_t>(input->data->getSize(), dispatcher.getMinInImgSize());
        auto& staging = inputStaging[inputIndex];
        if(!staging || staging->getMaxSize() < size) staging = AcceleratorMemory::create(size);
        std::memcpy(staging->getData().data(), input->data->getData().data(), input->data->getSize());
        staging->setSize(input->data->getSize());
        warpInput->data = staging;
    }
    auto& pool = outputPools[inputIndex];
    if(!pool) pool = std::make_shared<Pool<ImgFrame>>(4, dispatcher.getMinOutImgSize());
    if(auto buffer = pool->tryGet()) {
        output->data = std::shared_ptr<Memory>(buffer, buffer->data.get());
    } else {
        output->data = AcceleratorMemory::create(dispatcher.getMinOutImgSize());
    }
    output->setStride(output->getWidth());
    output->fb.p1Offset = output->fb.p2Offset = output->fb.p3Offset = 0;
    return warpInput;
}

void Rectification::WarpState::runAsync(const RemapFrame& frame, const std::shared_ptr<ImgFrame>& input, size_t inputIndex) {
    warp->RunAsync(input, frame.output, inputIndex);
    const auto& output = frame.output;
    outputInFlight = output;
    pending = true;
}

void Rectification::markHardwareUnavailable(const std::string& reason) {
    hardwareUnavailable = true;
    warp.reset();
    if(properties.backend == Backend::HW) {
        logger->warn("Rectification: HW backend is selected but the hardware warp is not available ({}). Using AUTO instead.", reason);
    } else {
        logger->warn("Rectification: hardware warp unavailable ({}), using CPU", reason);
    }
}

bool Rectification::hardwareSupportsPair(const RemapFrame& left, const RemapFrame& right) {
    return WarpState::supports(left) && WarpState::supports(right) && left.output->getWidth() == right.output->getWidth()
           && left.output->getHeight() == right.output->getHeight();
}

void Rectification::remapPairHardware(const RemapFrame& left, const RemapFrame& right) {
    auto wait = [&]() {
        const auto status = warp.wait();
        if(status != 0) throw std::runtime_error("Rectification: hardware warp failed: " + std::to_string(status));
    };
    if(hardwareSupportsPair(left, right)) {
        warp.prepare(left, 0);
        warp.prepare(right, 1);
        const auto leftInput = warp.prepareBuffers(left, 0);
        warp.runAsync(left, leftInput, 0);
        try {
            const auto rightInput = warp.prepareBuffers(right, 1);
            wait();
            warp.runAsync(right, rightInput, 1);
            wait();
        } catch(...) {
            warp.wait();
            throw;
        }
        return;
    }
    const std::array<const RemapFrame*, 2> frames = {&left, &right};
    for(size_t side = 0; side < frames.size(); ++side) {
        const auto& frame = *frames[side];
        if(warp.prepare(frame, side)) {
            const auto input = warp.prepareBuffers(frame, side);
            warp.runAsync(frame, input, side);
            wait();
        } else {
            runOnCpu(static_cast<uint64_t>(frame.output->getWidth()) * frame.output->getHeight(), [&] { dai::node::Rectification::remapFrame(frame); });
        }
    }
}

bool Rectification::tryRemapPairHardware(const RemapFrame& left, const RemapFrame& right, bool cpuForUnsupportedFrames) {
    if(hardwareUnavailable) return false;
    if(!cpuForUnsupportedFrames && !hardwareSupportsPair(left, right)) return false;
    try {
        remapPairHardware(left, right);
        return true;
    } catch(const std::runtime_error& error) {
        markHardwareUnavailable(error.what());
        return false;
    }
}

void Rectification::remapPairCpu(const RemapFrame& left, const RemapFrame& right, bool mapsChanged) {
    const auto pixels = [](const RemapFrame& frame) { return static_cast<uint64_t>(frame.output->getWidth()) * frame.output->getHeight(); };
    runOnCpu(std::max(pixels(left), pixels(right)), [&] { dai::node::Rectification::remapPair(left, right, mapsChanged); });
}

void Rectification::remapPair(const RemapFrame& left, const RemapFrame& right, bool mapsChanged) {
    if(mapsChanged) warp.reset();
    switch(properties.backend) {
        case Backend::CPU:
            break;
        case Backend::HW:
            if(tryRemapPairHardware(left, right, true)) return;
            break;
        case Backend::GPU:
        case Backend::AUTO:
            if(tryRemapPairHardware(left, right, false)) return;
            break;
        default:
            throw std::invalid_argument("Rectification: unknown backend");
    }
    remapPairCpu(left, right, mapsChanged);
}

}  // namespace gate
}  // namespace dai
