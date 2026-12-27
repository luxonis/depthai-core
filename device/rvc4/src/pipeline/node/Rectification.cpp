#include "Rectification.hpp"

#include <algorithm>
#include <cstring>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "utilities/GpuAvailability.hpp"

namespace dai {
namespace gate {

namespace {

class KeptBuffer : public cv::MatAllocator {  // makes getCvFrame write its result into a buffer that stays between frames
   public:
    explicit KeptBuffer(span<uint8_t> buffer) : buffer(buffer) {}
    cv::UMatData* allocate(int dims, const int* sizes, int type, void* data, size_t* step, cv::AccessFlag flags, cv::UMatUsageFlags usageFlags) const override {
        std::vector<size_t> steps(dims);
        size_t total = CV_ELEM_SIZE(type);
        for(int i = dims - 1; i >= 0; --i) {
            steps[i] = total;
            total *= sizes[i];
        }
        if(data != nullptr || total > buffer.size()) return cv::Mat::getStdAllocator()->allocate(dims, sizes, type, data, step, flags, usageFlags);
        if(step != nullptr) std::copy(steps.begin(), steps.end(), step);
        auto* u = new cv::UMatData(this);
        u->data = u->origdata = buffer.data();
        u->size = total;
        return u;
    }
    bool allocate(cv::UMatData* u, cv::AccessFlag accessFlags, cv::UMatUsageFlags usageFlags) const override {
        return cv::Mat::getStdAllocator()->allocate(u, accessFlags, usageFlags);
    }
    void deallocate(cv::UMatData* u) const override {
        delete u;
    }

   private:
    span<uint8_t> buffer;
};

const std::shared_ptr<DmaHeapMemory>& keptMemory(std::shared_ptr<DmaHeapMemory>& memory, size_t size) {
    if(!memory || memory->getSize() != size) memory = std::make_shared<DmaHeapMemory>(size);
    return memory;
}

}  // namespace

Rectification::WarpState::~WarpState() {
    wait();
}

int Rectification::WarpState::wait() {
    if(!pending) return 0;
    pending = false;  // Before Wait: when it throws, the work has ended and must not be waited for again
    return warp->Wait();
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

void Rectification::WarpState::prepare(const RemapFrame& frame, size_t inputIndex) {
    const auto& input = frame.input;
    const auto& output = frame.output;
    const auto& mapX = frame.mapX;
    const auto& mapY = frame.mapY;
    if(pending) throw std::logic_error("Hardware remap: wait for the previous image before submitting another");
    if(!input || !output) throw std::invalid_argument("Hardware remap requires input and output frames");
    constexpr uint32_t step = 8;
    const auto width = output->getWidth();
    const auto height = output->getHeight();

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
        warp->SetWarpMeshFromMaps(mapX, mapY, width, height, step, 0.5f, inputIndex);  // The maps are at pixel centers, the mesh at pixel corners
        meshesLoaded[inputIndex] = true;
    }
}

std::shared_ptr<ImgFrame> Rectification::WarpState::prepareBuffers(const RemapFrame& frame, size_t inputIndex) {
    const auto& input = frame.input;
    const auto& output = frame.output;
    auto& dispatcher = *warp;
    auto warpInput = std::make_shared<ImgFrame>();
    warpInput->setMetadata(*input);
    warpInput->data = AcceleratorMemory::convertZeroCopy(input->data);
    if(!warpInput->data || warpInput->data->getMaxSize() < dispatcher.getMinInImgSize()) {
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
    constexpr uint32_t evaRowStrideAlignment = 128;
    const uint32_t stride = (output->getWidth() + evaRowStrideAlignment - 1) / evaRowStrideAlignment * evaRowStrideAlignment;
    if(output->data->getMaxSize() < static_cast<size_t>(stride) * output->getHeight()) {
        throw std::runtime_error("Hardware remap: the output buffer is smaller than the padded image");
    }
    output->setStride(stride);
    output->fb.p1Offset = output->fb.p2Offset = output->fb.p3Offset = 0;
    return warpInput;
}

void Rectification::WarpState::packRows(ImgFrame& output) {
    const size_t width = output.getWidth();
    const size_t stride = output.getStride();
    if(stride == width) return;
    auto* data = output.data->getData().data();
    for(size_t row = 1; row < output.getHeight(); ++row) std::memmove(data + row * width, data + row * stride, width);
    output.setStride(width);
}

void Rectification::WarpState::runAsync(const RemapFrame& frame, const std::shared_ptr<ImgFrame>& input, size_t inputIndex) {
    warp->RunAsync(input, frame.output, inputIndex);  // The dispatcher keeps both buffers until Wait
    pending = true;
}

void Rectification::markGpuUnavailable(const std::string& reason) {
    gpuUnavailable = true;
    gpu.warp.reset();
    if(properties.backend == Backend::GPU) {
        logger->warn("Rectification: GPU backend is selected but the GPU is not available ({}). Using AUTO instead.", reason);
    } else {
        logger->warn("Rectification: GPU unavailable ({}), using CPU", reason);
    }
}

void Rectification::markHardwareUnavailable(const std::string& reason) {
    hardwareUnavailable = true;
    warp.reset();
    if(properties.backend == Backend::HW) {
        logger->warn("Rectification: HW backend is selected but the hardware warp is not available ({}). Using AUTO instead.", reason);
    } else {
        logger->warn("Rectification: hardware warp unavailable ({}), using GPU or CPU", reason);
    }
}

bool Rectification::gpuReady() {
    if(gpuUnavailable) return false;
    if(gpu.warp) return true;
    if(!utils::hasGPU()) {
        const std::string reason = "Adreno GPU driver unavailable; check that KGSL is enabled in the device OS";
        if(properties.backend == Backend::GPU) {
            markGpuUnavailable(reason);
        } else {
            gpuUnavailable = true;
            logger->info("Rectification: GPU unavailable ({}), using CPU", reason);
        }
        return false;
    }
    auto warp = std::make_unique<WarpGPUMesh>();
    warp->setLogger(logger);
    if(!warp->init(2)) {
        markGpuUnavailable("OpenCL initialization failed");
        return false;
    }
    gpu.warp = std::move(warp);
    logger->debug("Rectification using OpenCL GPU with dense maps");
    return true;
}

std::optional<Rectification::GpuState::Inputs> Rectification::GpuState::convertInputs(const RemapFrame& left, const RemapFrame& right) {
    const std::array<const RemapFrame*, 2> frames = {&left, &right};
    Inputs inputs;
    for(size_t side = 0; side < frames.size(); ++side) {
        const auto& frame = *frames[side];
        const auto width = frame.output->getWidth();
        const auto height = frame.output->getHeight();
        if(frame.mapX.type() != CV_32FC1 || frame.mapY.type() != CV_32FC1 || frame.mapX.size() != frame.mapY.size() || frame.mapX.cols < static_cast<int>(width)
           || frame.mapX.rows < static_cast<int>(height)) {
            throw std::invalid_argument("Rectification: invalid GPU remapping maps");
        }
        inputs.frames[side] = frame.input;
        if(frame.input->getType() == ImgFrame::Type::RAW8 || frame.input->getType() == ImgFrame::Type::GRAY8) continue;
        const auto& kept = keptMemory(convertedInput[side], static_cast<size_t>(frame.input->getWidth()) * frame.input->getHeight() * 3);
        const DmaHeapMemory::CpuAccessGuard access(*kept, DmaHeapMemory::CpuSyncAccess::Write);
        KeptBuffer allocator(kept->getData());
        const auto image = frame.input->getCvFrame(&allocator);
        if(image.type() != CV_8UC1 && image.type() != CV_8UC3) return std::nullopt;
        if(image.data != kept->getData().data()) {
            cv::Mat stored(image.rows, image.cols, image.type(), kept->getData().data());
            image.copyTo(stored);
        }
        inputs.color[side] = image.channels() == 3;
        inputs.frames[side] = std::make_shared<ImgFrame>();
        inputs.frames[side]->setType(inputs.color[side] ? ImgFrame::Type::BGR888i : ImgFrame::Type::GRAY8);
        inputs.frames[side]->setSize(image.cols, image.rows);
        inputs.frames[side]->setStride(image.cols * image.channels());
        inputs.frames[side]->data = kept;
    }
    return inputs;
}

void Rectification::GpuState::remap(const RemapFrame& left, const RemapFrame& right, const Inputs& inputs) {
    const std::array<const RemapFrame*, 2> frames = {&left, &right};
    std::array<std::shared_ptr<OffsetMemory>, 2> sources, destinations;
    try {
        for(size_t side = 0; side < frames.size(); ++side) {
            const auto& frame = *frames[side];
            const auto& input = inputs.frames[side];
            const auto width = frame.output->getWidth();
            const auto height = frame.output->getHeight();
            const uint32_t channels = inputs.color[side] ? 3 : 1;
            sources[side] = ConvertedOffsetMemory::convert(input->data)->offset(input->fb.p1Offset);
            if(inputs.color[side]) {
                destinations[side] = keptMemory(colorOutput[side], static_cast<size_t>(width) * height * channels);
            } else {
                frame.output->data = std::make_shared<DmaHeapMemory>(static_cast<size_t>(width) * height);
                frame.output->setType(frame.input->getType());
                frame.output->setStride(width);
                frame.output->fb.p1Offset = frame.output->fb.p2Offset = frame.output->fb.p3Offset = 0;
                destinations[side] = ConvertedOffsetMemory::convert(frame.output->data);
            }

            DenseMapConfig config;
            config.srcWidth = input->getWidth();
            config.srcHeight = input->getHeight();
            config.srcStrideBytes = input->getStride();
            config.dstWidth = width;
            config.dstHeight = height;
            config.dstStrideBytes = width * channels;
            config.channels = channels;
            if(!warp->setDenseMap(static_cast<int>(side), config, frame.mapX.ptr<float>(), frame.mapY.ptr<float>(), frame.mapX.step1(), mapVersion)) {
                throw std::runtime_error("failed to build GPU maps");
            }
            warp->enqueueWarpPlane(static_cast<int>(side), sources[side], destinations[side]);
        }
        warp->warp();
    } catch(...) {
        try {
            warp->warp();
        } catch(...) {
        }
        throw;
    }
    for(size_t side = 0; side < frames.size(); ++side) {
        if(inputs.color[side]) {
            auto& frame = *frames[side];
            const DmaHeapMemory::CpuAccessGuard access(*colorOutput[side], DmaHeapMemory::CpuSyncAccess::Read);
            const cv::Mat warped(frame.output->getHeight(), frame.output->getWidth(), CV_8UC3, colorOutput[side]->getData().data());
            frame.output->setCvFrame(warped, frame.input->getType());
        }
    }
}

bool Rectification::tryRemapPairGpu(const RemapFrame& left, const RemapFrame& right) {
    if(!gpuReady()) return false;
    const auto inputs = gpu.convertInputs(left, right);
    if(!inputs) {
        if(properties.backend == Backend::GPU && !gpuInputWarned) {
            gpuInputWarned = true;
            logger->warn("Rectification: GPU backend supports only 8-bit gray and color inputs. Using AUTO instead.");
        }
        return false;
    }
    try {
        gpu.remap(left, right, *inputs);
    } catch(const std::runtime_error& error) {
        markGpuUnavailable(error.what());
        return false;
    }
    return true;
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
    warp.prepare(left, 0);
    warp.prepare(right, 1);
    const auto leftInput = warp.prepareBuffers(left, 0);
    warp.runAsync(left, leftInput, 0);
    try {
        const auto rightInput = warp.prepareBuffers(right, 1);  // Copied while EVA warps the left image
        wait();
        warp.runAsync(right, rightInput, 1);
        WarpState::packRows(*left.output);  // While EVA warps the right image
        wait();
        WarpState::packRows(*right.output);
    } catch(...) {
        warp.wait();
        throw;
    }
}

bool Rectification::tryRemapPairHardware(const RemapFrame& left, const RemapFrame& right) {
    if(hardwareUnavailable || !hardwareSupportsPair(left, right)) return false;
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
    if(mapsChanged) {
        warp.reset();
        ++gpu.mapVersion;
    }
    switch(properties.backend) {
        case Backend::CPU:
            break;
        case Backend::GPU:
            if(tryRemapPairGpu(left, right)) return;
            if(tryRemapPairHardware(left, right)) return;
            break;
        case Backend::HW:  // Pairs that EVA does not support fall back like AUTO
        case Backend::AUTO:
            if(tryRemapPairHardware(left, right)) return;
            if(tryRemapPairGpu(left, right)) return;
            break;
        default:
            throw std::invalid_argument("Rectification: unknown backend");
    }
    remapPairCpu(left, right, mapsChanged);
}

}  // namespace gate
}  // namespace dai
