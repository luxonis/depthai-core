#include "Rectification.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "imgproc/Color.hpp"
#include "imgproc/FrameViews.hpp"
#include "pipeline/node/ImageManip/rvc4/gpu/ImageManipGPU.hpp"
#include "utilities/GpuAvailability.hpp"
#include "utility/ImgFrameView.hpp"

namespace dai {
namespace gate {
namespace {

imgproc::ImageView tightView(Memory& memory, int width, int height, int channels) {
    const auto bytes = memory.getData();
    return imgproc::ImageView::wrap(bytes.data(), bytes.size(), width, height, static_cast<std::int64_t>(width) * channels, imgproc::Elem::U8, channels);
}

const std::shared_ptr<DmaHeapMemory>& keptMemory(std::shared_ptr<DmaHeapMemory>& memory, size_t size) {
    if(!memory || memory->getMaxSize() < size) memory = std::make_shared<DmaHeapMemory>(size);
    return memory;
}

void bgrToFrame(const imgproc::ConstImageView& bgr, ImgFrame& frame, ImgFrame::Type type) {
    using Type = ImgFrame::Type;
    imgproc::prepareOutput(frame, type, bgr.width(), bgr.height());
    const auto out = imgproc::planes(frame);
    switch(type) {
        case Type::RGB888i:
            imgproc::swapRb(bgr, out.view[0]);
            break;
        case Type::BGR888p:
            imgproc::split(bgr, {out.view[0], out.view[1], out.view[2]});
            break;
        case Type::RGB888p:
            imgproc::split(bgr, {out.view[2], out.view[1], out.view[0]});
            break;
        case Type::NV12:
        case Type::NV21:
            imgproc::bgrToYuv420sp({bgr}, out.view[0], out.view[1], type == Type::NV21 ? imgproc::ChromaOrder::VU : imgproc::ChromaOrder::UV);
            break;
        case Type::YUV420p:
            imgproc::bgrToYuv420p({bgr}, out.view[0], out.view[1], out.view[2]);
            break;
        default:
            throw std::invalid_argument("Rectification: no BGR conversion to frame type " + std::to_string(static_cast<int>(type)));
    }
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
    if(pending) throw std::logic_error("Hardware remap: wait for the previous image before submitting another");
    if(!input || !output) throw std::invalid_argument("Hardware remap requires input and output frames");
    constexpr uint32_t step = 8;
    const auto width = output->getWidth();
    const auto height = output->getHeight();

    if(frame.map.size != imgproc::Size{static_cast<int>(width), static_cast<int>(height)}) {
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
        const auto maps = frame.map.floatMaps();
        warp->SetWarpMeshFromMaps(
            maps[0].view(), maps[1].view(), width, height, step, 0.5f, inputIndex);  // The maps are at pixel centers, the mesh at pixel corners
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
    gpu.ready = false;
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
    if(gpu.ready) return true;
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
    if(!dai::gate::gpu::ready()) {
        markGpuUnavailable("OpenCL initialization failed");
        return false;
    }
    gpu.ready = true;
    logger->debug("Rectification using OpenCL GPU with the fixed-point maps of the CPU");
    return true;
}

std::optional<Rectification::GpuState::Inputs> Rectification::GpuState::convertInputs(const RemapFrame& left, const RemapFrame& right) {
    using Type = ImgFrame::Type;
    const std::array<const RemapFrame*, 2> frames = {&left, &right};
    Inputs inputs;
    for(size_t side = 0; side < frames.size(); ++side) {
        const auto& frame = *frames[side];
        const auto& input = *frame.input;
        const auto type = input.getType();
        inputs.frames[side] = frame.input;
        if(type == Type::RAW8 || type == Type::GRAY8) continue;
        if(!dai::utility::framePixelsSupported(type, dai::utility::FramePixels::Bgr) || type == Type::YUV422i) return std::nullopt;
        inputs.color[side] = true;
        if(type == Type::BGR888i) continue;
        inputs.converted[side] = true;
        const auto inWidth = static_cast<int>(input.getWidth());
        const auto inHeight = static_cast<int>(input.getHeight());
        auto converted = std::make_shared<ImgFrame>();
        converted->setSize(input.getWidth(), input.getHeight());
        converted->setType(Type::BGR888i);
        converted->setStride(input.getWidth() * 3);
        converted->data = keptMemory(inputBgr[side], static_cast<size_t>(inWidth) * inHeight * 3);
        const auto bgr = tightView(*converted->data, inWidth, inHeight, 3);
        dai::utility::convertFramePixels(input, dai::utility::FramePixels::Bgr, bgr);
        inputs.frames[side] = converted;
    }
    return inputs;
}

bool Rectification::GpuState::remap(const RemapFrame& left, const RemapFrame& right, const Inputs& inputs) {
    const std::array<const RemapFrame*, 2> frames = {&left, &right};
    std::array<imgproc::gpu::PlaneJob, 2> jobs;
    std::vector<std::shared_ptr<const imgproc::gpu::Buffer>> held;
    for(size_t side = 0; side < frames.size(); ++side) {
        const auto& frame = *frames[side];
        const auto& input = inputs.frames[side];
        const auto width = static_cast<int>(frame.output->getWidth());
        const auto height = static_cast<int>(frame.output->getHeight());
        const int channels = inputs.color[side] ? 3 : 1;
        const auto bytes = static_cast<size_t>(width) * height * channels;
        const auto source = ConvertedOffsetMemory::convert(input->data)->offset(input->fb.p1Offset);
        std::shared_ptr<OffsetMemory> destination;
        if(inputs.converted[side]) {
            destination = keptMemory(outputBgr[side], bytes);
        } else {
            frame.output->data = std::make_shared<DmaHeapMemory>(bytes);
            frame.output->setType(frame.input->getType());
            frame.output->setStride(width * channels);
            frame.output->fb.p1Offset = frame.output->fb.p2Offset = frame.output->fb.p3Offset = 0;
            destination = ConvertedOffsetMemory::convert(frame.output->data);
        }
        const imgproc::Size size{width, height};
        if(mapsVersion != mapVersion || maps[side].view().size() != size) {
            const imgproc::RectI area{0, 0, width, height};
            const auto floats = frame.map.floatMaps();
            maps[side] = imgproc::FixedMap::fromFloat(floats[0].view().roi(area), floats[1].view().roi(area));
            mapCopies[side] = imgproc::gpu::MapCopy(maps[side].view());
        }
        const auto s = source->getOffsetData();
        const auto d = destination->getOffsetData();
        auto& job = jobs[side];
        job.src = imgproc::ConstImageView::wrap(s.data(),
                                                s.size(),
                                                static_cast<int>(input->getWidth()),
                                                static_cast<int>(input->getHeight()),
                                                static_cast<std::int64_t>(input->getStride()),
                                                imgproc::Elem::U8,
                                                channels);
        job.dst = imgproc::ImageView::wrap(d.data(), d.size(), width, height, static_cast<std::int64_t>(width) * channels, imgproc::Elem::U8, channels);
        job.remap = &mapCopies[side];
        if(auto b = dai::gate::gpu::importOf(imports, source)) job.srcBuffer = held.emplace_back(std::move(b)).get();
        if(auto b = dai::gate::gpu::importOf(imports, destination)) job.dstBuffer = held.emplace_back(std::move(b)).get();
    }
    mapsVersion = mapVersion;
    return imgproc::gpu::planes(jobs.data(), jobs.size());
}

void Rectification::GpuState::convertOutputs(const RemapFrame& left, const RemapFrame& right, const Inputs& inputs) {
    const std::array<const RemapFrame*, 2> frames = {&left, &right};
    for(size_t side = 0; side < frames.size(); ++side) {
        if(!inputs.converted[side]) continue;
        auto& frame = *frames[side];
        bgrToFrame(tightView(*outputBgr[side], static_cast<int>(frame.output->getWidth()), static_cast<int>(frame.output->getHeight()), 3),
                   *frame.output,
                   frame.input->getType());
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
    bool usedGpu = true;
    try {
        usedGpu = gpu.remap(left, right, *inputs);
    } catch(const std::runtime_error& error) {
        markGpuUnavailable(error.what());
        return false;
    }
    if(!usedGpu) {
        markGpuUnavailable("OpenCL planes failed");
    }
    gpu.convertOutputs(left, right, *inputs);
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

void Rectification::run() {
    if(properties.backend == Backend::GPU && gpuReady() && !imgproc::gpu::warmupPlanes()) {
        markGpuUnavailable("OpenCL planes warmup failed");
    }
    dai::node::Rectification::run();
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
    dai::node::Rectification::remapPair(left, right, mapsChanged);
}

}  // namespace gate
}  // namespace dai
