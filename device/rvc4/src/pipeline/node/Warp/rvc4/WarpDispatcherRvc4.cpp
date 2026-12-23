#include "pipeline/node/Warp/rvc4/WarpDispatcherRvc4.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "utilities/AcceleratorMemory.hpp"
#include "utilities/ErrorMacros.hpp"
#include "vendor/DeviceError.hpp"

namespace {
constexpr const char* UNIT = "Hardware warp";
}  // namespace

WarpDispatcher::WarpDispatcher() : handle(nullptr, &dai_device_warp_destroy) {
    dai::device::installDeviceLog();
    dai_device_warp* warp = nullptr;
    DAI_CHECK_DEVICE(UNIT, dai_device_warp_create(&warp));
    handle.reset(warp);
}

WarpDispatcher::~WarpDispatcher() = default;

void WarpDispatcher::Run(const std::shared_ptr<const dai::ImgFrame>& inputFrame, std::shared_ptr<dai::ImgFrame> outputFrame, size_t inputIndex) {
    RunAsync(inputFrame, std::move(outputFrame), inputIndex);
    Wait();
}

void WarpDispatcher::RunAsync(const std::shared_ptr<const dai::ImgFrame>& inputFrame, std::shared_ptr<dai::ImgFrame> outputFrame, size_t inputIndex) {
    if(!(outputFrame->data->getData().size() >= getMinOutImgSize())) {
        throw std::runtime_error("WRAP: Assert (outputFrame->data->getData().size() >= getMinOutImgSize())");
    }

    std::shared_ptr<dai::AcceleratorMemory> output = dai::AcceleratorMemory::convert(outputFrame->data);
    outputFrame->data = output;
    std::shared_ptr<dai::AcceleratorMemory> input = dai::AcceleratorMemory::convert(inputFrame->data, getMinInImgSize());

    const dai_device_image inImage = dai::device::toDeviceImage(*inputFrame, *input);
    const dai_device_image outImage = dai::device::toDeviceImage(*outputFrame, *output);
    DAI_CHECK_DEVICE(UNIT, dai_device_warp_run_async(handle.get(), &inImage, &outImage, inputIndex));
    runningInput = std::move(input);
    runningOutput = std::move(output);
}

int WarpDispatcher::Wait() {
    const dai_status status = dai_device_warp_wait(handle.get());
    runningInput.reset();
    runningOutput.reset();
    return -dai::device::returnDriverStatus(status, UNIT, "dai_device_warp_wait");  // Negated accelerator driver status of the work (0: done)
}

uint32_t WarpDispatcher::Open() {
    return dai::device::returnDriverStatus(dai_device_warp_open(handle.get()), UNIT, "dai_device_warp_open");
}

uint32_t WarpDispatcher::Init(dai::WarpProperties config, uint32_t inWidth, uint32_t inHeight, dai::ImgFrame::Type inClrFmt, dai::ImgFrame::Type outClrFmt) {
    dai_device_warp_init_params params{};
    params.output_width = config.outputWidth;
    params.output_height = config.outputHeight;
    params.mesh_width = config.meshWidth;
    params.mesh_height = config.meshHeight;
    params.interpolation = dai::device::toDeviceInterpolation(config.interpolation);
    params.in_width = inWidth;
    params.in_height = inHeight;
    params.in_format = dai::device::toDeviceFormat(inClrFmt);
    params.out_format = dai::device::toDeviceFormat(outClrFmt);
    return dai::device::returnDriverStatus(dai_device_warp_init(handle.get(), &params), UNIT, "dai_device_warp_init");
}

uint32_t WarpDispatcher::Close() {
    return dai::device::returnDriverStatus(dai_device_warp_close(handle.get()), UNIT, "dai_device_warp_close");
}

uint32_t WarpDispatcher::getMinOutImgSize() const {
    return dai_device_warp_min_out_bytes(handle.get());
}

uint32_t WarpDispatcher::getMinInImgSize() const {
    return dai_device_warp_min_in_bytes(handle.get());
}

void WarpDispatcher::SetWarpMesh(std::vector<double>& rawGridX, std::vector<double>& rawGridY, size_t inputIndex) {
    DAI_CHECK_DEVICE(UNIT, dai_device_warp_set_mesh(handle.get(), rawGridX.data(), rawGridY.data(), rawGridX.size(), inputIndex));
}

void WarpDispatcher::SetWarpMesh(const dai::imgproc::ConstImageView& mesh_x, const dai::imgproc::ConstImageView& mesh_y, size_t inputIndex) {
    std::vector<double> rawGridX, rawGridY;

    if(mesh_x.elem() == dai::imgproc::Elem::F32 && mesh_y.elem() == dai::imgproc::Elem::F32) {
        for(int i = 0; i < mesh_x.height(); i++) {
            for(int j = 0; j < mesh_x.width(); j++) {
                rawGridX.push_back(mesh_x.row<float>(i)[j]);
                rawGridY.push_back(mesh_y.row<float>(i)[j]);
            }
        }
    } else {
        throw std::runtime_error("Mesh data type is not supported.");
    }

    SetWarpMesh(rawGridX, rawGridY, inputIndex);
}

void WarpDispatcher::SetWarpMeshFromMaps(const dai::imgproc::ConstImageView& mapX,
                                         const dai::imgproc::ConstImageView& mapY,
                                         uint32_t width,
                                         uint32_t height,
                                         uint32_t step,
                                         float meshPointOffsetFromPixelCenter,
                                         size_t inputIndex) {
    if(mapX.elem() != dai::imgproc::Elem::F32 || mapY.elem() != dai::imgproc::Elem::F32 || mapX.size() != mapY.size() || mapX.width() < 2 || mapX.height() < 2
       || step == 0) {
        throw std::invalid_argument("Warp mesh requires two float maps of one size and a mesh step");
    }
    struct Position {
        int first;       // The map sample before the position, so that first + 1 is a sample too
        float fraction;  // From first to the position; outside 0..1 where the map is extrapolated
    };
    const auto position = [meshPointOffsetFromPixelCenter](uint32_t point, int samples) {
        const float at = static_cast<float>(point) - meshPointOffsetFromPixelCenter;
        const int first = std::clamp(static_cast<int>(std::floor(at)), 0, samples - 2);
        return Position{first, at - static_cast<float>(first)};
    };
    std::vector<double> gridX, gridY;
    const auto meshSize = static_cast<size_t>(width / step + 1) * (height / step + 1);
    gridX.reserve(meshSize);
    gridY.reserve(meshSize);
    for(uint32_t y = 0; y <= height; y += step) {
        const auto row = position(y, mapX.height());
        for(uint32_t x = 0; x <= width; x += step) {
            const auto col = position(x, mapX.width());
            const auto sample = [&](const dai::imgproc::ConstImageView& map) {
                const float top = (1 - col.fraction) * map.row<float>(row.first)[col.first] + col.fraction * map.row<float>(row.first)[col.first + 1];
                const float bottom =
                    (1 - col.fraction) * map.row<float>(row.first + 1)[col.first] + col.fraction * map.row<float>(row.first + 1)[col.first + 1];
                return (1 - row.fraction) * top + row.fraction * bottom + meshPointOffsetFromPixelCenter;
            };
            gridX.push_back(sample(mapX));
            gridY.push_back(sample(mapY));
        }
    }
    SetWarpMesh(gridX, gridY, inputIndex);
}

void WarpDispatcher::ParseMeshResourceData(
    std::vector<uint8_t>& data, int width, int height, std::vector<double>& rawGridX, std::vector<double>& rawGridY, bool alignedRows) {
    constexpr auto ALIGNMENT = 16;
    const size_t packedStride = sizeof(float) * 2 * width;
    const size_t meshStride = alignedRows ? (packedStride + (ALIGNMENT - 1)) & ~(ALIGNMENT - 1) : packedStride;

    for(int i = 0; i < height; i++) {
        for(int j = 0; j < width; j++) {
            size_t outputMeshOffset = (meshStride * i) + (j * sizeof(float) * 2);
            auto& point = reinterpret_cast<std::pair<float, float>&>(data.data()[outputMeshOffset]);

            rawGridX.push_back(point.second);  // The mesh points are reversed: (y, x)
            rawGridY.push_back(point.first);
        }
    }
}
