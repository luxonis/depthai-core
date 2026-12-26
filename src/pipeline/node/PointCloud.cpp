#include "depthai/pipeline/node/PointCloud.hpp"

#include <spdlog/logger.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <exception>
#include <future>
#include <limits>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <tuple>
#include <type_traits>
#include <utility>

#ifdef DEPTHAI_ENABLE_KOMPUTE
    #include "kompute/Kompute.hpp"
#endif

#include "depthai/beta/device/MultiDeviceCalibrationHandler.hpp"
#include "depthai/common/DepthUnit.hpp"
#include "depthai/common/Extrinsics.hpp"
#include "depthai/common/Point3fRGBA.hpp"
#include "depthai/device/Platform.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/pipeline/datatype/PointCloudData.hpp"
#include "depthai/utility/matrixOps.hpp"
#include "device/CalibrationHandler.hpp"
#include "pipeline/Pipeline.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/node/VoxelGrid.hpp"
#include "pipeline/utilities/Alignment/AlignmentUtilities.hpp"
#include "pipeline/utilities/PointCloudNeon.hpp"

#ifdef DEPTHAI_ENABLE_KOMPUTE
    #include "depthai/shaders/depth2pointcloud.hpp"
#endif
#include "utility/PimplImpl.hpp"

namespace dai {
namespace node {

namespace {
bool isValidDepth(float z) {
    return z > 0.0f;
}

Point3f pixelToPoint(const uint8_t* depthData, size_t i, float scale, const std::vector<Point2f>& rays, uint32_t minDepth, uint32_t maxDepth) {
    uint16_t depthValue = 0;
    std::memcpy(&depthValue, depthData + i * sizeof(uint16_t), sizeof(depthValue));
    if(depthValue < minDepth || depthValue > maxDepth) depthValue = 0;
    const float z = static_cast<float>(depthValue) * scale;
    return isValidDepth(z) ? Point3f{rays[i].x * z, rays[i].y * z, z} : Point3f{0.0f, 0.0f, z};
}

template <typename Matrix, typename PointT>
void transformPoint(const Matrix& e, PointT& p) {
    const float x = e[0][0] * p.x + e[0][1] * p.y + e[0][2] * p.z + e[0][3];
    const float y = e[1][0] * p.x + e[1][1] * p.y + e[1][2] * p.z + e[1][3];
    const float z = e[2][0] * p.x + e[2][1] * p.y + e[2][2] * p.z + e[2][3];
    p.x = x;
    p.y = y;
    p.z = z;
}
}  // namespace

bool PointCloud::Impl::computeVoxelsOnGpu(const ImgFrame& depth, const ImgFrame* color, float edge, std::vector<uint8_t>& data) {
    if(!gpuBackend) return false;
    try {
        return gpuBackend->computeVoxels(gpuGeometry(), depth, color, edge, data);
    } catch(const std::exception& ex) {
        dropGpuBackend(ex.what());
        return false;
    }
}

void PointCloud::Impl::setDepthRange(float minimum, float maximum, bool preserve) {
    preserveTransformed = preserve;
    minDistance = minimum;
    maxDistance = maximum;
}

std::pair<uint32_t, uint32_t> PointCloud::Impl::rawDepthRange() const {
    constexpr double ROUNDING = 4.0 * static_cast<double>(std::numeric_limits<float>::epsilon());  // Lets 0.35 m include the depth value 350
    constexpr double LIMIT = std::numeric_limits<uint16_t>::max();
    const double scale = static_cast<double>(scaleFactor);
    const double low = std::ceil(static_cast<double>(minDistance) / scale * (1.0 - ROUNDING));
    const double high = maxDistance > 0 ? std::floor(static_cast<double>(maxDistance) / scale * (1.0 + ROUNDING)) : LIMIT;
    return {static_cast<uint32_t>(std::min(low, LIMIT + 1)), static_cast<uint32_t>(std::min(high, LIMIT))};
}

void PointCloud::Impl::setLogger(const std::shared_ptr<::spdlog::logger>& log) {
    logger = log;
}

bool PointCloud::Impl::usesGPU() const {
    return computeMethod == ComputeMethod::GPU;
}

void PointCloud::Impl::computePointCloudDense(const uint8_t* depthData, std::vector<Point3f>& points) {
    if(!intrinsicsSet) {
        throw std::runtime_error("Intrinsics not set");
    }

    points.resize(size);

    switch(computeMethod) {
        case ComputeMethod::CPU:
        case ComputeMethod::CPU_MT:
            computeRows(depthData, nullptr, true, false, points.data());
            break;
        case ComputeMethod::GPU:
            if(hasDistortion) {
                if(!gpuDistortionFallbackWarned) {
                    if(logger) logger->warn("GPU compute does not support depth undistortion yet, falling back to CPU");
                    gpuDistortionFallbackWarned = true;
                }
                computeRows(depthData, nullptr, true, false, points.data());
                break;
            }
            try {
                computePointCloudDenseGPU(depthData, points);
            } catch(const std::exception& ex) {
                dropGpuBackend(ex.what());
                computeRows(depthData, nullptr, true, false, points.data());
            }
            break;
    }
}

void PointCloud::Impl::computePointCloudDenseColored(const uint8_t* depthData, const uint8_t* colorData, std::vector<Point3fRGBA>& points) {
    if(!intrinsicsSet) {
        throw std::runtime_error("Intrinsics not set");
    }

    points.resize(size);

    switch(computeMethod) {
        case ComputeMethod::CPU:
        case ComputeMethod::CPU_MT:
            computeRows(depthData, colorData, true, false, points.data());
            break;
        case ComputeMethod::GPU:
            if(logger) logger->warn("GPU compute does not support colorization yet, falling back to CPU");
            computeRows(depthData, colorData, true, false, points.data());
            break;
    }
}

const Point3f* PointCloud::Impl::computeDenseOnGpu(const uint8_t* depthData, const std::shared_ptr<Memory>& depthMemory) {
    if(!gpuBackend) return nullptr;
    if(!intrinsicsSet) throw std::runtime_error("Intrinsics not set");
    try {
        const auto* dense = gpuBackend->computeDense(gpuGeometry(), depthData, depthMemory);
        if(dense == nullptr) throw std::runtime_error("backend returned no points");
        return dense;
    } catch(const std::exception& ex) {
        dropGpuBackend(ex.what());
        return nullptr;
    }
}

const Point3fRGBA* PointCloud::Impl::computeDenseColoredOnGpu(const uint8_t* depthData,
                                                              const std::shared_ptr<Memory>& depthMemory,
                                                              const uint8_t* colorData,
                                                              const std::shared_ptr<Memory>& colorMemory) {
    if(!gpuBackend) return nullptr;
    if(!intrinsicsSet) throw std::runtime_error("Intrinsics not set");
    try {
        const auto* dense = gpuBackend->computeDenseColored(gpuGeometry(), depthData, depthMemory, colorData, colorMemory);
        if(dense == nullptr) throw std::runtime_error("backend returned no points");
        return dense;
    } catch(const std::exception& ex) {
        dropGpuBackend(ex.what());
        return nullptr;
    }
}

template <typename PointT>
void PointCloud::Impl::gatherPoints(const PointT* dense, size_t count, bool organized, std::vector<PointT>& points) {
    points.resize(count);
    if(organized) {
        std::copy(dense, dense + count, points.begin());
        return;
    }
    size_t kept = 0;
    for(size_t i = 0; i < count; ++i) {
        if(preserveTransformed ? std::isfinite(dense[i].z) : isValidDepth(dense[i].z)) points[kept++] = dense[i];
    }
    points.resize(kept);
}

template void PointCloud::Impl::gatherPoints(const Point3f* dense, size_t count, bool organized, std::vector<Point3f>& points);
template void PointCloud::Impl::gatherPoints(const Point3fRGBA* dense, size_t count, bool organized, std::vector<Point3fRGBA>& points);

template <typename PointT>
void PointCloud::Impl::applyTransformation(std::vector<PointT>& points) {
    if(!hasExtrinsics) {
        if(logger) {
            logger->debug("No extrinsics set, skipping transformation");
        }
        return;
    }

    if(logger) {
        logger->debug("Applying coordinate system transformation");
    }

    switch(computeMethod) {
        case ComputeMethod::CPU:
            transformPointsCPU(points);
            break;
        case ComputeMethod::CPU_MT:
            transformPointsCPU(points);
            break;
        case ComputeMethod::GPU:
            transformPointsCPU(points);
            break;
    }
}

template <typename PointT>
void PointCloud::Impl::compactValidPoints(std::vector<PointT>& points) {
    size_t kept = 0;
    for(size_t i = 0; i < points.size(); ++i) {
        if(isValidDepth(points[i].z)) {
            if(kept != i) points[kept] = points[i];
            ++kept;
        }
    }
    points.resize(kept);
}

template void PointCloud::Impl::compactValidPoints(std::vector<Point3f>& points);
template void PointCloud::Impl::compactValidPoints(std::vector<Point3fRGBA>& points);

template void PointCloud::Impl::applyTransformation(std::vector<Point3f>& points);
template void PointCloud::Impl::applyTransformation(std::vector<Point3fRGBA>& points);

template <typename PointT>
std::vector<PointT> PointCloud::Impl::filterValidPoints(const std::vector<PointT>& densePoints) {
    std::vector<PointT> sparsePoints;
    sparsePoints.reserve(densePoints.size() / 2);

    for(const auto& p : densePoints) {
        if(isValidDepth(p.z)) {
            sparsePoints.push_back(p);
        }
    }

    return sparsePoints;
}

template std::vector<Point3f> PointCloud::Impl::filterValidPoints(const std::vector<Point3f>& densePoints);
template std::vector<Point3fRGBA> PointCloud::Impl::filterValidPoints(const std::vector<Point3fRGBA>& densePoints);

template <typename PointT>
size_t PointCloud::Impl::writeRows(
    const uint8_t* depthData, const uint8_t* colorData, unsigned int startRow, unsigned int endRow, bool organized, bool transform, PointT* out) const {
    const bool applyExtrinsics = transform && hasExtrinsics;
    std::array<std::array<float, 4>, 3> e{{{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}}};  // Read in the loop: a flat copy, not the nested vectors
    if(applyExtrinsics) {
        for(int r = 0; r < 3; ++r)
            for(int c = 0; c < 4; ++c) e[r][c] = extrinsics[r][c];
    }
    const auto [minDepth, maxDepth] = rawDepthRange();
    PointT* next = out;
    for(unsigned int row = startRow; row < endRow; ++row) {
        size_t i = static_cast<size_t>(row) * width;
        const size_t rowEnd = i + width;
#ifdef DEPTHAI_HAVE_POINT_CLOUD_NEON
        if constexpr(std::is_same_v<PointT, Point3f>) {
            if(!organized) {
                const unsigned int columnsLeftOver = row + 1 == endRow ? 1 : 0;  // The last store must stay inside the rows of this thread
                const Point2f* rays = undistortedRays.data();
                i += utility::writeValidPointsNeon(depthData + i * sizeof(uint16_t),
                                                   width,
                                                   columnsLeftOver,
                                                   hasDistortion ? rays + i : rays,  // Without distortion every row has the x of the first one
                                                   hasDistortion ? nullptr : &rays[i].y,
                                                   scaleFactor,
                                                   e,
                                                   minDepth,
                                                   maxDepth,
                                                   next);
            }
        }
#endif
        for(; i < rowEnd; ++i) {
            Point3f p = pixelToPoint(depthData, i, scaleFactor, undistortedRays, minDepth, maxDepth);
            if(isValidDepth(p.z)) {
                if(applyExtrinsics) transformPoint(e, p);
            } else if(!organized) {
                continue;
            }
            if constexpr(std::is_same_v<PointT, Point3fRGBA>) {
                *next++ = Point3fRGBA{p.x, p.y, p.z, colorData[i * 3 + 0], colorData[i * 3 + 1], colorData[i * 3 + 2]};
            } else {
                *next++ = p;
            }
        }
    }
    return static_cast<size_t>(next - out);
}

template <typename PointT>
size_t PointCloud::Impl::computeRows(const uint8_t* depthData, const uint8_t* colorData, bool organized, bool transform, PointT* out) {
    if(!intrinsicsSet) {
        throw std::runtime_error("Intrinsics not set");
    }
    if(computeMethod != ComputeMethod::CPU_MT || threadNum == 0) {
        if(computeMethod == ComputeMethod::CPU_MT && logger) logger->warn("threadNum is 0, falling back to single-threaded computation");
        return writeRows(depthData, colorData, 0, height, organized, transform, out);
    }
    const unsigned int rowsPerThread = height / threadNum;
    std::vector<std::future<size_t>> futures;
    for(uint32_t t = 0; t < threadNum; ++t) {
        const unsigned int startRow = t * rowsPerThread;
        const unsigned int endRow = (t == threadNum - 1) ? height : (startRow + rowsPerThread);
        futures.emplace_back(std::async(std::launch::async, [&, startRow, endRow] {
            return writeRows(depthData, colorData, startRow, endRow, organized, transform, out + static_cast<size_t>(startRow) * width);
        }));
    }
    size_t count = 0;
    for(uint32_t t = 0; t < threadNum; ++t) {
        const size_t written = futures[t].get();
        const PointT* chunk = out + static_cast<size_t>(t * rowsPerThread) * width;
        if(out + count != chunk) std::copy(chunk, chunk + written, out + count);  // Each chunk starts at its first row; close the gaps before it
        count += written;
    }
    return count;
}

void PointCloud::Impl::computePoints(const uint8_t* depthData, bool organized, std::vector<Point3f>& points) {
    if(usesGPU()) {  // The GPU shader gives dense points without the extrinsics
        computePointCloudDense(depthData, points);
        if(!organized) compactValidPoints(points);
        applyTransformation(points);
        return;
    }
    points.resize(size);
    points.resize(computeRows(depthData, nullptr, organized, true, points.data()));
}

void PointCloud::Impl::computePoints(const uint8_t* depthData, const uint8_t* colorData, bool organized, std::vector<Point3fRGBA>& points) {
    if(usesGPU() && logger) logger->warn("GPU compute does not support colorization yet, falling back to CPU");
    points.resize(size);
    points.resize(computeRows(depthData, colorData, organized, true, points.data()));
}

template <typename PointT>
void PointCloud::Impl::transformPointsCPU(std::vector<PointT>& points) {  // Points and extrinsics are both in the target unit: no conversion
    if(logger) {
        logger->debug("Applying transformation to {} points", points.size());
    }

    size_t transformedCount = 0;
    for(auto& p : points) {
        if(isValidDepth(p.z)) {
            transformPoint(extrinsics, p);
            transformedCount++;
        }
    }

    if(logger) {
        logger->debug("Transformed {} valid points (z > 0)", transformedCount);
    }
}

template void PointCloud::Impl::transformPointsCPU(std::vector<Point3f>& points);
template void PointCloud::Impl::transformPointsCPU(std::vector<Point3fRGBA>& points);

void PointCloud::Impl::dropGpuBackend(const std::string& reason) {
    if(logger) logger->error("GPU point cloud computation failed ({}) -- computing on the CPU from now on", reason);
    gpuBackend.reset();
    computeMethod = ComputeMethod::CPU;
}

internal::PointCloudGpuBackend::Geometry PointCloud::Impl::gpuGeometry() const {
    internal::PointCloudGpuBackend::Geometry geometry;
    geometry.width = width;
    geometry.height = height;
    geometry.depthScale = scaleFactor;
    std::tie(geometry.minDepth, geometry.maxDepth) = rawDepthRange();
    geometry.markInvalid = preserveTransformed;
    geometry.rays = undistortedRays.data();
    geometry.raysVersion = raysVersion;
    geometry.hasTransform = hasExtrinsics;
    if(hasExtrinsics) {
        for(size_t r = 0; r < 4; ++r) {
            for(size_t c = 0; c < 4; ++c) geometry.transform[r][c] = extrinsics[r][c];
        }
    }
    return geometry;
}

void PointCloud::Impl::initializeGPU(uint32_t device) {
#ifdef DEPTHAI_ENABLE_KOMPUTE
    algo.reset();
    depthTensor.reset();
    intrinsicsTensor.reset();
    xyzTensor.reset();
    tensors.clear();
    algoInitialized = false;
    tensorsInitialized = false;

    mgr = std::make_shared<kp::Manager>(device);
    shader = std::vector<uint32_t>(shaders::DEPTH2POINTCLOUD_COMP_SPV.begin(), shaders::DEPTH2POINTCLOUD_COMP_SPV.end());
    computeMethod = ComputeMethod::GPU;
#else
    (void)device;
    throw std::runtime_error("GPU point cloud computation is not available in this build (no Kompute support and no platform GPU backend)");
#endif
}

void PointCloud::Impl::computePointCloudDenseGPU(const uint8_t* depthData, std::vector<Point3f>& points) {
#ifdef DEPTHAI_ENABLE_KOMPUTE
    std::vector<float> xyzOut;
    xyzOut.resize(size * 3);

    const float scale = scaleFactor;
    const auto [minDepth, maxDepth] = rawDepthRange();

    std::vector<float> depthDataFloat(size);
    for(size_t i = 0; i < size; i++) {
        uint16_t depthValue;
        std::memcpy(&depthValue, depthData + i * sizeof(uint16_t), sizeof(depthValue));
        depthDataFloat[i] = depthValue < minDepth || depthValue > maxDepth ? 0 : depthValue;
    }

    std::vector<float> intrinsics = {fx, fy, cx, cy, scale, static_cast<float>(width), static_cast<float>(height)};

    if(!tensorsInitialized) {
        depthTensor = mgr->tensor(depthDataFloat);
        intrinsicsTensor = mgr->tensor(intrinsics);
        xyzTensor = mgr->tensor(xyzOut);
        tensorsInitialized = true;
    } else {
        depthTensor->setData(depthDataFloat);
        intrinsicsTensor->setData(intrinsics);
    }

    if(!algoInitialized) {
        tensors.emplace_back(depthTensor);
        tensors.emplace_back(intrinsicsTensor);
        tensors.emplace_back(xyzTensor);
        algo = mgr->algorithm(tensors, shader);
        algoInitialized = true;
    }

    mgr->sequence()->record<kp::OpSyncDevice>(tensors)->record<kp::OpAlgoDispatch>(algo)->record<kp::OpSyncLocal>(tensors)->eval();

    xyzOut = xyzTensor->vector<float>();

    for(size_t i = 0; i < size; i++) {
        points[i].x = xyzOut[i * 3 + 0];
        points[i].y = xyzOut[i * 3 + 1];
        points[i].z = xyzOut[i * 3 + 2];
    }
#else
    (void)depthData;
    (void)points;
    throw std::runtime_error("Kompute not enabled in this build");
#endif
}

void PointCloud::Impl::setLengthUnit(dai::LengthUnit lengthUnit) {
    bool unitChanged = (targetLengthUnit != lengthUnit);

    targetLengthUnit = lengthUnit;
    lengthUnitMultiplier = getLengthUnitMultiplier(lengthUnit);

    scaleFactor = lengthUnitMultiplier / getLengthUnitMultiplier(LengthUnit::MILLIMETER);

    if(logger) {
        logger->info("Set length unit: multiplier={}, scaleFactor={} (mm->target), unit changed: {}", lengthUnitMultiplier, scaleFactor, unitChanged);
    }
}

void PointCloud::Impl::useCPU() {
    computeMethod = ComputeMethod::CPU;
}

void PointCloud::Impl::useCPUMT(uint32_t numThreads) {
    threadNum = std::max(1u, numThreads);
    computeMethod = ComputeMethod::CPU_MT;
}

void PointCloud::Impl::useGPU(uint32_t device, std::shared_ptr<internal::PointCloudGpuBackend> backend) {
    gpuDistortionFallbackWarned = false;
    gpuBackend = std::move(backend);
    if(gpuBackend) {
        computeMethod = ComputeMethod::GPU;
        return;
    }
    initializeGPU(device);
}

void PointCloud::Impl::setIntrinsics(float fx, float fy, float cx, float cy, unsigned int width, unsigned int height) {
#ifdef DEPTHAI_ENABLE_KOMPUTE
    const bool resolutionChanged = intrinsicsSet && (this->width != width || this->height != height);
#endif
    if(fx == 0.0f || fy == 0.0f) {
        throw std::runtime_error("Focal lengths fx and fy must be non-zero");
    }
    this->fx = fx;
    this->fy = fy;
    this->cx = cx;
    this->cy = cy;
    this->width = width;
    this->height = height;
    size = this->width * this->height;
    intrinsicsSet = true;
    cacheUndistortedRays();
#ifdef DEPTHAI_ENABLE_KOMPUTE
    if(resolutionChanged) {
        tensorsInitialized = false;
        algoInitialized = false;
        tensors.clear();
    }
#endif
}

void PointCloud::Impl::setDistortion(CameraModel model, std::vector<float> coefficients) {
    const bool nextHasDistortion = hasNonZeroDistortion(coefficients);
    if(nextHasDistortion && model != CameraModel::Perspective && model != CameraModel::Fisheye) {
        throw std::invalid_argument(std::string("PointCloud does not support distortion model: ") + std::string(toString(model)));
    }

    const bool distortionStateChanged = hasDistortion != nextHasDistortion;
    distortionModel = model;
    distortionCoefficients = std::move(coefficients);
    hasDistortion = nextHasDistortion;
    if(distortionStateChanged) gpuDistortionFallbackWarned = false;
    cacheUndistortedRays();
}

void PointCloud::Impl::cacheUndistortedRays() {
    undistortedRays.clear();
    ++raysVersion;
    if(!intrinsicsSet) return;

    undistortedRays.resize(size);
    for(unsigned int row = 0; row < height; ++row) {
        for(unsigned int col = 0; col < width; ++col) {
            const size_t i = static_cast<size_t>(row) * width + col;
            const auto ray = undistortPoint({(col - cx) / fx, (row - cy) / fy, 1.0f}, distortionModel, distortionCoefficients);
            undistortedRays[i] = {ray[0] / ray[2], ray[1] / ray[2]};
        }
    }
}

void PointCloud::Impl::clearExtrinsics() {
    hasExtrinsics = false;
}

void PointCloud::Impl::setExtrinsics(const std::vector<std::vector<float>>& transformMatrix) {
    if(transformMatrix.size() != 4) {
        throw std::runtime_error("Transformation matrix must be 4x4");
    }
    for(size_t i = 0; i < 4; ++i) {
        if(transformMatrix[i].size() != 4) {
            throw std::runtime_error("Transformation matrix must be 4x4");
        }
    }
    extrinsics = transformMatrix;
    hasExtrinsics = true;

    if(logger) {
        logger->info("Extrinsics transformation matrix set:");
        for(size_t i = 0; i < 4; i++) {
            logger->info("  [{:8.4f}, {:8.4f}, {:8.4f}, {:8.4f}]", extrinsics[i][0], extrinsics[i][1], extrinsics[i][2], extrinsics[i][3]);
        }
    }
}

PointCloud::PointCloud()
    : DeviceNodeCRTP<DeviceNode, PointCloud, PointCloudProperties>(),
      initialConfig(std::make_shared<PointCloudConfig>(properties.initialConfig)),
      pimplPointCloud() {}

PointCloud::PointCloud(std::unique_ptr<Properties> props)
    : DeviceNodeCRTP<DeviceNode, PointCloud, PointCloudProperties>(std::move(props)),
      initialConfig(std::make_shared<PointCloudConfig>(properties.initialConfig)),
      pimplPointCloud() {}

PointCloud::~PointCloud() = default;

namespace {

constexpr char STREAM_KEY_SEPARATOR = '/';

std::string makeStreamKey(const char* base, const std::string& name) {
    if(name.empty()) return base;
    return std::string(base) + STREAM_KEY_SEPARATOR + name;
}

std::optional<std::string> streamNameFromDepthKey(const std::string& key) {
    const std::string base = PointCloud::depthInputName;
    if(key == base) return std::string();
    if(key.size() > base.size() + 1 && key.compare(0, base.size(), base) == 0 && key[base.size()] == STREAM_KEY_SEPARATOR) {
        return key.substr(base.size() + 1);
    }
    return std::nullopt;
}

}  // namespace

std::string PointCloud::getDepthInputKey(const std::string& name) {
    return makeStreamKey(depthInputName, name);
}

std::string PointCloud::getColorInputKey(const std::string& name) {
    return makeStreamKey(colorInputName, name);
}

#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
Node::Input& PointCloud::getSyncInput(const std::string& key) {
    const bool created = !syncInputs.has(key);
    auto& input = syncInputs[key];
    if(created) {
        input.setBlocking(false);
        input.setMaxSize(4);
    }
    return input;
}

Node::Input& PointCloud::getColorInput() {
    return getColorInput("");
}

Node::Input& PointCloud::getDepthInput(const std::string& name) {
    return getSyncInput(getDepthInputKey(name));
}

Node::Input& PointCloud::getColorInput(const std::string& name) {
    return getSyncInput(getColorInputKey(name));
}

std::vector<std::string> PointCloud::getDepthInputNames() const {
    std::vector<std::string> names;  // Sorted: the default stream ("depth") comes before the named ones
    for(const auto& entry : syncInputs) {
        if(auto name = streamNameFromDepthKey(entry.first.second)) {
            names.push_back(*name);
        }
    }
    std::sort(names.begin(), names.end());
    return names;
}

void PointCloud::buildStage1() {
    DeviceNodeCRTP::buildStage1();

    if(runOnHost() && !sync->runOnHost()) {
        pimpl->logger->debug("PointCloud: running the Sync subnode on the host with PointCloud");
        sync->setRunOnHost(true);
    }

    std::set<const Device*> sourceDevices;  // Several devices need comparable clocks: with DEFAULT timestamps Sync runs on host
    for(const auto& entry : syncInputs.getSourceDevices()) {
        if(entry.second != nullptr) sourceDevices.insert(entry.second.get());
    }
    if(sourceDevices.size() > 1 && !sync->runOnHost() && sync->getTimestampSource() == Sync::TimestampSource::DEFAULT) {
        pimpl->logger->info("PointCloud: depth streams come from {} devices, running the Sync subnode on the host", sourceDevices.size());
        sync->setRunOnHost(true);
    }
}

void PointCloud::buildInternal() {
    sync->out.link(inSync);  // Color mode is detected in run(): inputs are not linked yet at creation time
    sync->setRunOnHost(false);

    inputDepth.setBlocking(false);
    inputDepth.setMaxSize(4);
    inSync.setBlocking(false);
    inSync.setMaxSize(4);
}
#endif

PointCloud::Properties& PointCloud::getProperties() {
    if(device && !runOnHostVar) {
        auto platform = device->getPlatform();
        if(platform == Platform::RVC2) {
            throw std::runtime_error("PointCloud node is not supported on RVC2 devices. Use setRunOnHost(true) instead.");
        }
    }
    properties.initialConfig = *initialConfig;
    return properties;
}

void PointCloud::setNumFramesPool(int numFramesPool) {
    properties.numFramesPool = numFramesPool;
}

void PointCloud::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
}

bool PointCloud::runOnHost() const {
    return runOnHostVar;
}

PointCloud& PointCloud::setBackend(Backend backend) {
    switch(backend) {
        case Backend::CPU:
            if(properties.computeMethod == Properties::ComputeMethod::GPU) {
                properties.computeMethod = Properties::ComputeMethod::CPU;
                setNumThreads(properties.numThreads);
            }
            return *this;
        case Backend::GPU:
        case Backend::AUTO:
            useGPU(properties.gpuDevice);
            return *this;
        case Backend::HW:
            throw std::invalid_argument("PointCloud does not support the HW backend");
    }
    throw std::invalid_argument("Unknown PointCloud backend");
}

PointCloud::Backend PointCloud::getBackend() const {
    switch(properties.computeMethod) {
        case Properties::ComputeMethod::CPU:
        case Properties::ComputeMethod::CPU_MT:
            return Backend::CPU;
        case Properties::ComputeMethod::GPU:
            return Backend::GPU;
    }
    throw std::invalid_argument("Unknown PointCloud compute method");
}

PointCloud& PointCloud::setNumThreads(uint32_t numThreads) {
    properties.numThreads = std::max(1u, numThreads);
    if(getBackend() == Backend::CPU) {
        properties.computeMethod = properties.numThreads > 1 ? Properties::ComputeMethod::CPU_MT : Properties::ComputeMethod::CPU;
    }
    return *this;
}

uint32_t PointCloud::getNumThreads() const {
    return properties.computeMethod == Properties::ComputeMethod::CPU ? 1 : std::max(1u, properties.numThreads);
}

void PointCloud::useCPU() {  // Stored in properties to reach the device; applied at start by applyComputeSettings
    properties.computeMethod = Properties::ComputeMethod::CPU;
}

void PointCloud::useCPUMT(uint32_t numThreads) {
    properties.computeMethod = Properties::ComputeMethod::CPU_MT;
    properties.numThreads = std::max(1u, numThreads);
}

void PointCloud::useGPU(uint32_t device) {
    properties.computeMethod = Properties::ComputeMethod::GPU;
    properties.gpuDevice = device;
}

std::shared_ptr<internal::PointCloudGpuBackend> PointCloud::createGpuBackend(uint32_t gpuDevice, std::shared_ptr<::spdlog::logger> logger) {
    (void)gpuDevice;
    (void)logger;
    return nullptr;
}

void PointCloud::applyComputeSettings(Impl& impl) {
    impl.setLogger(pimpl->logger);  // so that a failing GPU backend can report why
    switch(properties.computeMethod) {
        case Properties::ComputeMethod::CPU:
            impl.useCPU();
            break;
        case Properties::ComputeMethod::CPU_MT:
            impl.useCPUMT(properties.numThreads);
            break;
        case Properties::ComputeMethod::GPU:
            try {
                impl.useGPU(properties.gpuDevice, createGpuBackend(properties.gpuDevice, pimpl->logger));
                pimpl->logger->info("PointCloud: computing on GPU device {}", properties.gpuDevice);
            } catch(const std::exception& ex) {
                pimpl->logger->warn("PointCloud: GPU compute requested but not available ({}) -- falling back to CPU", ex.what());
                impl.useCPU();
            }
            break;
    }
}

void PointCloud::setTargetCoordinateSystem(CameraBoardSocket targetCamera) {
    initialConfig->setTargetCoordinateSystem(targetCamera);
}

void PointCloud::setTargetCoordinateSystem(HousingCoordinateSystem housingCS) {
    initialConfig->setTargetCoordinateSystem(housingCS);
}

void PointCloud::setTargetCoordinateSystem(CameraBoardSocket targetCamera, bool useSpecTranslation) {
    initialConfig->setTargetCoordinateSystem(targetCamera, useSpecTranslation);
}

void PointCloud::setTargetCoordinateSystem(HousingCoordinateSystem housingCS, bool useSpecTranslation) {
    initialConfig->setTargetCoordinateSystem(housingCS, useSpecTranslation);
}

void PointCloud::setTargetCoordinateSystem(const std::string& targetDeviceId, CameraBoardSocket targetCamera) {
    initialConfig->setTargetCoordinateSystem(targetDeviceId, targetCamera);
}

void PointCloud::setTargetCoordinateSystem(const std::string& targetDeviceId, HousingCoordinateSystem housingCS) {
    initialConfig->setTargetCoordinateSystem(targetDeviceId, housingCS);
}

void PointCloud::setDeviceCalibration(const std::string& deviceId, const CalibrationHandler& calibration) {
    deviceCalibrations[deviceId] = calibration;
    for(auto& entry : depthStreams) entry.second.initialized = false;
}

PointCloud::DepthStream& PointCloud::getDepthStream(const std::string& name) {
    auto it = depthStreams.find(name);
    if(it != depthStreams.end()) return it->second;

    DepthStream stream;
    if(!name.empty()) {
        stream.impl = std::make_unique<Impl>();
        applyComputeSettings(*stream.impl);
    }
    return depthStreams.emplace(name, std::move(stream)).first->second;
}

PointCloud::Impl& PointCloud::getImpl(DepthStream& stream) {
    return stream.impl ? *stream.impl : *pimplPointCloud;
}

std::vector<PointCloud::StreamFrames> PointCloud::collectStreamFrames(MessageGroup& group) {
    std::vector<StreamFrames> frames;  // MessageGroup keys are sorted: "depth" precedes "depth/<name>"
    for(const auto& entry : group.group) {
        const auto name = streamNameFromDepthKey(entry.first);
        if(!name) continue;
        auto depthFrame = std::dynamic_pointer_cast<ImgFrame>(entry.second);
        if(!depthFrame) {
            pimpl->logger->warn("PointCloud: failed to extract depth frame '{}' from MessageGroup -- skipping", entry.first);
            return {};
        }
        frames.push_back({*name, std::move(depthFrame), nullptr});
    }
    for(auto& stream : frames) {
        const auto colorEntry = group.group.find(getColorInputKey(stream.name));
        if(colorEntry != group.group.end()) {
            stream.color = std::dynamic_pointer_cast<ImgFrame>(colorEntry->second);
        }
    }
    return frames;
}

bool PointCloud::hasTransformationChanged(DepthStream& stream, const ImgFrame& frame) {
    const std::pair<unsigned int, unsigned int> size(frame.getWidth(), frame.getHeight());
    if(stream.lastSize == size && stream.lastTransformation && stream.lastTransformation->isEqualTransformation(frame.transformation)) return false;
    pimpl->logger->debug("Frame size or transformation changed, reinitializing...");
    stream.lastSize = size;
    stream.lastTransformation = frame.transformation;
    return true;
}

bool PointCloud::isValidDepthFrame(const ImgFrame& depthFrame) {
    const auto width = depthFrame.getWidth();
    const auto height = depthFrame.getHeight();
    const auto expectedBytes = static_cast<std::size_t>(width) * height * sizeof(uint16_t);
    if(depthFrame.getType() != ImgFrame::Type::RAW16 || depthFrame.getData().size() != expectedBytes) {
        pimpl->logger->warn("PointCloud: unexpected depth frame (type={}, size={}, expected {} bytes for {}x{} RAW16) -- skipping frame",
                            static_cast<int>(depthFrame.getType()),
                            depthFrame.getData().size(),
                            expectedBytes,
                            width,
                            height);
        return false;
    }
    return true;
}

bool PointCloud::haveCommonTargetCoordinateSystem(const std::vector<StreamFrames>& frames) {
    const auto describe = [](const Extrinsics& target) { return "device '" + target.toDeviceId + "' socket " + std::string(toString(target.toCameraSocket)); };
    const auto& reference = getDepthStream(frames.front().name).outputCoordinateSystem;
    for(size_t i = 1; i < frames.size(); ++i) {
        const auto& other = getDepthStream(frames[i].name).outputCoordinateSystem;
        if(!reference.hasCompatibleCoordinateSystem(other)) {
            if(!coordinateSystemMismatchWarned) {
                pimpl->logger->warn(
                    "PointCloud: depth stream '{}' is expressed relative to {} while depth stream '{}' is expressed relative to {}. The streams cannot "
                    "be merged until they share a target coordinate system (set a multi-device calibration on the pipeline for depth from several "
                    "devices, or select the target device explicitly with setTargetCoordinateSystem(deviceId, ...)) -- dropping synced groups",
                    frames.front().name,
                    describe(reference),
                    frames[i].name,
                    describe(other));
                coordinateSystemMismatchWarned = true;
            }
            return false;
        }
    }
    if(coordinateSystemMismatchWarned) {
        pimpl->logger->info("PointCloud: depth streams share the target coordinate system {} again", describe(reference));
        coordinateSystemMismatchWarned = false;
    }
    return true;
}

static void logMatrix4x4(const std::shared_ptr<spdlog::logger>& logger,
                         spdlog::level::level_enum level,
                         const std::string& name,
                         const std::vector<std::vector<float>>& m) {
    logger->log(level, "{}:", name);
    for(int i = 0; i < 4; i++) {
        logger->log(level, "  [{:8.4f}, {:8.4f}, {:8.4f}, {:8.4f}]", m[i][0], m[i][1], m[i][2], m[i][3]);
    }
}

CalibrationHandler PointCloud::getCalibrationFor(const std::string& deviceId) {
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    const auto overrideIt = deviceCalibrations.find(deviceId);
    if(overrideIt != deviceCalibrations.end()) {
        return overrideIt->second;
    }
    if(!deviceId.empty()) {  // With multi-device calibration the id can name any pipeline device, not only this one
        if(device && device->getDeviceId() == deviceId) {
            return device->getCalibration();
        }
        for(const auto& pipelineDevice : getParentPipeline().getDevices()) {
            if(pipelineDevice && pipelineDevice->getDeviceId() == deviceId) {
                return pipelineDevice->getCalibration();
            }
        }
        if(device) {
            throw std::runtime_error("PointCloud: device '" + deviceId
                                     + "' is not part of the pipeline. Its calibration is required to transform the cloud to a camera or housing "
                                       "coordinate system of that device (set it explicitly with setDeviceCalibration for offline streams).");
        }
    }
#else
    (void)deviceId;  // On device every frame comes from this device
#endif
    if(device) {
        return device->getCalibration();
    }
    return getParentPipeline().getCalibrationData();
}

void PointCloud::setIntrinsicsFromFrame(Impl& impl, const ImgFrame& frame) {
    const auto width = frame.getWidth();
    const auto height = frame.getHeight();
    const auto intrinsics = frame.transformation.getIntrinsicMatrix();
    const float fx = intrinsics[0][0];
    const float fy = intrinsics[1][1];
    const float cx = intrinsics[0][2];
    const float cy = intrinsics[1][2];
    pimpl->logger->debug("Setting intrinsics: fx={}, fy={}, cx={}, cy={}, size={}x{}", fx, fy, cx, cy, width, height);
    impl.setIntrinsics(fx, fy, cx, cy, width, height);
}

std::string PointCloud::getReferenceDeviceId(const Extrinsics& frameExtrinsics) {
    if(!frameExtrinsics.toDeviceId.empty()) return frameExtrinsics.toDeviceId;
    if(device) return device->getDeviceId();  // No device ID (older firmware, synthetic frames): relative to the node's own device
    return {};
}

std::vector<std::vector<float>> PointCloud::getReferenceToDeviceOrigin(const std::string& referenceDeviceId,
                                                                       CameraBoardSocket referenceSocket,
                                                                       const std::string& targetDeviceId,
                                                                       CameraBoardSocket& targetOriginSocket,
                                                                       LengthUnit unit) {
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    (void)referenceSocket;
    (void)targetOriginSocket;
    (void)unit;
    throw std::runtime_error("PointCloud: the target coordinate system lives on device '" + targetDeviceId
                             + "' while the depth frame is expressed relative to device '" + referenceDeviceId
                             + "'. Targets on another device are only supported when the node runs on the host (setRunOnHost(true)).");
#else
    const auto graph = getParentPipeline().getMultiDeviceCalibration();
    if(!graph.has_value()) {
        throw std::runtime_error("PointCloud: the target coordinate system lives on device '" + targetDeviceId
                                 + "' while the depth frame is expressed relative to device '" + referenceDeviceId
                                 + "'. Transforming between devices requires a multi-device calibration on the pipeline "
                                   "(Pipeline::setMultiDeviceCalibration) that connects both devices.");
    }
    const beta::MultiDeviceCalibrationHandler handler(*graph);
    const auto referenceOrigin = handler.getDeviceSocket(referenceDeviceId);
    const auto targetOrigin = handler.getDeviceSocket(targetDeviceId);
    if(!referenceOrigin.has_value() || !targetOrigin.has_value()) {
        throw std::runtime_error("PointCloud: device '" + (referenceOrigin.has_value() ? targetDeviceId : referenceDeviceId)
                                 + "' is not part of the multi-device calibration of the pipeline, so the point cloud cannot be transformed from device '"
                                 + referenceDeviceId + "' to device '" + targetDeviceId + "'.");
    }
    const auto referenceOriginToCommon = handler.getExtrinsicsToOrigin(referenceDeviceId, *referenceOrigin);
    const auto targetOriginToCommon = handler.getExtrinsicsToOrigin(targetDeviceId, *targetOrigin);
    if(!referenceOriginToCommon.has_value() || !targetOriginToCommon.has_value() || referenceOriginToCommon->toDeviceId != targetOriginToCommon->toDeviceId
       || referenceOriginToCommon->toCameraSocket != targetOriginToCommon->toCameraSocket) {
        throw std::runtime_error(
            "PointCloud: devices '" + referenceDeviceId + "' and '" + targetDeviceId
            + "' are not connected by the multi-device calibration of the pipeline, so the point cloud cannot be transformed between them.");
    }

    std::vector<std::vector<float>> T_ref_to_referenceOrigin = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
    if(referenceSocket != *referenceOrigin) {
        T_ref_to_referenceOrigin = getCalibrationFor(referenceDeviceId).getCameraExtrinsics(referenceSocket, *referenceOrigin, false, unit);
    }
    const auto T_referenceOrigin_to_common = matrix::toVecMatrix4x4(referenceOriginToCommon->getTransformationMatrix(false, unit));
    auto T_common_to_targetOrigin = matrix::toVecMatrix4x4(targetOriginToCommon->getTransformationMatrix(false, unit));
    matrix::invertSe3Matrix4x4InPlace(T_common_to_targetOrigin);

    targetOriginSocket = *targetOrigin;
    return matrix::matMul(T_common_to_targetOrigin, matrix::matMul(T_referenceOrigin_to_common, T_ref_to_referenceOrigin));
#endif
}

void PointCloud::setCoordinateTransformation(DepthStream& stream, const ImgFrame& depthFrame, const PointCloudConfig& config) {
    auto& impl = getImpl(stream);
    auto unit = impl.targetLengthUnit;
    auto coordSystemType = config.getCoordinateSystemType();
    auto targetCameraSocket = config.getTargetCameraSocket();
    auto targetHousingCS = config.getTargetHousingCS();
    auto useSpecTranslation = config.getUseSpecTranslation();

    auto frameExtrinsics = depthFrame.transformation.getExtrinsics();  // After rectification the rotation already includes the rectification change
    auto refCamera = frameExtrinsics.toCameraSocket;
    if(refCamera == CameraBoardSocket::AUTO) {
        throw std::runtime_error(
            "PointCloud: depth frame extrinsics toCameraSocket is AUTO. "
            "Ensure the depth frame has valid extrinsics with a specific camera socket set.");
    }
    auto T_frame_to_ref = matrix::toVecMatrix4x4(frameExtrinsics.getTransformationMatrix(useSpecTranslation, unit));
    logMatrix4x4(pimpl->logger, spdlog::level::debug, "T_frame_to_ref", T_frame_to_ref);

    const std::string referenceDeviceId = getReferenceDeviceId(frameExtrinsics);
    const bool explicitTargetDevice = !config.getTargetDeviceId().empty();
    const std::string targetDeviceId = explicitTargetDevice ? config.getTargetDeviceId() : referenceDeviceId;
    const bool crossDevice = coordSystemType != PointCloudConfig::CoordinateSystemType::DEFAULT && targetDeviceId != referenceDeviceId;
    CameraBoardSocket targetRefCamera = refCamera;
    std::vector<std::vector<float>> T_ref_to_targetRef = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
    if(crossDevice) {
        T_ref_to_targetRef = getReferenceToDeviceOrigin(referenceDeviceId, refCamera, targetDeviceId, targetRefCamera, unit);
        logMatrix4x4(pimpl->logger, spdlog::level::debug, "T_ref_to_target_device_origin", T_ref_to_targetRef);
    }

    std::optional<std::vector<std::vector<float>>> T_final = std::nullopt;
    std::optional<Extrinsics> targetExtrinsics = std::nullopt;
    Extrinsics outputCoordinateSystem = frameExtrinsics;
    outputCoordinateSystem.toCameraSocket = refCamera;

    switch(coordSystemType) {
        case PointCloudConfig::CoordinateSystemType::CAMERA_SOCKET: {
            pimpl->logger->info("Using CAMERA_SOCKET transformation to {} of device '{}', via ref camera {} of device '{}'",
                                toString(targetCameraSocket),
                                targetDeviceId,
                                toString(refCamera),
                                referenceDeviceId);
            auto calibHandler = getCalibrationFor(targetDeviceId);
            auto T_targetRef_to_target = calibHandler.getCameraExtrinsics(targetRefCamera, targetCameraSocket, useSpecTranslation, unit);
            auto T_ref_to_target = matrix::matMul(T_targetRef_to_target, T_ref_to_targetRef);
            T_final = matrix::matMul(T_ref_to_target, T_frame_to_ref);
            targetExtrinsics = Extrinsics(T_ref_to_target, targetCameraSocket, unit);
            outputCoordinateSystem.toDeviceId = targetDeviceId;
            outputCoordinateSystem.toCameraSocket = targetCameraSocket;
            break;
        }

        case PointCloudConfig::CoordinateSystemType::HOUSING: {
            pimpl->logger->info("Using HOUSING transformation to housing {} of device '{}', via ref camera {} of device '{}'",
                                toString(targetHousingCS),
                                targetDeviceId,
                                toString(refCamera),
                                referenceDeviceId);
            auto calibHandler = getCalibrationFor(targetDeviceId);
            auto T_targetRef_to_housing = calibHandler.getHousingCalibration(targetRefCamera, targetHousingCS, true, unit);
            auto T_ref_to_housing = matrix::matMul(T_targetRef_to_housing, T_ref_to_targetRef);
            T_final = matrix::matMul(T_ref_to_housing, T_frame_to_ref);
            targetExtrinsics = Extrinsics(T_ref_to_housing, CameraBoardSocket::AUTO, unit);
            outputCoordinateSystem.toDeviceId = targetDeviceId;
            outputCoordinateSystem.toCameraSocket = CameraBoardSocket::AUTO;
            break;
        }

        case PointCloudConfig::CoordinateSystemType::DEFAULT: {
            auto configMat = matrix::toVecMatrix4x4(config.getTransformationMatrix());

            if(!matrix::isIdentity4x4(configMat)) {
                pimpl->logger->info("Applying custom transform composed with frame extrinsics");
                T_final = matrix::matMul(configMat, T_frame_to_ref);
                targetExtrinsics = Extrinsics(configMat, refCamera, unit);
            } else if(!matrix::isIdentity4x4(T_frame_to_ref)) {
                pimpl->logger->info("Applying frame extrinsics (T_frame_to_ref)");
                T_final = T_frame_to_ref;
            } else {
                pimpl->logger->debug("No coordinate system transformation applied (identity)");
            }
            break;
        }
    }

    if(targetExtrinsics) {
        targetExtrinsics->toDeviceId = explicitTargetDevice ? targetDeviceId : frameExtrinsics.toDeviceId;
    }
    stream.targetExtrinsics = std::move(targetExtrinsics);
    stream.outputCoordinateSystem = std::move(outputCoordinateSystem);

    if(T_final) {
        impl.setExtrinsics(*T_final);
    } else {
        impl.clearExtrinsics();
    }
}

void PointCloud::initialize(DepthStream& stream, const ImgFrame& depthFrame, const PointCloudConfig& config) {
    pimpl->logger->debug("PointCloud::initialize() called");
    auto& impl = getImpl(stream);
    impl.setLogger(pimpl->logger);

    impl.setDepthRange(config.getMinDistance(),
                       config.getMaxDistance(),
                       !config.getOrganized() && (config.getVoxelSize() > 0 || config.getMinDistance() > 0 || config.getMaxDistance() > 0));
    impl.setLengthUnit(config.getLengthUnit());  // Before intrinsics/extrinsics: they depend on the length unit

    const auto [transformationWidth, transformationHeight] = depthFrame.transformation.getSize();
    const auto fits = [](std::size_t size, std::size_t transformationSize, std::size_t padding) {
        return size == transformationSize || size == (transformationSize + padding - 1) / padding * padding;
    };
    const bool sizesFit = fits(depthFrame.getWidth(), transformationWidth, 16) && fits(depthFrame.getHeight(), transformationHeight, 2);  // Decimation padding
    if(!sizesFit && !frameSizeMismatchWarned) {
        pimpl->logger->warn(
            "PointCloud: the depth frame is {}x{}, but its transformation is for {}x{} -- the points can be in the wrong place. Update the transformation "
            "when you resize or crop a frame",
            depthFrame.getWidth(),
            depthFrame.getHeight(),
            transformationWidth,
            transformationHeight);
        frameSizeMismatchWarned = true;
    }
    setIntrinsicsFromFrame(impl, depthFrame);
    impl.setDistortion(depthFrame.transformation.getDistortionModel(), depthFrame.transformation.getDistortionCoefficients());

    setCoordinateTransformation(stream, depthFrame, config);

    stream.initialized = true;
    pimpl->logger->info("PointCloud::initialize() completed");
}

void PointCloud::computeDepthOnly(Impl& impl, const ImgFrame& depthFrame, bool organized, std::vector<Point3f>& points) {
    if(const auto* dense = impl.computeDenseOnGpu(depthFrame.getData().data(), depthFrame.data)) {  // GPU backend already applied the extrinsics
        impl.gatherPoints(dense, static_cast<size_t>(depthFrame.getWidth()) * depthFrame.getHeight(), organized, points);
        return;
    }
    impl.computePoints(depthFrame.getData().data(), organized, points);
}

bool PointCloud::canColorize(const ImgFrame& depthFrame, const ImgFrame& colorFrame) {
    const auto width = depthFrame.getWidth();
    const auto height = depthFrame.getHeight();

    if(colorFrame.getWidth() != width || colorFrame.getHeight() != height) {
        pimpl->logger->warn("PointCloud: color frame size ({}x{}) does not match depth ({}x{}) -- skipping colorization",
                            colorFrame.getWidth(),
                            colorFrame.getHeight(),
                            width,
                            height);
        return false;
    }
    if(colorFrame.getType() != ImgFrame::Type::RGB888i) {
        pimpl->logger->warn("PointCloud: color frame type ({}) is not RGB888i -- skipping colorization", static_cast<int>(colorFrame.getType()));
        return false;
    }
    if(!depthFrame.transformation.getExtrinsics().isEqualExtrinsics(colorFrame.transformation.getExtrinsics())) {
        pimpl->logger->warn("PointCloud: depth and color extrinsics differ -- colorization may be misaligned");
    }

    if(!depthFrame.transformation.isAlignedTo(colorFrame.transformation)) {
        pimpl->logger->warn("PointCloud: depth and color transformations are not aligned (intrinsics/distortion differ) -- colorization may be misaligned");
    }

    return true;
}

void PointCloud::computeColorized(Impl& impl, const ImgFrame& depthFrame, const ImgFrame& colorFrame, bool organized, std::vector<Point3fRGBA>& points) {
    if(const auto* dense = impl.computeDenseColoredOnGpu(depthFrame.getData().data(), depthFrame.data, colorFrame.getData().data(), colorFrame.data)) {
        impl.gatherPoints(dense, static_cast<size_t>(depthFrame.getWidth()) * depthFrame.getHeight(), organized, points);
        return;
    }
    impl.computePoints(depthFrame.getData().data(), colorFrame.getData().data(), organized, points);
}

template <typename PointT>
size_t PointCloud::computeStreams(const std::vector<StreamFrames>& frames, bool organized, VoxelGrid* grid, PointCloudData& output) {
    constexpr bool colored = std::is_same_v<PointT, Point3fRGBA>;
    const size_t count = frames.size();
    std::vector<DepthStream*> streams;
    streams.reserve(count);
    for(const auto& stream : frames) streams.push_back(&getDepthStream(stream.name));
    if(grid && count == 1) {
        std::vector<uint8_t> data;
        if(getImpl(*streams.front()).computeVoxelsOnGpu(*frames.front().depth, colored ? frames.front().color.get() : nullptr, grid->voxelSize(), data)) {
            const size_t total = data.size() / sizeof(PointT);
            output.setData(std::move(data));
            output.setColor(colored);
            return total;
        }
    }
    auto bufferOf = [](DepthStream& stream) -> std::vector<PointT>& {
        if constexpr(std::is_same_v<PointT, Point3fRGBA>) {
            return stream.coloredPoints;
        } else {
            return stream.points;
        }
    };

    auto computeOne = [&](size_t i) {
        auto& stream = *streams[i];
        if constexpr(std::is_same_v<PointT, Point3fRGBA>) {
            computeColorized(getImpl(stream), *frames[i].depth, *frames[i].color, organized, stream.coloredPoints);
        } else {
            computeDepthOnly(getImpl(stream), *frames[i].depth, organized, stream.points);
        }
    };

    bool parallel = count > 1;  // GPU Impls stay sequential: Vulkan resources must not be driven from several threads
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    parallel = false;
#else
    for(auto* stream : streams) parallel = parallel && !getImpl(*stream).usesGPU();
#endif
    if(parallel) {
        std::vector<std::future<void>> workers;
        workers.reserve(count - 1);
        for(size_t i = 1; i < count; ++i) {
            workers.push_back(std::async(std::launch::async, computeOne, i));
        }
        std::exception_ptr error;
        try {
            computeOne(0);
        } catch(...) {
            error = std::current_exception();
        }
        for(auto& worker : workers) {
            try {
                worker.get();
            } catch(...) {
                if(!error) error = std::current_exception();
            }
        }
        if(error) std::rethrow_exception(error);
    } else {
        for(size_t i = 0; i < count; ++i) computeOne(i);
    }

    if(grid) {
        for(auto* stream : streams) grid->add(bufferOf(*stream));
        streams.resize(1);
        grid->centroids(bufferOf(*streams.front()));
    }
    size_t total = 0;
    for(auto* stream : streams) total += bufferOf(*stream).size();
    std::vector<uint8_t> data;
    data.reserve(total * sizeof(PointT));
    for(auto* stream : streams) {
        const auto& points = bufferOf(*stream);
        const auto* bytes = reinterpret_cast<const uint8_t*>(points.data());
        data.insert(data.end(), bytes, bytes + points.size() * sizeof(PointT));
    }
    output.setData(std::move(data));
    output.setColor(colored);
    return total;
}

void PointCloud::run() {
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    *initialConfig = properties.initialConfig;  // On the host initialConfig is the source of truth; on device the properties are
#endif

    applyComputeSettings(*pimplPointCloud);
    for(auto& entry : depthStreams) {
        if(entry.second.impl) applyComputeSettings(*entry.second.impl);
    }
    auto& logger = pimpl->logger;
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");

    auto readEepromIdWhileRunning = [&]() -> std::optional<uint32_t> {
        try {
            return device ? device->getProperties().eepromId : getParentPipeline().getEepromId();
        } catch(const std::system_error&) {
            if(isRunning()) throw;
            return std::nullopt;
        }
    };
    const auto initialEepromId = readEepromIdWhileRunning();
    if(!initialEepromId) return;
    uint32_t currentEepromId = *initialEepromId;
    auto latestConfig = initialConfig;
    VoxelGrid grid;
    bool warnedOrganized = false;

    while(mainLoop()) {
        if(outputPointCloud.getQueueConnections().empty() && outputPointCloud.getConnections().empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }

        auto tAbsoluteBeginning = std::chrono::steady_clock::now();
        std::shared_ptr<MessageGroup> group;
        {
            auto blockEvent = this->inputBlockEvent();
            group = inSync.get<MessageGroup>();
        }
        if(!group) continue;

        auto frames = collectStreamFrames(*group);
        if(frames.empty()) {
            pimpl->logger->warn("PointCloud: no depth frame in MessageGroup -- skipping");
            continue;
        }
        const bool multiStream = frames.size() > 1;

        auto newConfig = inputConfig.tryGet<PointCloudConfig>();
        if(newConfig) {
            latestConfig = newConfig;
            for(auto& entry : depthStreams) entry.second.initialized = false;
        }
        auto tGotInput = std::chrono::steady_clock::now();

        const bool organized = latestConfig->getOrganized();
        const float voxelSize = latestConfig->getVoxelSize();
        if(organized && voxelSize > 0 && !warnedOrganized) {
            logger->warn("PointCloud: ignoring voxel size for organized output. Set organized to false to downsample.");
            warnedOrganized = true;
        }
        auto* activeGrid = !organized && voxelSize > 0 ? &grid : nullptr;
        if(activeGrid) {
            grid.reset(voxelSize);
        } else {
            grid = {};
        }

        const auto latestEepromId = readEepromIdWhileRunning();
        if(!latestEepromId) return;
        if(*latestEepromId > currentEepromId) {
            pimpl->logger->debug("Calibration data changed (ID: {} -> {}), reinitializing...", currentEepromId, *latestEepromId);
            for(auto& entry : depthStreams) entry.second.initialized = false;
            currentEepromId = *latestEepromId;
        }

        bool skipGroup = false;
        for(const auto& stream : frames) {
            if(!isValidDepthFrame(*stream.depth)) {
                skipGroup = true;
                break;
            }
            auto& state = getDepthStream(stream.name);
            if(hasTransformationChanged(state, *stream.depth)) state.initialized = false;
            if(!state.initialized) {
                try {
                    initialize(state, *stream.depth, *latestConfig);
                } catch(const std::exception& ex) {  // Not fatal: retry with the next group, the calibration may be fixed at runtime
                    if(!isRunning()) return;
                    if(!initializationFailedWarned) {
                        pimpl->logger->error(
                            "PointCloud: cannot initialize depth stream '{}': {} -- dropping synced groups until it succeeds", stream.name, ex.what());
                        initializationFailedWarned = true;
                    }
                    skipGroup = true;
                    break;
                }
                if(initializationFailedWarned) {
                    pimpl->logger->info("PointCloud: depth stream '{}' initialized", stream.name);
                    initializationFailedWarned = false;
                }
            }
        }
        if(skipGroup) continue;

        if(multiStream && !haveCommonTargetCoordinateSystem(frames)) continue;

        bool colorize = true;
        bool anyColor = false;
        for(const auto& stream : frames) {
            const bool streamColor = stream.color != nullptr && canColorize(*stream.depth, *stream.color);
            anyColor = anyColor || streamColor;
            colorize = colorize && streamColor;
        }
        if(anyColor && !colorize && !mixedColorWarned) {
            pimpl->logger->warn("PointCloud: not every depth stream has a usable color frame -- the merged point cloud is not colorized");
            mixedColorWarned = true;
        }

        auto pc = std::make_shared<PointCloudData>();
        const auto& primary = frames.front();
        pc->setInstanceNum(primary.depth->getInstanceNum());
        const auto& primaryState = getDepthStream(primary.name);

        const auto computeStart = std::chrono::steady_clock::now();
        const size_t totalPoints =
            colorize ? computeStreams<Point3fRGBA>(frames, organized, activeGrid, *pc) : computeStreams<Point3f>(frames, organized, activeGrid, *pc);
        computeTimeSum += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - computeStart).count();
        if(++computeTimeCount >= COMPUTE_TIME_LOG_INTERVAL) {
            pimpl->logger->debug("PointCloud: compute {:.2f} ms per group on average over {} groups ({} streams, {} points, {})",
                                 computeTimeSum / computeTimeCount,
                                 computeTimeCount,
                                 frames.size(),
                                 totalPoints,
                                 pimplPointCloud->usesGPU() ? "GPU" : "CPU");
            computeTimeSum = 0.0;
            computeTimeCount = 0;
        }

        if(!organized) {
            pc->setWidth(static_cast<unsigned int>(totalPoints));
            pc->setHeight(1);
        } else if(!multiStream) {
            pc->setWidth(primary.depth->getWidth());
            pc->setHeight(primary.depth->getHeight());
        } else {
            bool sameWidth = true;
            unsigned int totalHeight = 0;
            for(const auto& stream : frames) {
                sameWidth = sameWidth && stream.depth->getWidth() == primary.depth->getWidth();
                totalHeight += stream.depth->getHeight();
            }
            if(sameWidth) {
                pc->setWidth(primary.depth->getWidth());
                pc->setHeight(totalHeight);
            } else {
                if(!organizedLayoutWarned) {
                    pimpl->logger->warn(
                        "PointCloud: organized output requested but the depth streams differ in width -- the merged cloud is stored as a single row");
                    organizedLayoutWarned = true;
                }
                pc->setWidth(static_cast<unsigned int>(totalPoints));
                pc->setHeight(1);
            }
        }

        if(!multiStream) {
            pc->setBufferMetadataFrom(primary.depth);
            auto outputTransformation = primary.depth->getTransformation();  // Distortion describes the source image; the 3D points are already undistorted
            if(primaryState.targetExtrinsics) {
                outputTransformation.setExtrinsics(*primaryState.targetExtrinsics);
            }
            pc->setTransformation(outputTransformation);
        } else {
            pc->setBufferMetadataFrom(group);
            ImgTransformation outputTransformation(pc->getWidth(), pc->getHeight());
            if(primaryState.targetExtrinsics) {
                outputTransformation.setExtrinsics(*primaryState.targetExtrinsics);
            } else {
                const auto reference = primary.depth->transformation.getExtrinsics();
                const std::vector<std::vector<float>> identityMatrix = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
                Extrinsics identity(identityMatrix, reference.toCameraSocket, latestConfig->getLengthUnit());
                identity.toDeviceId = reference.toDeviceId;
                outputTransformation.setExtrinsics(identity);
            }
            pc->setTransformation(outputTransformation);
        }

        pc->updateBoundingBox();

        auto tProcessed = std::chrono::steady_clock::now();
        {
            auto blockEvent = this->outputBlockEvent();
            outputPointCloud.send(pc);

            if(!passthroughDepth.getQueueConnections().empty() || !passthroughDepth.getConnections().empty()) {
                for(const auto& stream : frames) {
                    passthroughDepth.send(stream.depth);
                }
            }
        }
        auto tAbsoluteEnd = std::chrono::steady_clock::now();
        this->logTiming(logger, tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);
    }
}

}  // namespace node
}  // namespace dai

template class dai::Pimpl<dai::node::PointCloud::Impl>;
