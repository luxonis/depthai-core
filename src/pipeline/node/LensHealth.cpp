#include "depthai/pipeline/node/LensHealth.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "depthai/device/Device.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/LensHealthReport.hpp"
#include "depthai/pipeline/datatype/TrackedFeatures.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/ImgFrameView.hpp"

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include <opencv2/imgproc.hpp>
#endif

namespace dai {
namespace node {
namespace {

constexpr std::size_t kTileGrid = 8;
constexpr std::size_t kNumTiles = kTileGrid * kTileGrid;
constexpr std::size_t kMinMatchedFeatures = 5;
constexpr float kDirtEmaAlpha = 0.25f;
constexpr float kMinActiveGradient = 1.0f;
constexpr float kMinActiveTemporalDiff = 1.0f;

struct PlaneView {
    const std::uint8_t* data = nullptr;
    std::size_t width = 0;
    std::size_t height = 0;
    std::size_t stride = 0;
};

bool isDirectLumaType(ImgFrame::Type type) {
    return type == ImgFrame::Type::GRAY8 || type == ImgFrame::Type::RAW8 || type == ImgFrame::Type::NV12 || type == ImgFrame::Type::NV21
           || type == ImgFrame::Type::YUV400p || type == ImgFrame::Type::YUV420p || type == ImgFrame::Type::YUV422p || type == ImgFrame::Type::YUV444p;
}

PlaneView getFirstPlaneChecked(const ImgFrame& frame, std::size_t minBytesPerPixel, const char* context) {
    const std::size_t width = frame.getWidth();
    const std::size_t height = frame.getHeight();
    if(!frame.data || width == 0 || height == 0) {
        throw std::runtime_error(std::string("LensHealth node: invalid dimensions or missing buffer for ") + context);
    }
    const std::size_t stride = frame.getStride();
    if(minBytesPerPixel > 0 && width > std::numeric_limits<std::size_t>::max() / minBytesPerPixel) {
        throw std::runtime_error(std::string("LensHealth node: row size overflow for ") + context);
    }
    const std::size_t minRowBytes = width * minBytesPerPixel;
    if(stride < minRowBytes) {
        throw std::runtime_error(std::string("LensHealth node: invalid stride for ") + context);
    }
    const auto pixels = frame.getData();
    const std::size_t offset = frame.fb.p1Offset;
    if(pixels.data() == nullptr || offset > pixels.size() || height > (pixels.size() - offset) / stride) {
        throw std::runtime_error(std::string("LensHealth node: first plane exceeds frame buffer for ") + context);
    }
    return PlaneView{pixels.data() + offset, width, height, stride};
}

float medianOf(std::vector<float>& values) {
    if(values.empty()) return 0.0f;
    const std::size_t mid = values.size() / 2;
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid), values.end());
    float med = values[mid];
    if((values.size() & 1u) == 0u) {
        const auto lowerMax = *std::max_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid));
        med = 0.5f * (lowerMax + med);
    }
    return med;
}

float medianOfArray(std::array<float, kNumTiles> values) {
    const std::size_t mid = kNumTiles / 2;
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid), values.end());
    const float upper = values[mid];
    const float lower = *std::max_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid));
    return 0.5f * (lower + upper);
}

struct AnalyzerState {
    std::vector<std::uint8_t> decimated;
    std::vector<std::uint8_t> prevDecimated;
    std::size_t prevW = 0;
    std::size_t prevH = 0;
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    cv::Mat grayScratch;
#endif

    // Dirt tracking state (fixed-size arrays, zero per-frame allocations).
    bool emaInitialized = false;
    std::array<float, kNumTiles> emaGrad{};
    std::array<float, kNumTiles> emaDiff{};
    std::array<std::uint32_t, kNumTiles> suspicion{};

    // Feature tracking ego-motion state (sorted by id for allocation-free matching).
    std::vector<std::pair<std::uint32_t, Point2f>> prevFeatures;
    std::vector<std::pair<std::uint32_t, Point2f>> currFeatures;
    std::vector<float> displacements;
    float latestEgoMotionPx = 0.0f;
    bool hasMotionSample = false;

    void resetSpatialState() {
        prevDecimated.clear();
        prevW = 0;
        prevH = 0;
        emaInitialized = false;
        emaGrad.fill(0.0f);
        emaDiff.fill(0.0f);
        suspicion.fill(0);
    }

    void updateEgoMotion(const TrackedFeatures& features) {
        currFeatures.clear();
        currFeatures.reserve(features.trackedFeatures.size());
        for(const auto& f : features.trackedFeatures) {
            if(f.age > 0 && std::isfinite(f.position.x) && std::isfinite(f.position.y)) {
                currFeatures.emplace_back(f.id, f.position);
            }
        }
        std::sort(currFeatures.begin(), currFeatures.end(), [](const auto& a, const auto& b) { return a.first < b.first; });

        displacements.clear();
        std::size_t i = 0;
        std::size_t j = 0;
        while(i < prevFeatures.size() && j < currFeatures.size()) {
            if(prevFeatures[i].first < currFeatures[j].first) {
                ++i;
            } else if(prevFeatures[i].first > currFeatures[j].first) {
                ++j;
            } else {
                const float dx = currFeatures[j].second.x - prevFeatures[i].second.x;
                const float dy = currFeatures[j].second.y - prevFeatures[i].second.y;
                displacements.push_back(std::hypot(dx, dy));
                ++i;
                ++j;
            }
        }

        if(displacements.size() >= kMinMatchedFeatures) {
            latestEgoMotionPx = medianOf(displacements);
            hasMotionSample = true;
        } else {
            latestEgoMotionPx = 0.0f;
            hasMotionSample = false;
        }

        prevFeatures.swap(currFeatures);
    }

    void extractDecimatedLuma(ImgFrame& frame, std::uint32_t analysisWidth, std::size_t& outW, std::size_t& outH) {
        PlaneView plane;
        const auto frameType = frame.getType();
        if(isDirectLumaType(frameType)) {
            plane = getFirstPlaneChecked(frame, 1, "inputImage");
        } else {
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
            auto view = utility::getCvFrameView(frame);
            if(view.channels() == 1) {
                plane = PlaneView{view.data, static_cast<std::size_t>(view.cols), static_cast<std::size_t>(view.rows), static_cast<std::size_t>(view.step)};
            } else {
                const int code = (frameType == ImgFrame::Type::RGB888i || frameType == ImgFrame::Type::RGB888p) ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY;
                cv::cvtColor(view, grayScratch, code);
                plane = PlaneView{grayScratch.data,
                                  static_cast<std::size_t>(grayScratch.cols),
                                  static_cast<std::size_t>(grayScratch.rows),
                                  static_cast<std::size_t>(grayScratch.step)};
            }
#else
            throw std::runtime_error("LensHealth node: unsupported inputImage type without OpenCV support; use GRAY8, RAW8, NV12, NV21, or planar YUV");
#endif
        }

        const std::size_t step = std::max<std::size_t>(1, plane.width / std::max<std::uint32_t>(1, analysisWidth));
        outW = std::max<std::size_t>(1, plane.width / step);
        outH = std::max<std::size_t>(1, plane.height / step);
        decimated.resize(outW * outH);

        if(step == 1) {
            for(std::size_t y = 0; y < outH; ++y) {
                std::memcpy(decimated.data() + y * outW, plane.data + y * plane.stride, outW);
            }
        } else {
            // 2x2 box sample at each decimated position to limit aliasing on sharp edges.
            for(std::size_t y = 0; y < outH; ++y) {
                const std::uint8_t* row0 = plane.data + (y * step) * plane.stride;
                const std::uint8_t* row1 = row0 + plane.stride;
                std::uint8_t* dst = decimated.data() + y * outW;
                for(std::size_t x = 0; x < outW; ++x) {
                    const std::size_t sx = x * step;
                    const unsigned int sum = static_cast<unsigned int>(row0[sx]) + row0[sx + 1] + row1[sx] + row1[sx + 1];
                    dst[x] = static_cast<std::uint8_t>(sum >> 2);
                }
            }
        }
    }

    void analyzeDirt(std::size_t w, std::size_t h, bool isMoving, const LensHealthConfig& config, LensHealthReport& report) {
        if(prevW != w || prevH != h) {
            resetSpatialState();
        }

        if(isMoving && prevDecimated.size() == decimated.size() && w >= kTileGrid * 2 && h >= kTileGrid * 2) {
            std::array<float, kNumTiles> tileGrad{};
            std::array<float, kNumTiles> tileDiff{};
            std::array<std::uint32_t, kNumTiles> tileCount{};

            for(std::size_t y = 0; y + 1 < h; ++y) {
                const std::size_t ty = std::min(kTileGrid - 1, (y * kTileGrid) / h);
                const std::uint8_t* row = decimated.data() + y * w;
                const std::uint8_t* rowNext = row + w;
                const std::uint8_t* prevRow = prevDecimated.data() + y * w;
                for(std::size_t x = 0; x + 1 < w; ++x) {
                    const std::size_t tx = std::min(kTileGrid - 1, (x * kTileGrid) / w);
                    const std::size_t idx = ty * kTileGrid + tx;
                    const int p = row[x];
                    const int gx = std::abs(static_cast<int>(row[x + 1]) - p);
                    const int gy = std::abs(static_cast<int>(rowNext[x]) - p);
                    const int td = std::abs(p - static_cast<int>(prevRow[x]));
                    tileGrad[idx] += static_cast<float>(gx + gy);
                    tileDiff[idx] += static_cast<float>(td);
                    ++tileCount[idx];
                }
            }

            for(std::size_t t = 0; t < kNumTiles; ++t) {
                if(tileCount[t] > 0) {
                    const float inv = 1.0f / static_cast<float>(tileCount[t]);
                    tileGrad[t] *= inv;
                    tileDiff[t] *= inv;
                }
                if(!emaInitialized) {
                    emaGrad[t] = tileGrad[t];
                    emaDiff[t] = tileDiff[t];
                } else {
                    emaGrad[t] = (1.0f - kDirtEmaAlpha) * emaGrad[t] + kDirtEmaAlpha * tileGrad[t];
                    emaDiff[t] = (1.0f - kDirtEmaAlpha) * emaDiff[t] + kDirtEmaAlpha * tileDiff[t];
                }
            }
            emaInitialized = true;

            const float medianGrad = medianOfArray(emaGrad);
            const float medianDiff = medianOfArray(emaDiff);
            if(medianGrad > kMinActiveGradient && medianDiff > kMinActiveTemporalDiff) {
                const float gradLimit = config.dirtGradientRatio * medianGrad;
                const float diffLimit = config.dirtMotionRatio * medianDiff;
                for(std::size_t t = 0; t < kNumTiles; ++t) {
                    if(emaGrad[t] < gradLimit && emaDiff[t] < diffLimit) {
                        suspicion[t] = std::min(config.dirtPersistenceFrames, suspicion[t] + 1);
                    } else if(suspicion[t] > 0) {
                        --suspicion[t];
                    }
                }
            }
        }

        std::uint32_t maxSuspicion = 0;
        std::size_t maxTile = 0;
        if(isMoving) {
            for(std::size_t t = 0; t < kNumTiles; ++t) {
                if(suspicion[t] > maxSuspicion) {
                    maxSuspicion = suspicion[t];
                    maxTile = t;
                }
            }
        }
        report.dirtScore = isMoving ? std::min(1.0f, static_cast<float>(maxSuspicion) / static_cast<float>(config.dirtPersistenceFrames)) : 0.0f;
        report.hasDirt = isMoving && maxSuspicion >= config.dirtPersistenceFrames;
        if(report.hasDirt) {
            report.dirtTileX = static_cast<std::uint8_t>(maxTile % kTileGrid);
            report.dirtTileY = static_cast<std::uint8_t>(maxTile / kTileGrid);
        } else {
            report.dirtTileX = std::nullopt;
            report.dirtTileY = std::nullopt;
        }

        prevDecimated.swap(decimated);
        prevW = w;
        prevH = h;
    }
};

float computeDepthValidFraction(const ImgFrame& depthFrame, std::uint32_t analysisWidth) {
    const auto plane = getFirstPlaneChecked(depthFrame, sizeof(std::uint16_t), "inputDepth");
    const std::size_t step = std::max<std::size_t>(1, plane.width / std::max<std::uint32_t>(1, analysisWidth));
    std::uint64_t valid = 0;
    std::uint64_t total = 0;
    for(std::size_t y = 0; y < plane.height; y += step) {
        const std::uint8_t* row = plane.data + y * plane.stride;
        for(std::size_t x = 0; x < plane.width; x += step) {
            std::uint16_t val = 0;
            std::memcpy(&val, row + x * sizeof(std::uint16_t), sizeof(val));
            if(val > 0) ++valid;
            ++total;
        }
    }
    return total > 0 ? static_cast<float>(valid) / static_cast<float>(total) : 0.0f;
}

float computeMeanConfidence(const ImgFrame& confFrame, std::uint32_t analysisWidth) {
    const auto plane = getFirstPlaneChecked(confFrame, 1, "inputConfidence");
    const std::size_t step = std::max<std::size_t>(1, plane.width / std::max<std::uint32_t>(1, analysisWidth));
    std::uint64_t sum = 0;
    std::uint64_t total = 0;
    for(std::size_t y = 0; y < plane.height; y += step) {
        const std::uint8_t* row = plane.data + y * plane.stride;
        for(std::size_t x = 0; x < plane.width; x += step) {
            sum += row[x];
            ++total;
        }
    }
    return total > 0 ? static_cast<float>(sum) / (static_cast<float>(total) * 255.0f) : 0.0f;
}

void computeFrameMetrics(const std::vector<std::uint8_t>& decimated, std::size_t w, std::size_t h, const LensHealthConfig& config, LensHealthReport& report) {
    const std::size_t total = w * h;
    std::uint64_t sum = 0;
    std::uint64_t sumSq = 0;
    std::uint64_t glareCount = 0;
    std::uint64_t darkCount = 0;
    std::int64_t lapSum = 0;
    std::int64_t lapSumSq = 0;
    std::uint64_t lapCount = 0;

    for(std::size_t y = 0; y < h; ++y) {
        const std::uint8_t* row = decimated.data() + y * w;
        const bool interiorY = (y > 0 && y + 1 < h);
        for(std::size_t x = 0; x < w; ++x) {
            const std::uint8_t p = row[x];
            sum += p;
            sumSq += static_cast<std::uint64_t>(p) * p;
            if(p >= config.glarePixelThreshold) ++glareCount;
            if(p <= config.darkPixelThreshold) ++darkCount;

            if(interiorY && x > 0 && x + 1 < w) {
                const std::int32_t lap = static_cast<std::int32_t>(row[x - w]) + row[x + w] + row[x - 1] + row[x + 1] - 4 * static_cast<std::int32_t>(p);
                lapSum += lap;
                lapSumSq += static_cast<std::int64_t>(lap) * lap;
                ++lapCount;
            }
        }
    }

    const double invTotal = 1.0 / static_cast<double>(total);
    const double mean = static_cast<double>(sum) * invTotal;
    const double variance = std::max(0.0, static_cast<double>(sumSq) * invTotal - mean * mean);
    report.intensityStdDev = static_cast<float>(std::sqrt(variance));
    report.glareFraction = static_cast<float>(static_cast<double>(glareCount) * invTotal);
    report.darkFraction = static_cast<float>(static_cast<double>(darkCount) * invTotal);

    if(lapCount > 0) {
        const double invLap = 1.0 / static_cast<double>(lapCount);
        const double lapMean = static_cast<double>(lapSum) * invLap;
        const double lapVar = std::max(0.0, static_cast<double>(lapSumSq) * invLap - lapMean * lapMean);
        report.sharpnessScore = static_cast<float>(lapVar);
    } else {
        report.sharpnessScore = 0.0f;
    }

    report.hasGlare = report.glareFraction >= config.glareFractionThreshold;
    report.isDark = report.darkFraction >= config.darkFractionThreshold;
    report.isOccluded = report.intensityStdDev <= config.occlusionVarianceThreshold;
    report.isBlurry = report.sharpnessScore < config.blurThreshold;
}

}  // namespace

LensHealth::~LensHealth() = default;

LensHealth::LensHealth(std::unique_ptr<Properties> props)
    : DeviceNodeCRTP<DeviceNode, LensHealth, LensHealthProperties>(std::move(props)),
      initialConfig(std::make_shared<LensHealthConfig>(properties.initialConfig)) {}

LensHealth::Properties& LensHealth::getProperties() {
    properties.initialConfig = *initialConfig;
    return properties;
}

LensHealth& LensHealth::setWaitForConfigInput(bool wait) {
    properties.inputConfigSync = wait;
    return *this;
}

bool LensHealth::getWaitForConfigInput() const {
    return properties.inputConfigSync;
}

LensHealth& LensHealth::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
    return *this;
}

bool LensHealth::runOnHost() const {
    if(getDevice() == nullptr || getDevice()->getPlatform() == Platform::RVC2) return true;
    return runOnHostVar.value_or(false);
}

void LensHealth::buildStage1() {
    if(!initialConfig->validate()) {
        throw std::invalid_argument(
            "LensHealth requires positive analysisWidth/processEveryNFrames/dirtPersistenceFrames, darkPixelThreshold <= glarePixelThreshold, "
            "finite nonnegative thresholds, and fractions in [0, 1]");
    }
}

void LensHealth::run() {
    auto& logger = pimpl->logger;
    LensHealthConfig config = *initialConfig;
    if(!config.validate()) {
        throw std::runtime_error("LensHealth node received invalid initial configuration");
    }
    AnalyzerState state;
    std::shared_ptr<ImgFrame> latestDepth;
    std::shared_ptr<ImgFrame> latestConfidence;
    std::uint64_t frameIndex = 0;

    while(mainLoop()) {
        const auto tBegin = std::chrono::steady_clock::now();
        std::shared_ptr<ImgFrame> inFrame;
        std::shared_ptr<LensHealthConfig> inConfig;
        std::vector<std::shared_ptr<TrackedFeatures>> queuedFeatures;
        {
            auto blockEvent = inputBlockEvent();
            if(properties.inputConfigSync) {
                inConfig = inputConfig.get<LensHealthConfig>();
            } else {
                while(auto queued = inputConfig.tryGet<LensHealthConfig>()) inConfig = std::move(queued);
            }
            inFrame = inputImage.get<ImgFrame>();
            if(!inFrame) continue;

            while(auto d = inputDepth.tryGet<ImgFrame>()) latestDepth = std::move(d);
            while(auto c = inputConfidence.tryGet<ImgFrame>()) latestConfidence = std::move(c);
            while(auto f = inputFeatures.tryGet<TrackedFeatures>()) queuedFeatures.push_back(std::move(f));
        }
        const auto tGotInput = std::chrono::steady_clock::now();

        if(inConfig) {
            if(inConfig->validate()) {
                config = *inConfig;
            } else {
                logger->warn("LensHealth ignored invalid runtime config");
            }
        }

        const bool featuresConnected = inputFeatures.isConnected();
        bool sawFeatures = false;
        if(featuresConnected) {
            for(const auto& f : queuedFeatures) {
                state.updateEgoMotion(*f);
                sawFeatures = true;
            }
        }

        const bool shouldProcess = (frameIndex % config.processEveryNFrames) == 0;
        ++frameIndex;

        std::shared_ptr<LensHealthReport> report;
        if(shouldProcess) {
            std::size_t decW = 0;
            std::size_t decH = 0;
            state.extractDecimatedLuma(*inFrame, config.analysisWidth, decW, decH);

            report = std::make_shared<LensHealthReport>();
            computeFrameMetrics(state.decimated, decW, decH, config, *report);

            const bool isMoving = featuresConnected && sawFeatures && state.hasMotionSample && state.latestEgoMotionPx > config.minEgoMotionPx;
            if(featuresConnected) {
                state.analyzeDirt(decW, decH, isMoving, config, *report);
            } else {
                report->dirtScore = 0.0f;
                report->hasDirt = false;
            }

            if(inputDepth.isConnected() && latestDepth) {
                report->stereoValidFraction = computeDepthValidFraction(*latestDepth, config.analysisWidth);
            }
            if(inputConfidence.isConnected() && latestConfidence) {
                report->stereoMeanConfidence = computeMeanConfidence(*latestConfidence, config.analysisWidth);
            }
            report->stereoDegraded = (report->stereoValidFraction.has_value() && *report->stereoValidFraction < config.minStereoValidFraction)
                                     || (config.minStereoMeanConfidence > 0.0f && report->stereoMeanConfidence.has_value()
                                         && *report->stereoMeanConfidence < config.minStereoMeanConfidence);

            if(report->isOccluded || report->isDark || report->hasDirt || report->stereoDegraded) {
                report->status = LensHealthReport::Status::DEGRADED;
            } else if(report->isBlurry || report->hasGlare) {
                report->status = LensHealthReport::Status::WARNING;
            } else {
                report->status = LensHealthReport::Status::OK;
            }

            report->setBufferMetadataFrom(inFrame);
            report->processingTimeMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - tGotInput).count();
        }

        const auto tProcessed = std::chrono::steady_clock::now();
        {
            auto blockEvent = outputBlockEvent();
            if(report) out.send(report);
            passthrough.send(inFrame);
        }
        logTiming(logger, tBegin, tGotInput, tProcessed, std::chrono::steady_clock::now());
    }
}

}  // namespace node
}  // namespace dai
