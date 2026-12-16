#pragma once

#include <spdlog/spdlog.h>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "vendor/dai_device_tof.h"

namespace dai {
struct ToFConfig;
}

class tofVD55H1 {
   public:
    tofVD55H1(uint32_t rawWidth, uint32_t rawHeight, bool wantConfidence, bool wantIntensity, std::shared_ptr<spdlog::logger> logger);
    ~tofVD55H1();

    tofVD55H1(const tofVD55H1&) = delete;
    tofVD55H1& operator=(const tofVD55H1&) = delete;

    bool processFrame(const uint8_t* gray16Data, int dmaBufFd = -1);
    int64_t getNextExposureTimeNs() const;
    void applyConfig(const dai::ToFConfig& cfg);
    void recreateWithConfidence();  // No-op when the processor already has the confidence plane
    void buildRadialToPerpLut(const std::array<std::array<float, 3>, 3>& K, const std::vector<float>& distCoeffs);
    void buildIdentityLut();

    const std::vector<float>& radialToPerpLut() const {
        return r2pLut;
    }
    const uint8_t* getDepthPtr() const;
    size_t getDepthSizeBytes() const;
    const uint8_t* getAmplitudePtr() const;
    const uint8_t* getConfidencePtr() const;
    const uint8_t* getIntensityPtr() const;
    size_t getFloatPlaneSizeBytes() const;

    uint32_t getDepthWidth() const;
    uint32_t getDepthHeight() const;

    using Float16ToUint8Lut = std::array<uint8_t, 1 << 16>;
    static Float16ToUint8Lut makeFloat16ToUint8Log1pLut(float outScale, float inScale);
    static void transposeFloat32ToUint8(const float* src, uint8_t* dst, uint32_t srcW, uint32_t srcH, const Float16ToUint8Lut& lut);
    static void transposeFloat16ToUint8(const void* src, uint8_t* dst, uint32_t srcW, uint32_t srcH, const Float16ToUint8Lut& lut);

   private:
    dai_device_tof_output output() const;  // The plane pointers are valid until the next processFrame
    void create();

    dai_device_tof_params params{};
    std::optional<dai_device_tof_config> config;
    std::unique_ptr<dai_device_tof, void (*)(dai_device_tof*)> handle;
    std::vector<float> r2pLut;
    std::shared_ptr<spdlog::logger> logger;
};
