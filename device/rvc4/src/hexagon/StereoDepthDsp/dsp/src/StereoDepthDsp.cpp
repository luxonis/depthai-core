#include "StereoDepthDsp.h"

#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <limits>
#include <memory>

#include "HAP_farf.h"
#include "HAP_vtcm_mgr.h"
#include "StereoDepthDspConfig.h"
#include "depthai/utility/Serialization.hpp"
// clang-format off
#include "hexagon_types.h"
#include "hexagon_protos.h"
// clang-format on

namespace {

template <typename T>
T readConfigField(const unsigned char* inConfig, size_t offset) {
    T value;
    memcpy(&value, inConfig + offset, sizeof(T));
    return value;
}

bool computeFrameBytes(int width, int height, size_t bytesPerPixel, size_t& outBytes) {
    if(width <= 0 || height <= 0 || bytesPerPixel == 0) {
        return false;
    }
    const size_t w = static_cast<size_t>(width);
    const size_t h = static_cast<size_t>(height);
    if(w > static_cast<size_t>(std::numeric_limits<int>::max()) / h) {
        return false;
    }
    const size_t pixels = w * h;
    if(pixels > static_cast<size_t>(std::numeric_limits<int>::max()) / bytesPerPixel) {
        return false;
    }
    outBytes = pixels * bytesPerPixel;
    return true;
}

bool hasBufferBytes(int bufferLen, size_t requiredBytes) {
    return bufferLen >= 0 && static_cast<size_t>(bufferLen) >= requiredBytes;
}

bool isAlignedTo(const void* ptr, size_t alignment) {
    return (reinterpret_cast<uintptr_t>(ptr) % alignment) == 0;
}

struct VtcmDeleter {
    void operator()(void* ptr) const {
        if(ptr != nullptr) {
            HAP_release_VTCM(ptr);
        }
    }
};

struct FreeDeleter {
    void operator()(void* ptr) const {
        free(ptr);
    }
};

}  // namespace

int StereoDepthDsp_open(const char* uri, remote_handle64* handle) {
    *handle = 0x00DEAD00;

    FARF(ALWAYS, "SpatialLocationCalculator open session\n");

    return 0;
}

int StereoDepthDsp_close(remote_handle64 handle) {
    FARF(ALWAYS, "SpatialLocationCalculator close session\n");

    return 0;
}

int StereoDepthDsp_disparityToDepth(remote_handle64 h,
                                    const unsigned char* inDisparityFrame,
                                    int inDisparityFrameLen,
                                    const unsigned char* inConfig,
                                    int inConfigLen,
                                    unsigned char* outDepthFrame,
                                    int outDepthFrameLen) {
    if(inDisparityFrame == nullptr || inConfig == nullptr || outDepthFrame == nullptr) {
        return __LINE__;
    }
    if(inConfigLen != static_cast<int>(sizeof(StereoDepthDspConfig))) {
        return __LINE__;
    }

    const int width = readConfigField<int>(inConfig, offsetof(StereoDepthDspConfig, width));
    const int height = readConfigField<int>(inConfig, offsetof(StereoDepthDspConfig, height));
    size_t requiredBytes = 0;
    if(!computeFrameBytes(width, height, sizeof(uint16_t), requiredBytes) || !hasBufferBytes(inDisparityFrameLen, requiredBytes)
       || !hasBufferBytes(outDepthFrameLen, requiredBytes)) {
        return __LINE__;
    }

    constexpr size_t kLutBytes = sizeof(StereoDepthDspConfig::disp2depthLUT);
    std::unique_ptr<void, VtcmDeleter> scratchPad(HAP_request_VTCM(sizeof(HVX_Vector) + kLutBytes, 1));
    if(!scratchPad) {
        return __LINE__;
    }

    HVX_Vector* VTCM_gather = static_cast<HVX_Vector*>(scratchPad.get());
    uint16_t* dispToDepthLut = reinterpret_cast<uint16_t*>(VTCM_gather + 1);
    memcpy(dispToDepthLut, inConfig + offsetof(StereoDepthDspConfig, disp2depthLUT), kLutBytes);

    constexpr int kVecElems = static_cast<int>(sizeof(HVX_Vector) / sizeof(uint16_t));
    for(int row = 0; row < height; ++row) {
        const uint16_t* disparity = reinterpret_cast<const uint16_t*>(inDisparityFrame) + static_cast<size_t>(row) * static_cast<size_t>(width);
        uint16_t* depth = reinterpret_cast<uint16_t*>(outDepthFrame) + static_cast<size_t>(row) * static_cast<size_t>(width);

        if(row < height - 1) {
            Q6_l2fetch_AR(const_cast<void*>(static_cast<const void*>(disparity + width)), width * 2 << 16 | width * 2 << 8 | 1 << 0);
        }

        int col = 0;
        if(isAlignedTo(disparity, alignof(HVX_Vector)) && isAlignedTo(depth, alignof(HVX_Vector))) {
#pragma clang loop interleave(enable) unroll(enable)
            for(; col + kVecElems <= width; col += kVecElems) {
                HVX_Vector vuh_disparity = *(const HVX_Vector*)&disparity[col];
                HVX_Vector vuh_disparity_double = vuh_disparity * sizeof(uint16_t);

                Q6_vgather_ARMVh(VTCM_gather, static_cast<uint32_t>(reinterpret_cast<uintptr_t>(dispToDepthLut)), kLutBytes - 1, vuh_disparity_double);

                *(HVX_Vector*)&depth[col] = *VTCM_gather;
            }
        }
        for(; col < width; ++col) {
            depth[col] = dispToDepthLut[disparity[col]];
        }
    }

    return 0;
}

int StereoDepthDsp_leftRightCheck(remote_handle64 h,
                                  const unsigned char* inDisparityLR,
                                  int inDisparityLRLen,
                                  const unsigned char* inDisparityRL,
                                  int inDisparityRLLen,
                                  const unsigned char* inConfig,
                                  int inConfigLen,
                                  unsigned char* outDisparityFrame,
                                  int outDisparityFrameLen) {
    if(inDisparityLR == nullptr || inDisparityRL == nullptr || inConfig == nullptr || outDisparityFrame == nullptr) {
        return __LINE__;
    }
    if(inConfigLen != static_cast<int>(sizeof(StereoDepthDspConfig))) {
        return __LINE__;
    }

    const int width = readConfigField<int>(inConfig, offsetof(StereoDepthDspConfig, width));
    const int height = readConfigField<int>(inConfig, offsetof(StereoDepthDspConfig, height));
    const int leftRightCheckThreshold = readConfigField<int>(inConfig, offsetof(StereoDepthDspConfig, leftRightCheckThreshold));
    const bool primarySearchR2L = readConfigField<int>(inConfig, offsetof(StereoDepthDspConfig, primarySearchR2L)) != 0;

    size_t requiredBytes = 0;
    if(!computeFrameBytes(width, height, sizeof(uint16_t), requiredBytes) || !hasBufferBytes(inDisparityLRLen, requiredBytes)
       || !hasBufferBytes(inDisparityRLLen, requiredBytes) || !hasBufferBytes(outDisparityFrameLen, requiredBytes)) {
        return __LINE__;
    }

    for(int row = 0; row < height; ++row) {
        const uint16_t* disp_LR = reinterpret_cast<const uint16_t*>(inDisparityLR) + static_cast<size_t>(row) * static_cast<size_t>(width);
        const uint16_t* __restrict__ disp_RL = reinterpret_cast<const uint16_t*>(inDisparityRL) + static_cast<size_t>(row) * static_cast<size_t>(width);
        uint16_t* out = reinterpret_cast<uint16_t*>(outDisparityFrame) + static_cast<size_t>(row) * static_cast<size_t>(width);

        for(int col = 0; col < width; ++col) {
            int16_t dispPrimaryVal = disp_LR[col];
            int16_t dispPrimaryValInt = dispPrimaryVal / 16;
            int32_t oppositeOffset = primarySearchR2L ? col + dispPrimaryValInt : col - dispPrimaryValInt;
            bool valid = oppositeOffset > 0 && oppositeOffset < width;

            int16_t dispOppositeVal = 0;
            if(valid) {
                dispOppositeVal = disp_RL[oppositeOffset];
            }

            int16_t absDiff = abs(dispPrimaryVal - dispOppositeVal);
            if(leftRightCheckThreshold * 16 > absDiff) {
                out[col] = (dispPrimaryVal + dispOppositeVal) / 2;
            } else {
                out[col] = 0;
            }
        }
    }

    return 0;
}

int StereoDepthDsp_confidenceInvalidation(remote_handle64 h,
                                          const unsigned char* inDisparityFrame,
                                          int inDisparityFrameLen,
                                          const unsigned char* inConfidenceFrame,
                                          int inConfidenceFrameLen,
                                          const unsigned char* inConfig,
                                          int inConfigLen,
                                          unsigned char* outDisparityFrame,
                                          int outDisparityFrameLen) {
    if(inDisparityFrame == nullptr || inConfidenceFrame == nullptr || inConfig == nullptr || outDisparityFrame == nullptr) {
        return __LINE__;
    }
    if(inConfigLen != static_cast<int>(sizeof(StereoDepthDspConfig))) {
        return __LINE__;
    }

    const int width = readConfigField<int>(inConfig, offsetof(StereoDepthDspConfig, width));
    const int height = readConfigField<int>(inConfig, offsetof(StereoDepthDspConfig, height));
    const uint8_t confidenceThreshold = static_cast<uint8_t>(readConfigField<int>(inConfig, offsetof(StereoDepthDspConfig, confidenceThreshold)));

    size_t requiredDispBytes = 0;
    size_t requiredConfBytes = 0;
    if(!computeFrameBytes(width, height, sizeof(uint16_t), requiredDispBytes) || !computeFrameBytes(width, height, sizeof(uint8_t), requiredConfBytes)
       || !hasBufferBytes(inDisparityFrameLen, requiredDispBytes) || !hasBufferBytes(inConfidenceFrameLen, requiredConfBytes)
       || !hasBufferBytes(outDisparityFrameLen, requiredDispBytes)) {
        return __LINE__;
    }

    constexpr int kVecElems = static_cast<int>(sizeof(HVX_VectorPair) / sizeof(uint16_t));
    const HVX_Vector vConfidenceThreshold = Q6_Vh_vsplat_R(confidenceThreshold);

    for(int row = 0; row < height; ++row) {
        const uint16_t* inDisp = reinterpret_cast<const uint16_t*>(inDisparityFrame) + static_cast<size_t>(row) * static_cast<size_t>(width);
        const uint8_t* __restrict__ inConf = reinterpret_cast<const uint8_t*>(inConfidenceFrame) + static_cast<size_t>(row) * static_cast<size_t>(width);
        uint16_t* outDisp = reinterpret_cast<uint16_t*>(outDisparityFrame) + static_cast<size_t>(row) * static_cast<size_t>(width);

        if(row < height - 1) {
            Q6_l2fetch_AR(const_cast<void*>(static_cast<const void*>(inDisp + width)), width * 2 << 16 | width * 2 << 8 | 1 << 0);
            Q6_l2fetch_AR(const_cast<void*>(static_cast<const void*>(inConf + width)), width << 16 | width << 8 | 1 << 0);
        }

        int col = 0;
        if(isAlignedTo(inDisp, alignof(HVX_VectorPair)) && isAlignedTo(inConf, alignof(HVX_Vector)) && isAlignedTo(outDisp, alignof(HVX_Vector))) {
#pragma clang loop interleave(enable)
            for(; col + kVecElems <= width; col += kVecElems) {
                HVX_VectorPair inDispVec = *(const HVX_VectorPair*)&inDisp[col];
                HVX_Vector inConfVec = *(const HVX_Vector*)&inConf[col];
                HVX_VectorPair inConfVec_u16 = Q6_Wuh_vunpack_Vub(inConfVec);  // Unpack to u16

                HVX_VectorPred pred1 = Q6_Q_vcmp_gt_VuhVuh(vConfidenceThreshold, Q6_V_lo_W(inConfVec_u16));
                HVX_Vector outDispVec1 = Q6_V_vmux_QVV(pred1, Q6_V_vzero(), Q6_V_lo_W(inDispVec));

                HVX_VectorPred pred2 = Q6_Q_vcmp_gt_VuhVuh(vConfidenceThreshold, Q6_V_hi_W(inConfVec_u16));
                HVX_Vector outDispVec2 = Q6_V_vmux_QVV(pred2, Q6_V_vzero(), Q6_V_hi_W(inDispVec));

                *(HVX_Vector*)&outDisp[col] = outDispVec1;
                *(HVX_Vector*)&outDisp[col + sizeof(HVX_Vector) / 2] = outDispVec2;
            }
        }
        for(; col < width; ++col) {
            outDisp[col] = (confidenceThreshold > inConf[col]) ? 0 : inDisp[col];
        }
    }

    return 0;
}

int StereoDepthDsp_combineDisparityMaps(remote_handle64 h,
                                        const unsigned char* inDisparityFrame,
                                        int inDisparityFrameLen,
                                        const unsigned char* inDisparityDsFrame,
                                        int inDisparityDsFrameLen,
                                        const unsigned char* inConfig,
                                        int inConfigLen,
                                        unsigned char* outDisparityFrame,
                                        int outDisparityFrameLen) {
    if(inDisparityFrame == nullptr || inDisparityDsFrame == nullptr || inConfig == nullptr || outDisparityFrame == nullptr) {
        return __LINE__;
    }
    if(inConfigLen != static_cast<int>(sizeof(StereoDepthDspConfig))) {
        return __LINE__;
    }

    const int width = readConfigField<int>(inConfig, offsetof(StereoDepthDspConfig, width));
    const int height = readConfigField<int>(inConfig, offsetof(StereoDepthDspConfig, height));
    const int numDisparities = readConfigField<int>(inConfig, offsetof(StereoDepthDspConfig, numDisparities));
    const int downscaleFactorRaw = readConfigField<int>(inConfig, offsetof(StereoDepthDspConfig, downscaleFactor));
    if(width < 2 || (width % 2) != 0 || height <= 0 || numDisparities <= 0 || downscaleFactorRaw <= 0) {
        return __LINE__;
    }

    size_t requiredFullBytes = 0;
    size_t requiredDsBytes = 0;
    const int dsWidth = width / 2;
    const int dsHeight = (height + 1) / 2;
    if(!computeFrameBytes(width, height, sizeof(uint16_t), requiredFullBytes) || !computeFrameBytes(dsWidth, dsHeight, sizeof(uint16_t), requiredDsBytes)
       || !hasBufferBytes(inDisparityFrameLen, requiredFullBytes) || !hasBufferBytes(inDisparityDsFrameLen, requiredDsBytes)
       || !hasBufferBytes(outDisparityFrameLen, requiredFullBytes)) {
        return __LINE__;
    }

    const uint16_t* reference = reinterpret_cast<const uint16_t*>(inDisparityFrame);
    const uint16_t* __restrict__ downScaled = reinterpret_cast<const uint16_t*>(inDisparityDsFrame);
    uint16_t* output = reinterpret_cast<uint16_t*>(outDisparityFrame);

    const uint16_t downscaleFactor = static_cast<uint16_t>(downscaleFactorRaw);
    const uint16_t half_disp = static_cast<uint16_t>((numDisparities - 1) * 16);

    constexpr size_t kHvxAlignment = alignof(HVX_Vector);
    const size_t rowBytes = static_cast<size_t>(width) * sizeof(uint16_t);
    const size_t alignedRowBytes = ((rowBytes + kHvxAlignment - 1) / kHvxAlignment) * kHvxAlignment;
    std::unique_ptr<uint16_t, FreeDeleter> downScaledExpandedBuf(static_cast<uint16_t*>(aligned_alloc(kHvxAlignment, alignedRowBytes)));
    if(!downScaledExpandedBuf) {
        return __LINE__;
    }
    uint16_t* downScaledExpanded = downScaledExpandedBuf.get();

    constexpr int kVecElems = static_cast<int>(sizeof(HVX_Vector) / sizeof(uint16_t));
    const HVX_Vector v_half_disp = Q6_Vh_vsplat_R(half_disp);

    for(int row = 0; row < height; row++) {
        if(row < height - 1) {
            Q6_l2fetch_AR(const_cast<void*>(static_cast<const void*>(reference + width)), width * 2 << 16 | width * 2 << 8 | 1 << 0);
            if(row % 2) {
                Q6_l2fetch_AR(const_cast<void*>(static_cast<const void*>(downScaled + dsWidth)), dsWidth << 16 | dsWidth << 8 | 1 << 0);
            }
        }

#pragma clang loop interleave(enable) vectorize(enable) unroll(enable)
        for(int hl_col = 0; hl_col < width; hl_col += 2) {
            int ll_col = hl_col / 2;
            uint16_t expanded = static_cast<uint16_t>(downScaled[ll_col] * downscaleFactor);
            downScaledExpanded[hl_col] = expanded;
            downScaledExpanded[hl_col + 1] = expanded;
        }

        int hl_col = 0;
        if(isAlignedTo(reference, alignof(HVX_Vector)) && isAlignedTo(output, alignof(HVX_Vector))) {
#pragma clang loop interleave(enable) unroll(enable)
            for(; hl_col + kVecElems <= width; hl_col += kVecElems) {
                HVX_Vector v_downScaled = *(const HVX_Vector*)&downScaledExpanded[hl_col];
                HVX_Vector v_reference = *(const HVX_Vector*)&reference[hl_col];

                HVX_VectorPred pred = Q6_Q_vcmp_gt_VuhVuh(v_downScaled, v_half_disp);

                HVX_Vector v_output = Q6_V_vmux_QVV(pred, v_downScaled, v_reference);

                *(HVX_Vector*)&output[hl_col] = v_output;
            }
        }
        for(; hl_col < width; ++hl_col) {
            output[hl_col] = (downScaledExpanded[hl_col] > half_disp) ? downScaledExpanded[hl_col] : reference[hl_col];
        }

        reference += width;
        output += width;

        if(row % 2) downScaled += dsWidth;
    }

    return 0;
}
