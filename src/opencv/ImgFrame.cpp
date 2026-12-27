#include "depthai/pipeline/datatype/ImgFrame.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <opencv2/core/base.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/imgproc.hpp>
#include <utility>

#include "utility/ImgFrameView.hpp"

#ifdef DEPTHAI_HAVE_NV12_AVX2
    #include <immintrin.h>
#elif defined(__aarch64__) && (defined(__ARM_NEON) || defined(__ARM_NEON__))
    #include <arm_neon.h>
    #define DEPTHAI_HAVE_NV12_NEON 1
#endif

namespace dai {
namespace {
constexpr int kBt601Cy = 1220542;
constexpr int kBt601Shift = 20;
constexpr int kBt601Round = 1 << (kBt601Shift - 1);

#if defined(DEPTHAI_HAVE_NV12_AVX2) || defined(DEPTHAI_HAVE_NV12_NEON)
constexpr int kBt601Cub = 2116026;
constexpr int kBt601Cug = -409993;
constexpr int kBt601Cvg = -852492;
constexpr int kBt601Cvr = 1673527;

template <bool IsNv21>
inline void convertNv12TailRow(const uint8_t* y0, const uint8_t* y1, const uint8_t* uv, uint8_t* d0, uint8_t* d1, int col, int width) {
    for(; col < width; col += 2) {
        const int u = (IsNv21 ? uv[col + 1] : uv[col]) - 128;
        const int v = (IsNv21 ? uv[col] : uv[col + 1]) - 128;
        const int ruv = kBt601Cvr * v + kBt601Round;
        const int guv = kBt601Cug * u + kBt601Cvg * v + kBt601Round;
        const int buv = kBt601Cub * u + kBt601Round;
        for(int dr = 0; dr < 2; ++dr) {
            const uint8_t* yr = dr == 0 ? y0 : y1;
            uint8_t* d = dr == 0 ? d0 : d1;
            for(int dc = 0; dc < 2; ++dc) {
                const int yy = std::max(0, static_cast<int>(yr[col + dc]) - 16) * kBt601Cy;
                const size_t dstIdx = static_cast<size_t>(col + dc) * 3;
                d[dstIdx + 0] = static_cast<uint8_t>(std::clamp((yy + buv) >> kBt601Shift, 0, 255));
                d[dstIdx + 1] = static_cast<uint8_t>(std::clamp((yy + guv) >> kBt601Shift, 0, 255));
                d[dstIdx + 2] = static_cast<uint8_t>(std::clamp((yy + ruv) >> kBt601Shift, 0, 255));
            }
        }
    }
}
#endif

#ifdef DEPTHAI_HAVE_NV12_AVX2

__attribute__((target("avx2"))) inline void convertNv12RowAvx2(const uint8_t* yRow,
                                                               const __m256i& ruvLo,
                                                               const __m256i& ruvHi,
                                                               const __m256i& guvLo,
                                                               const __m256i& guvHi,
                                                               const __m256i& buvLo,
                                                               const __m256i& buvHi,
                                                               uint8_t* dst) {
    const __m256i vCy = _mm256_set1_epi32(kBt601Cy);
    const __m128i ySub = _mm_subs_epu8(_mm_loadu_si128(reinterpret_cast<const __m128i*>(yRow)), _mm_set1_epi8(16));

    const __m256i cyLo = _mm256_mullo_epi32(_mm256_cvtepu8_epi32(ySub), vCy);
    const __m256i cyHi = _mm256_mullo_epi32(_mm256_cvtepu8_epi32(_mm_srli_si128(ySub, 8)), vCy);

    const __m256i bLo = _mm256_srai_epi32(_mm256_add_epi32(cyLo, buvLo), kBt601Shift);
    const __m256i gLo = _mm256_srai_epi32(_mm256_add_epi32(cyLo, guvLo), kBt601Shift);
    const __m256i rLo = _mm256_srai_epi32(_mm256_add_epi32(cyLo, ruvLo), kBt601Shift);
    const __m256i bHi = _mm256_srai_epi32(_mm256_add_epi32(cyHi, buvHi), kBt601Shift);
    const __m256i gHi = _mm256_srai_epi32(_mm256_add_epi32(cyHi, guvHi), kBt601Shift);
    const __m256i rHi = _mm256_srai_epi32(_mm256_add_epi32(cyHi, ruvHi), kBt601Shift);

    const __m256i b16 = _mm256_permute4x64_epi64(_mm256_packs_epi32(bLo, bHi), 0xD8);
    const __m256i g16 = _mm256_permute4x64_epi64(_mm256_packs_epi32(gLo, gHi), 0xD8);
    const __m256i r16 = _mm256_permute4x64_epi64(_mm256_packs_epi32(rLo, rHi), 0xD8);

    const __m128i b8 = _mm_packus_epi16(_mm256_castsi256_si128(b16), _mm256_extracti128_si256(b16, 1));
    const __m128i g8 = _mm_packus_epi16(_mm256_castsi256_si128(g16), _mm256_extracti128_si256(g16, 1));
    const __m128i r8 = _mm_packus_epi16(_mm256_castsi256_si128(r16), _mm256_extracti128_si256(r16, 1));

    const __m128i shufB0 = _mm_setr_epi8(0, -1, -1, 1, -1, -1, 2, -1, -1, 3, -1, -1, 4, -1, -1, 5);
    const __m128i shufG0 = _mm_setr_epi8(-1, 0, -1, -1, 1, -1, -1, 2, -1, -1, 3, -1, -1, 4, -1, -1);
    const __m128i shufR0 = _mm_setr_epi8(-1, -1, 0, -1, -1, 1, -1, -1, 2, -1, -1, 3, -1, -1, 4, -1);
    const __m128i shufB1 = _mm_setr_epi8(-1, -1, 6, -1, -1, 7, -1, -1, 8, -1, -1, 9, -1, -1, 10, -1);
    const __m128i shufG1 = _mm_setr_epi8(5, -1, -1, 6, -1, -1, 7, -1, -1, 8, -1, -1, 9, -1, -1, 10);
    const __m128i shufR1 = _mm_setr_epi8(-1, 5, -1, -1, 6, -1, -1, 7, -1, -1, 8, -1, -1, 9, -1, -1);
    const __m128i shufB2 = _mm_setr_epi8(-1, 11, -1, -1, 12, -1, -1, 13, -1, -1, 14, -1, -1, 15, -1, -1);
    const __m128i shufG2 = _mm_setr_epi8(-1, -1, 11, -1, -1, 12, -1, -1, 13, -1, -1, 14, -1, -1, 15, -1);
    const __m128i shufR2 = _mm_setr_epi8(10, -1, -1, 11, -1, -1, 12, -1, -1, 13, -1, -1, 14, -1, -1, 15);

    const __m128i out0 = _mm_or_si128(_mm_or_si128(_mm_shuffle_epi8(b8, shufB0), _mm_shuffle_epi8(g8, shufG0)), _mm_shuffle_epi8(r8, shufR0));
    const __m128i out1 = _mm_or_si128(_mm_or_si128(_mm_shuffle_epi8(b8, shufB1), _mm_shuffle_epi8(g8, shufG1)), _mm_shuffle_epi8(r8, shufR1));
    const __m128i out2 = _mm_or_si128(_mm_or_si128(_mm_shuffle_epi8(b8, shufB2), _mm_shuffle_epi8(g8, shufG2)), _mm_shuffle_epi8(r8, shufR2));

    _mm_storeu_si128(reinterpret_cast<__m128i*>(dst + 0), out0);
    _mm_storeu_si128(reinterpret_cast<__m128i*>(dst + 16), out1);
    _mm_storeu_si128(reinterpret_cast<__m128i*>(dst + 32), out2);
}

template <bool IsNv21>
__attribute__((target("avx2"))) void convertTwoPlaneSimdImpl(
    const uint8_t* yPtr, size_t yStep, const uint8_t* uvPtr, size_t uvStep, uint8_t* dstPtr, size_t dstStep, int width, int height) {
    const __m256i vCub = _mm256_set1_epi32(kBt601Cub);
    const __m256i vCug = _mm256_set1_epi32(kBt601Cug);
    const __m256i vCvg = _mm256_set1_epi32(kBt601Cvg);
    const __m256i vCvr = _mm256_set1_epi32(kBt601Cvr);
    const __m256i vRnd = _mm256_set1_epi32(kBt601Round);
    const __m128i v128 = _mm_set1_epi8(static_cast<char>(128));
    const __m128i shufU =
        IsNv21 ? _mm_setr_epi8(1, 1, 3, 3, 5, 5, 7, 7, 9, 9, 11, 11, 13, 13, 15, 15) : _mm_setr_epi8(0, 0, 2, 2, 4, 4, 6, 6, 8, 8, 10, 10, 12, 12, 14, 14);
    const __m128i shufV =
        IsNv21 ? _mm_setr_epi8(0, 0, 2, 2, 4, 4, 6, 6, 8, 8, 10, 10, 12, 12, 14, 14) : _mm_setr_epi8(1, 1, 3, 3, 5, 5, 7, 7, 9, 9, 11, 11, 13, 13, 15, 15);

    for(int r = 0; r < height; r += 2) {
        const uint8_t* y0 = yPtr + static_cast<size_t>(r) * yStep;
        const uint8_t* y1 = y0 + yStep;
        const uint8_t* uv = uvPtr + static_cast<size_t>(r >> 1) * uvStep;
        uint8_t* d0 = dstPtr + static_cast<size_t>(r) * dstStep;
        uint8_t* d1 = d0 + dstStep;

        int c = 0;
        for(; c + 16 <= width; c += 16) {
            const __m128i uvSigned = _mm_sub_epi8(_mm_loadu_si128(reinterpret_cast<const __m128i*>(uv + c)), v128);
            const __m128i u8 = _mm_shuffle_epi8(uvSigned, shufU);
            const __m128i v8 = _mm_shuffle_epi8(uvSigned, shufV);

            const __m256i uLo = _mm256_cvtepi8_epi32(u8);
            const __m256i vLo = _mm256_cvtepi8_epi32(v8);
            const __m256i uHi = _mm256_cvtepi8_epi32(_mm_srli_si128(u8, 8));
            const __m256i vHi = _mm256_cvtepi8_epi32(_mm_srli_si128(v8, 8));

            const __m256i ruvLo = _mm256_add_epi32(_mm256_mullo_epi32(vCvr, vLo), vRnd);
            const __m256i ruvHi = _mm256_add_epi32(_mm256_mullo_epi32(vCvr, vHi), vRnd);
            const __m256i guvLo = _mm256_add_epi32(_mm256_add_epi32(_mm256_mullo_epi32(vCug, uLo), _mm256_mullo_epi32(vCvg, vLo)), vRnd);
            const __m256i guvHi = _mm256_add_epi32(_mm256_add_epi32(_mm256_mullo_epi32(vCug, uHi), _mm256_mullo_epi32(vCvg, vHi)), vRnd);
            const __m256i buvLo = _mm256_add_epi32(_mm256_mullo_epi32(vCub, uLo), vRnd);
            const __m256i buvHi = _mm256_add_epi32(_mm256_mullo_epi32(vCub, uHi), vRnd);

            convertNv12RowAvx2(y0 + c, ruvLo, ruvHi, guvLo, guvHi, buvLo, buvHi, d0 + static_cast<size_t>(c) * 3);
            convertNv12RowAvx2(y1 + c, ruvLo, ruvHi, guvLo, guvHi, buvLo, buvHi, d1 + static_cast<size_t>(c) * 3);
        }
        convertNv12TailRow<IsNv21>(y0, y1, uv, d0, d1, c, width);
    }
}
#endif

#ifdef DEPTHAI_HAVE_NV12_NEON
inline uint8x16_t packChannelNeon(int32x4_t c0, int32x4_t c1, int32x4_t c2, int32x4_t c3) {
    const uint16x8_t lo = vqmovun_high_s32(vqmovun_s32(vshrq_n_s32(c0, kBt601Shift)), vshrq_n_s32(c1, kBt601Shift));
    const uint16x8_t hi = vqmovun_high_s32(vqmovun_s32(vshrq_n_s32(c2, kBt601Shift)), vshrq_n_s32(c3, kBt601Shift));
    return vqmovn_high_u16(vqmovn_u16(lo), hi);
}

inline void convertNv12RowNeon(const uint8_t* yRow,
                               int32x4_t ruv0,
                               int32x4_t ruv1,
                               int32x4_t ruv2,
                               int32x4_t ruv3,
                               int32x4_t guv0,
                               int32x4_t guv1,
                               int32x4_t guv2,
                               int32x4_t guv3,
                               int32x4_t buv0,
                               int32x4_t buv1,
                               int32x4_t buv2,
                               int32x4_t buv3,
                               uint8_t* dst) {
    const int32x4_t vCy = vdupq_n_s32(kBt601Cy);
    const uint8x16_t ySub = vqsubq_u8(vld1q_u8(yRow), vdupq_n_u8(16));
    const uint16x8_t yLo16 = vmovl_u8(vget_low_u8(ySub));
    const uint16x8_t yHi16 = vmovl_high_u8(ySub);

    const int32x4_t cy0 = vmulq_s32(vreinterpretq_s32_u32(vmovl_u16(vget_low_u16(yLo16))), vCy);
    const int32x4_t cy1 = vmulq_s32(vreinterpretq_s32_u32(vmovl_high_u16(yLo16)), vCy);
    const int32x4_t cy2 = vmulq_s32(vreinterpretq_s32_u32(vmovl_u16(vget_low_u16(yHi16))), vCy);
    const int32x4_t cy3 = vmulq_s32(vreinterpretq_s32_u32(vmovl_high_u16(yHi16)), vCy);

    uint8x16x3_t bgr;
    bgr.val[0] = packChannelNeon(vaddq_s32(cy0, buv0), vaddq_s32(cy1, buv1), vaddq_s32(cy2, buv2), vaddq_s32(cy3, buv3));
    bgr.val[1] = packChannelNeon(vaddq_s32(cy0, guv0), vaddq_s32(cy1, guv1), vaddq_s32(cy2, guv2), vaddq_s32(cy3, guv3));
    bgr.val[2] = packChannelNeon(vaddq_s32(cy0, ruv0), vaddq_s32(cy1, ruv1), vaddq_s32(cy2, ruv2), vaddq_s32(cy3, ruv3));
    vst3q_u8(dst, bgr);
}

template <bool IsNv21>
void convertTwoPlaneSimdImpl(const uint8_t* yPtr, size_t yStep, const uint8_t* uvPtr, size_t uvStep, uint8_t* dstPtr, size_t dstStep, int width, int height) {
    const int32x4_t vCub = vdupq_n_s32(kBt601Cub);
    const int32x4_t vCug = vdupq_n_s32(kBt601Cug);
    const int32x4_t vCvg = vdupq_n_s32(kBt601Cvg);
    const int32x4_t vCvr = vdupq_n_s32(kBt601Cvr);
    const int32x4_t vRnd = vdupq_n_s32(kBt601Round);
    const uint8x8_t vSignFlip = vdup_n_u8(0x80);

    for(int r = 0; r < height; r += 2) {
        const uint8_t* y0 = yPtr + static_cast<size_t>(r) * yStep;
        const uint8_t* y1 = y0 + yStep;
        const uint8_t* uv = uvPtr + static_cast<size_t>(r >> 1) * uvStep;
        uint8_t* d0 = dstPtr + static_cast<size_t>(r) * dstStep;
        uint8_t* d1 = d0 + dstStep;

        int c = 0;
        for(; c + 16 <= width; c += 16) {
            const uint8x8x2_t uvPair = vld2_u8(uv + c);
            const int16x8_t u16 = vmovl_s8(vreinterpret_s8_u8(veor_u8(IsNv21 ? uvPair.val[1] : uvPair.val[0], vSignFlip)));
            const int16x8_t v16 = vmovl_s8(vreinterpret_s8_u8(veor_u8(IsNv21 ? uvPair.val[0] : uvPair.val[1], vSignFlip)));

            const int32x4_t uLo = vmovl_s16(vget_low_s16(u16));
            const int32x4_t uHi = vmovl_high_s16(u16);
            const int32x4_t vLo = vmovl_s16(vget_low_s16(v16));
            const int32x4_t vHi = vmovl_high_s16(v16);

            const int32x4_t ruvLo = vmlaq_s32(vRnd, vLo, vCvr);
            const int32x4_t ruvHi = vmlaq_s32(vRnd, vHi, vCvr);
            const int32x4_t guvLo = vmlaq_s32(vmlaq_s32(vRnd, uLo, vCug), vLo, vCvg);
            const int32x4_t guvHi = vmlaq_s32(vmlaq_s32(vRnd, uHi, vCug), vHi, vCvg);
            const int32x4_t buvLo = vmlaq_s32(vRnd, uLo, vCub);
            const int32x4_t buvHi = vmlaq_s32(vRnd, uHi, vCub);

            const int32x4_t ruv0 = vzip1q_s32(ruvLo, ruvLo);
            const int32x4_t ruv1 = vzip2q_s32(ruvLo, ruvLo);
            const int32x4_t ruv2 = vzip1q_s32(ruvHi, ruvHi);
            const int32x4_t ruv3 = vzip2q_s32(ruvHi, ruvHi);

            const int32x4_t guv0 = vzip1q_s32(guvLo, guvLo);
            const int32x4_t guv1 = vzip2q_s32(guvLo, guvLo);
            const int32x4_t guv2 = vzip1q_s32(guvHi, guvHi);
            const int32x4_t guv3 = vzip2q_s32(guvHi, guvHi);

            const int32x4_t buv0 = vzip1q_s32(buvLo, buvLo);
            const int32x4_t buv1 = vzip2q_s32(buvLo, buvLo);
            const int32x4_t buv2 = vzip1q_s32(buvHi, buvHi);
            const int32x4_t buv3 = vzip2q_s32(buvHi, buvHi);

            convertNv12RowNeon(y0 + c, ruv0, ruv1, ruv2, ruv3, guv0, guv1, guv2, guv3, buv0, buv1, buv2, buv3, d0 + static_cast<size_t>(c) * 3);
            convertNv12RowNeon(y1 + c, ruv0, ruv1, ruv2, ruv3, guv0, guv1, guv2, guv3, buv0, buv1, buv2, buv3, d1 + static_cast<size_t>(c) * 3);
        }
        convertNv12TailRow<IsNv21>(y0, y1, uv, d0, d1, c, width);
    }
}
#endif

bool tryConvertTwoPlaneSimd(const uint8_t* yPtr, size_t yStep, const uint8_t* uvPtr, size_t uvStep, int width, int height, bool isNv21, cv::Mat& output) {
#if defined(DEPTHAI_HAVE_NV12_AVX2) || defined(DEPTHAI_HAVE_NV12_NEON)
    #if defined(DEPTHAI_HAVE_NV12_AVX2)
    const bool canConvert = utility::hasTwoPlaneAvx2FastPath(width, height);
    #else
    const bool canConvert = width >= 16 && height >= 2 && (width % 2 == 0) && (height % 2 == 0);
    #endif
    if(!canConvert || yStep < static_cast<size_t>(width) || uvStep < static_cast<size_t>(width)) {
        return false;
    }
    #if defined(DEPTHAI_HAVE_NV12_NEON) && defined(DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4)
    constexpr int64_t kMaxRvc4NeonPixels = 1920LL * 1200LL;
    if(static_cast<int64_t>(width) * static_cast<int64_t>(height) > kMaxRvc4NeonPixels) {
        return false;
    }
    #endif
    output.create(height, width, CV_8UC3);
    const auto convert = isNv21 ? convertTwoPlaneSimdImpl<true> : convertTwoPlaneSimdImpl<false>;
    #ifdef DEPTHAI_HAVE_NV12_AVX2
    constexpr int64_t kMaxSingleThreadPixels = 1920LL * 1200LL;
    const int bands = static_cast<int64_t>(width) * static_cast<int64_t>(height) > kMaxSingleThreadPixels ? 3 : 1;
    #else
    constexpr int bands = 1;  // on the six OAK4 cores more threads double the CPU time for little speed
    #endif
    const auto bandStart = [&](int band) { return height / 2 * band / bands * 2; };  // even, because two rows share one chroma row
    const auto convertBands = [&](const cv::Range& range) {
        const int row = bandStart(range.start);
        convert(yPtr + row * yStep, yStep, uvPtr + row / 2 * uvStep, uvStep, output.ptr(row), output.step[0], width, bandStart(range.end) - row);
    };
    if(bands == 1) {
        convertBands({0, 1});
    } else {
        cv::parallel_for_({0, bands}, convertBands);
    }
    return true;
#else
    (void)yPtr;
    (void)yStep;
    (void)uvPtr;
    (void)uvStep;
    (void)width;
    (void)height;
    (void)isNv21;
    (void)output;
    return false;
#endif
}

#if defined(DEPTHAI_HAVE_NV12_AVX2) || defined(DEPTHAI_HAVE_NV12_NEON)
    #ifdef DEPTHAI_HAVE_NV12_AVX2
__attribute__((target("avx2")))
    #endif
void swapRedBlueRow(const uint8_t* src, uint8_t* dst, int width) {
    int x = 0;
    #ifdef DEPTHAI_HAVE_NV12_AVX2
    const __m256i order = _mm256_broadcastsi128_si256(_mm_setr_epi8(2, 1, 0, 5, 4, 3, 8, 7, 6, 11, 10, 9, 14, 13, 12, 15));
    for(; x + 11 <= width; x += 10) {  // two blocks of 5 pixels; the 16th byte of a block is overwritten by the next one
        const uint8_t* s = src + 3 * x;
        uint8_t* d = dst + 3 * x;
        const __m256i swapped = _mm256_shuffle_epi8(_mm256_loadu2_m128i(reinterpret_cast<const __m128i*>(s + 15), reinterpret_cast<const __m128i*>(s)), order);
        _mm_storeu_si128(reinterpret_cast<__m128i*>(d), _mm256_castsi256_si128(swapped));
        _mm_storeu_si128(reinterpret_cast<__m128i*>(d + 15), _mm256_extracti128_si256(swapped, 1));
    }
    #else
    for(; x + 16 <= width; x += 16) {
        uint8x16x3_t pixels = vld3q_u8(src + 3 * x);
        std::swap(pixels.val[0], pixels.val[2]);
        vst3q_u8(dst + 3 * x, pixels);
    }
    #endif
    for(; x < width; ++x) {
        dst[3 * x + 0] = src[3 * x + 2];
        dst[3 * x + 1] = src[3 * x + 1];
        dst[3 * x + 2] = src[3 * x + 0];
    }
}
#endif

void bgrToRgb(const cv::Mat& bgr, cv::Mat& rgb) {
#if defined(DEPTHAI_HAVE_NV12_AVX2) || defined(DEPTHAI_HAVE_NV12_NEON)
    #ifdef DEPTHAI_HAVE_NV12_AVX2
    static const bool canUseSimd = __builtin_cpu_supports("avx2");
    #else
    constexpr bool canUseSimd = true;
    #endif
    if(canUseSimd && !bgr.empty()) {
        for(int y = 0; y < bgr.rows; ++y) swapRedBlueRow(bgr.ptr(y), rgb.ptr(y), bgr.cols);
        return;
    }
#endif
    cv::cvtColor(bgr, rgb, cv::ColorConversionCodes::COLOR_BGR2RGB);
}

class HeapMemory : public Memory {  // unlike VectorMemory it does not fill the buffer with zeros first
   public:
    explicit HeapMemory(size_t size) : bytes(new uint8_t[size]), capacity(size), size(size) {}
    span<uint8_t> getData() override {
        return {bytes.get(), size};
    }
    span<const uint8_t> getData() const override {
        return {bytes.get(), size};
    }
    size_t getMaxSize() const override {
        return capacity;
    }
    size_t getOffset() const override {
        return 0;
    }
    void setSize(size_t newSize) override {
        if(newSize > capacity) {
            std::unique_ptr<uint8_t[]> grown(new uint8_t[newSize]());
            std::copy_n(bytes.get(), size, grown.get());
            bytes = std::move(grown);
            capacity = newSize;
        }
        size = newSize;
    }

   private:
    std::unique_ptr<uint8_t[]> bytes;
    size_t capacity;
    size_t size;
};
}  // namespace
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wswitch-enum"
ImgFrame& ImgFrame::setFrame(const cv::Mat frame) {
    std::vector<uint8_t> dataVec;
    dataVec.reserve(frame.total() * frame.elemSize());
    if(!frame.isContinuous()) {
        for(int i = 0; i < frame.rows; i++) {
            dataVec.insert(dataVec.end(), frame.ptr(i), frame.ptr(i) + frame.cols * frame.elemSize());
        }
    } else {
        dataVec.insert(dataVec.begin(), frame.data, frame.data + frame.total() * frame.elemSize());
    }
    setData(std::move(dataVec));
    const auto start = fb.p1Offset;
    for(auto* offset : {&fb.p1Offset, &fb.p2Offset, &fb.p3Offset}) *offset -= std::min(*offset, start);  // The first plane is now at the start of the data
    return *this;
}

namespace {
class FrameMemoryHolder : public cv::MatAllocator {  // keeps the frame Memory until the last cv::Mat header of the view is gone
   public:
    explicit FrameMemoryHolder(std::shared_ptr<Memory> memory) : memory(std::move(memory)) {}
    cv::UMatData* allocate(int dims, const int* sizes, int type, void* data, size_t* step, cv::AccessFlag flags, cv::UMatUsageFlags usageFlags) const override {
        return cv::Mat::getStdAllocator()->allocate(dims, sizes, type, data, step, flags, usageFlags);
    }
    bool allocate(cv::UMatData* u, cv::AccessFlag accessFlags, cv::UMatUsageFlags usageFlags) const override {
        return cv::Mat::getStdAllocator()->allocate(u, accessFlags, usageFlags);
    }
    void deallocate(cv::UMatData* u) const override {
        delete u;
        delete this;
    }

   private:
    std::shared_ptr<Memory> memory;
};

void holdMemory(cv::Mat& mat, const std::shared_ptr<Memory>& data) {
    auto holder = std::make_unique<FrameMemoryHolder>(data);
    mat.u = new cv::UMatData(holder.get());
    holder.release();
    mat.u->data = mat.u->origdata = mat.data;
    mat.u->size = mat.dataend - mat.datastart;
    mat.addref();
}

void requireData(const ImgFrame& frame, int64_t requiredSize) {
    const auto actualSize = static_cast<int64_t>(frame.data->getSize());
    if(actualSize < requiredSize) {
        throw std::runtime_error("ImgFrame doesn't have enough data to encode specified frame, required " + std::to_string(requiredSize) + ", actual "
                                 + std::to_string(actualSize) + ". Maybe metadataOnly transfer was made?");
    }
    if(frame.getWidth() <= 0 || frame.getHeight() <= 0) {
        throw std::runtime_error("ImgFrame metadata not valid (width or height = 0)");
    }
}

std::pair<cv::Mat, cv::Mat> twoPlaneViews(const ImgFrame& frame) {  // Y and interleaved chroma of an NV12 or NV21 frame
    const cv::Size size(frame.getWidth(), frame.getHeight());
    const size_t step = frame.getStride();
    const int64_t yOffset = frame.fb.p1Offset;
    const int64_t uvOffset = yOffset + frame.getPlaneStride();
    const auto planeEnd = [&](int64_t offset, int rows) { return offset + static_cast<int64_t>(step) * (rows - 1) + size.width; };
    requireData(frame, std::max(planeEnd(yOffset, size.height), planeEnd(uvOffset, size.height / 2)));
    uint8_t* data = frame.data->getData().data();
    return {cv::Mat(size, CV_8UC1, data + yOffset, step), cv::Mat(size / 2, CV_8UC2, data + uvOffset, step)};
}
}  // namespace

namespace utility {
bool neutralNv12ToGray(const cv::Mat& luma, const cv::Mat& chroma, cv::Mat& gray) {
    for(int y = 0; y < chroma.rows; ++y) {
        const uint8_t* uv = chroma.ptr(y);
        if(uv[0] != 128 || std::memcmp(uv, uv + 1, 2 * chroma.cols - 1) != 0) return false;
    }
    gray.create(luma.size(), CV_8UC1);
    const int width = luma.cols;  // A local bound: the loop is not vectorized with luma.cols
    for(int y = 0; y < luma.rows; ++y) {
        const uint8_t* src = luma.ptr(y);
        uint8_t* dst = gray.ptr(y);
        for(int x = 0; x < width; ++x) dst[x] = std::min((std::max(src[x] - 16, 0) * kBt601Cy + kBt601Round) >> kBt601Shift, 255);
    }
    return true;
}

bool neutralNv12ToGray(const ImgFrame& frame, cv::Mat& gray) {
    if(frame.getType() != ImgFrame::Type::NV12) return false;
    const auto [luma, chroma] = twoPlaneViews(frame);
    return neutralNv12ToGray(luma, chroma, gray);
}

void setNeutralNv12(ImgFrame& frame, const cv::Mat& gray) {
    CV_Assert(gray.type() == CV_8UC1 && gray.cols % 2 == 0 && gray.rows % 2 == 0);
    constexpr int kGrayToLuma = 900726;  // Sum of the R, G and B weights of Y in OpenCV
    const size_t pixels = gray.total();
    const int width = gray.cols;
    auto memory = std::make_shared<HeapMemory>(pixels * 3 / 2);
    uint8_t* dst = memory->getData().data();
    for(int y = 0; y < gray.rows; ++y) {
        const uint8_t* src = gray.ptr(y);
        for(int x = 0; x < width; ++x) dst[x] = (src[x] * kGrayToLuma + (16 << kBt601Shift) + kBt601Round) >> kBt601Shift;
        dst += width;
    }
    std::fill_n(dst, pixels / 2, uint8_t{128});
    frame.setType(ImgFrame::Type::NV12);
    frame.setSize(gray.cols, gray.rows);
    frame.fb.stride = gray.cols;
    frame.fb.p1Offset = 0;
    frame.fb.p2Offset = frame.fb.p3Offset = pixels;
    frame.data = std::move(memory);
}
}  // namespace utility

cv::Mat ImgFrame::getFrame(bool deepCopy) {
    cv::Size size = {0, 0};
    int type = 0;
    int64_t offset = fb.p1Offset;
    switch(getType()) {
        case Type::RGB888i:
        case Type::BGR888i:
            size = cv::Size(getWidth(), getHeight());
            type = CV_8UC3;
            break;
        case Type::BGR888p:
        case Type::RGB888p:
            size = cv::Size(getWidth(), getHeight() * 3);
            type = CV_8UC1;
            offset = 0;  // The first color plane is not always the first one in memory
            break;
        case Type::YUV420p:
        case Type::NV12:
        case Type::NV21:
            size = cv::Size(getWidth(), getPlaneHeight() * 3 / 2);
            type = CV_8UC1;
            break;

        case Type::YUV422i:
            size = cv::Size(getWidth(), getHeight());
            type = CV_8UC2;
            break;

        case Type::RAW8:
        case Type::GRAY8:
            size = cv::Size(getWidth(), getHeight());
            type = CV_8UC1;
            break;

        case Type::GRAYF16:
            size = cv::Size(getWidth(), getHeight());
            type = CV_16FC1;
            break;

        case Type::RAW16:
        case Type::RAW14:
        case Type::RAW12:
        case Type::RAW10:
            size = cv::Size(getWidth(), getHeight());
            type = CV_16UC1;
            break;

        case Type::RAW32:
            size = cv::Size(getWidth(), getHeight());
            type = CV_32SC1;
            break;
        case Type::RGB161616:
            size = cv::Size(getWidth(), getHeight());
            type = CV_16UC3;
            break;
        case Type::RGBF16F16F16i:
        case Type::BGRF16F16F16i:
            size = cv::Size(getWidth(), getHeight());
            type = CV_16FC3;
            break;
        case Type::RGBF16F16F16p:
        case Type::BGRF16F16F16p:
            size = cv::Size(getWidth(), getHeight() * 3);
            type = CV_16FC1;
            offset = 0;
            break;

        case Type::BITSTREAM:
        default:
            size = cv::Size(static_cast<int>(getData().size()), 1);
            type = CV_8UC1;
            offset = 0;
            break;
    }

    if(offset >= static_cast<int64_t>(data->getSize())) offset = 0;  // RVC2 sends an invalid offset with frames made in a Script node
    const int64_t rowBytes = static_cast<int64_t>(CV_ELEM_SIZE(type)) * size.width;
    const bool ignoreShortStride = deepCopy || getType() == Type::BITSTREAM;  // BITSTREAM frames keep the stride of the encoder input
    const int64_t step = fb.stride == 0 || (ignoreShortStride && fb.stride < rowBytes) ? rowBytes : fb.stride;
    requireData(*this, offset + step * (size.height - 1) + rowBytes);  // the last row needs no padding

    cv::Mat mat(size, type, data->getData().data() + offset, step);
    if(deepCopy) return mat.clone();
    holdMemory(mat, data);
    return mat;
}

cv::Mat ImgFrame::getCvFrame(cv::MatAllocator* allocator) {
    auto mergePlanarChannels = [&](int cvType, cv::Mat& output, size_t offset0, size_t offset1, size_t offset2) -> void {
        cv::Size s(getWidth(), getHeight());
        std::vector<cv::Mat> channels;
        channels.push_back(cv::Mat(s, cvType, (uint8_t*)getData().data() + offset0, getStride()));
        channels.push_back(cv::Mat(s, cvType, (uint8_t*)getData().data() + offset1, getStride()));
        channels.push_back(cv::Mat(s, cvType, (uint8_t*)getData().data() + offset2, getStride()));
        cv::merge(channels, output);
    };
    const bool twoPlane = getType() == Type::NV12 || getType() == Type::NV21;
    cv::Mat frame = twoPlane ? cv::Mat() : getFrame();
    cv::Mat output;
    if(allocator != nullptr) {
        output.allocator = allocator;
    }

    switch(getType()) {
        case Type::RGB888i:
            cv::cvtColor(frame, output, cv::ColorConversionCodes::COLOR_RGB2BGR);
            break;

        case Type::BGR888i:
            frame.copyTo(output);
            break;

        case Type::RGBF16F16F16i:
            frame.convertTo(frame, CV_32FC3);  // opencv does not support color conversions from FP16 to RGB. Need to convert to FP32 first
            cv::cvtColor(frame, output, cv::ColorConversionCodes::COLOR_RGB2BGR);
            output.convertTo(output, CV_16FC3);
            break;

        case Type::RGB888p: {
            cv::Size s(getWidth(), getHeight());
            std::vector<cv::Mat> channels;
            size_t offset0 = 0;
            size_t offset1 = s.area();
            size_t offset2 = s.area() * 2;
            if(fb.p1Offset != 0 || fb.p2Offset != 0 || fb.p3Offset != 0) {  // If any of the offsets are set, use all of them
                offset0 = fb.p1Offset;
                offset1 = fb.p2Offset;
                offset2 = fb.p3Offset;
            }
            mergePlanarChannels(CV_8UC1, output, offset2, offset1, offset0);  // RGB -> BGR
        } break;

        case Type::BGR888p: {
            cv::Size s(getWidth(), getHeight());
            std::vector<cv::Mat> channels;
            size_t offset0 = 0;
            size_t offset1 = s.area();
            size_t offset2 = s.area() * 2;
            if(fb.p1Offset != 0 || fb.p2Offset != 0 || fb.p3Offset != 0) {  // If any of the offsets are set, use all of them
                offset0 = fb.p1Offset;
                offset1 = fb.p2Offset;
                offset2 = fb.p3Offset;
            }
            mergePlanarChannels(CV_8UC1, output, offset0, offset1, offset2);  //  BGR
        } break;

        case Type::RGBF16F16F16p: {
            cv::Size s(getWidth(), getHeight());
            std::vector<cv::Mat> channels;
            size_t offset0 = 0;
            size_t offset1 = s.area() * 2;
            size_t offset2 = s.area() * 4;
            if(fb.p1Offset != 0 || fb.p2Offset != 0 || fb.p3Offset != 0) {
                offset0 = fb.p1Offset;
                offset1 = fb.p2Offset;
                offset2 = fb.p3Offset;
            }
            mergePlanarChannels(CV_16FC1, output, offset2, offset1, offset0);  // RGB -> BGR
        } break;

        case Type::BGRF16F16F16p: {
            cv::Size s(getWidth(), getHeight());
            std::vector<cv::Mat> channels;
            size_t offset0 = 0;
            size_t offset1 = s.area() * 2;
            size_t offset2 = s.area() * 4;
            if(fb.p1Offset != 0 || fb.p2Offset != 0 || fb.p3Offset != 0) {
                offset0 = fb.p1Offset;
                offset1 = fb.p2Offset;
                offset2 = fb.p3Offset;
            }
            mergePlanarChannels(CV_16FC1, output, offset0, offset1, offset2);  // BGR
        } break;

        case Type::YUV420p:
            cv::cvtColor(frame, output, cv::ColorConversionCodes::COLOR_YUV2BGR_IYUV);
            break;

        case Type::YUV422i:
            cv::cvtColor(frame, output, cv::ColorConversionCodes::COLOR_YUV2BGR_YUYV);
            break;

        case Type::NV12:
        case Type::NV21: {
            const bool isNv21 = getType() == Type::NV21;
            int code = isNv21 ? cv::ColorConversionCodes::COLOR_YUV2BGR_NV21 : cv::ColorConversionCodes::COLOR_YUV2BGR_NV12;
            const auto [frameY, frameUV] = twoPlaneViews(*this);
            if(!tryConvertTwoPlaneSimd(frameY.data, frameY.step, frameUV.data, frameUV.step, frameY.cols, frameY.rows, isNv21, output)) {
                cv::cvtColorTwoPlane(frameY, frameUV, output, code);
            }
        } break;

        case Type::RAW8:
        case Type::RAW16:
        case Type::RAW14:
        case Type::RAW12:
        case Type::RAW10:
        case Type::GRAY8:
        case Type::GRAYF16:
            frame.copyTo(output);
            break;

        default:
            frame.copyTo(output);
            break;
    }

    return output;
}

ImgFrame& ImgFrame::setCvFrame(const cv::Mat mat, Type type) {
    setType(type);
    setSize(mat.cols, mat.rows);
    fb.p1Offset = fb.p2Offset = fb.p3Offset = 0;
    unsigned int size = mat.cols * mat.rows;

    auto convertInputDepth = [&](int depth) {
        if(mat.depth() == depth) return mat;
        cv::Mat converted;
        mat.convertTo(converted, depth);
        return converted;
    };

    auto writeData = [&](int rows, int cols, int cvType, auto&& write) {  // write into the new buffer directly instead of copying a temporary
        auto memory = std::make_shared<HeapMemory>(static_cast<size_t>(rows) * cols * CV_ELEM_SIZE(cvType));
        cv::Mat dst(rows, cols, cvType, memory->getData().data());
        write(dst);
        CV_Assert(dst.data == memory->getData().data());  // OpenCV reallocates dst on a size or type mismatch
        data = std::move(memory);
    };

    auto setPlanarDataVec =
        [size](const cv::Mat& input, std::vector<uint8_t>& dataVec, size_t offsetB, size_t offsetG, size_t offsetR, size_t stride, int cvType) {
            cv::Mat chB(input.rows, input.cols, cvType, dataVec.data() + size * offsetB, stride);
            cv::Mat chG(input.rows, input.cols, cvType, dataVec.data() + size * offsetG, stride);
            cv::Mat chR(input.rows, input.cols, cvType, dataVec.data() + size * offsetR, stride);
            std::vector<cv::Mat> channels = {chB, chG, chR};  // assumes mat is BGR
            cv::split(input, channels);
        };

    switch(type) {
        case Type::RGB888i: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols * 3;
            writeData(mat.rows, mat.cols, CV_8UC3, [&](cv::Mat& dst) { bgrToRgb(convertInputDepth(CV_8U), dst); });
        } break;

        case Type::BGR888i: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols * 3;
            const cv::Mat input = convertInputDepth(CV_8U);
            setFrame(input);
        } break;

        case Type::RGB161616: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols * 6;
            writeData(
                mat.rows, mat.cols, CV_16UC3, [&](cv::Mat& dst) { cv::cvtColor(convertInputDepth(CV_16U), dst, cv::ColorConversionCodes::COLOR_BGR2RGB); });
        } break;

        case Type::RGBF16F16F16i: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols * 6;
            cv::Mat rgb;
            cv::cvtColor(convertInputDepth(CV_32F), rgb, cv::ColorConversionCodes::COLOR_BGR2RGB);  // opencv has no FP16 color conversions
            writeData(mat.rows, mat.cols, CV_16FC3, [&](cv::Mat& dst) { rgb.convertTo(dst, CV_16F); });
        } break;

        case Type::BGRF16F16F16i: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols * 3 * 2;
            const cv::Mat input = convertInputDepth(CV_16F);
            setFrame(input);
        } break;

        case Type::RGB888p: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols;
            fb.p2Offset = size;
            fb.p3Offset = size * 2;
            const cv::Mat input = convertInputDepth(CV_8U);
            std::vector<uint8_t> dataVec(size * 3);
            setPlanarDataVec(input, dataVec, 2, 1, 0, fb.stride, CV_8UC1);  // R channel is first == 0 offset
            setData(std::move(dataVec));
        } break;

        case Type::RGBF16F16F16p: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols * 2;
            fb.p2Offset = size * 2;
            fb.p3Offset = size * 4;
            std::vector<uint8_t> dataVec(size * 3 * 2);
            const cv::Mat input = convertInputDepth(CV_16F);
            setPlanarDataVec(input, dataVec, 2 * 2, 1 * 2, 0, fb.stride, CV_16FC1);  // R channel is first == 0 offset
            setData(std::move(dataVec));
        } break;

        case Type::BGR888p: {
            fb.stride = mat.cols;
            fb.p2Offset = size;
            fb.p3Offset = size * 2;

            std::vector<uint8_t> dataVec(size * 3);
            const cv::Mat input = convertInputDepth(CV_8U);
            setPlanarDataVec(input, dataVec, 0, 1, 2, fb.stride, CV_8UC1);  // B channel is first
            setData(std::move(dataVec));
        } break;

        case Type::BGRF16F16F16p: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols * 2;
            fb.p2Offset = size * 2;
            fb.p3Offset = size * 4;
            std::vector<uint8_t> dataVec(size * 3 * 2);
            const cv::Mat input = convertInputDepth(CV_16F);
            setPlanarDataVec(input, dataVec, 0, 1 * 2, 2 * 2, fb.stride, CV_16FC1);  // B channel is first
            setData(std::move(dataVec));
        } break;

        case Type::YUV420p: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols;
            fb.p2Offset = size;
            fb.p3Offset = fb.p2Offset + size / 4;
            writeData(mat.rows * 3 / 2, mat.cols, CV_8UC1, [&](cv::Mat& dst) { cv::cvtColor(mat, dst, cv::ColorConversionCodes::COLOR_BGR2YUV_I420); });
        } break;

        case Type::NV12:
        case Type::NV21: {
            CV_Assert(mat.channels() == 3);
            fb.stride = mat.cols;
            fb.p2Offset = size;
            fb.p3Offset = size;
            auto code = type == Type::NV12 ? cv::COLOR_BGR2YUV_I420 : cv::COLOR_BGR2YUV_YV12;
            writeData(mat.rows * 3 / 2, mat.cols, CV_8UC1, [&](cv::Mat& dst) {
                cv::cvtColor(mat, dst, code);  // Y plane lands in place, the planar chroma below it is interleaved next
                int chromaRows = mat.rows / 2;
                int chromaCols = mat.cols / 2;
                const cv::Mat planar = dst.rowRange(mat.rows, dst.rows).clone();
                const size_t uvSize = planar.total() / 2;
                cv::Mat uvDest(chromaRows, chromaCols, CV_8UC2, dst.ptr(mat.rows));
                cv::Mat chromaPlane1(chromaRows, chromaCols, CV_8UC1, planar.data);           // if NV12: U plane, if NV21: V plane
                cv::Mat chromaPlane2(chromaRows, chromaCols, CV_8UC1, planar.data + uvSize);  // if NV12: V plane, if NV21: U plane
                cv::merge(std::vector<cv::Mat>{chromaPlane1, chromaPlane2}, uvDest);
            });
        } break;

        case Type::YUV422i: {
            CV_Assert(mat.cols % 2 == 0);
            fb.stride = mat.cols * 2;
            if(mat.channels() == 2) {
                CV_Assert(mat.depth() == CV_8U);
                setFrame(mat);
                break;
            }
            CV_Assert(mat.channels() == 3);
            const cv::Mat input = convertInputDepth(CV_8U);
            std::vector<uint8_t> dataVec(static_cast<size_t>(fb.stride) * mat.rows);
            for(int y = 0; y < input.rows; ++y) {
                const auto* src = input.ptr<cv::Vec3b>(y);
                uint8_t* dst = dataVec.data() + static_cast<size_t>(y) * fb.stride;
                for(int x = 0; x < input.cols; x += 2) {
                    int u = 0, v = 0;
                    for(int i = 0; i < 2; ++i) {
                        const int b = src[x + i][0], g = src[x + i][1], r = src[x + i][2];
                        dst[2 * (x + i)] = cv::saturate_cast<uint8_t>(((66 * r + 129 * g + 25 * b + 128) >> 8) + 16);
                        u += -38 * r - 74 * g + 112 * b;
                        v += 112 * r - 94 * g - 18 * b;
                    }
                    dst[2 * x + 1] = cv::saturate_cast<uint8_t>(((u / 2 + 128) >> 8) + 128);
                    dst[2 * x + 3] = cv::saturate_cast<uint8_t>(((v / 2 + 128) >> 8) + 128);
                }
            }
            setData(std::move(dataVec));
        } break;

        case Type::RAW8:
        case Type::GRAY8: {
            fb.stride = mat.cols;
            const cv::Mat input = convertInputDepth(CV_8U);
            if(input.channels() == 3) {
                writeData(mat.rows, mat.cols, CV_8UC1, [&](cv::Mat& dst) { cv::cvtColor(input, dst, cv::ColorConversionCodes::COLOR_BGR2GRAY); });
            } else {
                setFrame(input);
            }
        } break;
        case Type::RAW14:
        case Type::RAW12:
        case Type::RAW10:
        case Type::RAW16: {
            fb.stride = mat.cols * 2;
            const cv::Mat input = convertInputDepth(CV_16U);
            if(input.channels() == 3) {
                writeData(mat.rows, mat.cols, CV_16UC1, [&](cv::Mat& dst) { cv::cvtColor(input, dst, cv::ColorConversionCodes::COLOR_BGR2GRAY); });
            } else {
                setFrame(input);
            }
        } break;

        case Type::RAW32: {
            CV_Assert(mat.channels() == 1);
            fb.stride = mat.cols * 4;
            const cv::Mat input = convertInputDepth(CV_32S);
            setFrame(input);
        } break;

        case Type::GRAYF16: {
            CV_Assert(mat.channels() == 1);
            fb.stride = mat.cols * 2;
            const cv::Mat input = convertInputDepth(CV_16F);
            setFrame(input);
        } break;

        default:
            setFrame(mat);
            break;
    }
    return *this;
}
#pragma GCC diagnostic pop

}  // namespace dai
