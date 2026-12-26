#pragma once

#if defined(__aarch64__) && defined(__ARM_NEON)
    #define DEPTHAI_HAVE_POINT_CLOUD_NEON 1

    #include <arm_neon.h>

    #include <algorithm>
    #include <array>
    #include <cstddef>
    #include <cstdint>

    #include "depthai/common/Point2f.hpp"
    #include "depthai/common/Point3f.hpp"

namespace dai {
namespace utility {

static_assert(sizeof(Point2f) == 3 * sizeof(float) && sizeof(Point3f) == 3 * sizeof(float), "vld3q_f32 loads one point per 3 floats");

struct NeonTransform {
    float32x4_t row0, row1, row2, shiftX, shiftY, shiftZ;
};

inline __attribute__((always_inline)) Point3f* writeValidPoints4(  // Each store writes 4 bytes past its point
    uint16x4_t depth,
    float32x4_t rayX,
    float32x4_t rayY,
    float scale,
    const NeonTransform* t,
    uint32_t validBytes,
    Point3f* next) {
    const float32x4_t pz = vmulq_n_f32(vcvtq_f32_u32(vmovl_u16(depth)), scale);
    const float32x4_t px = vmulq_f32(rayX, pz);
    const float32x4_t py = vmulq_f32(rayY, pz);
    float32x4_t x = px, y = py, z = pz;
    if(t) {
        x = vaddq_f32(vfmaq_laneq_f32(vfmaq_laneq_f32(vmulq_laneq_f32(py, t->row0, 1), px, t->row0, 0), pz, t->row0, 2), t->shiftX);
        y = vaddq_f32(vfmaq_laneq_f32(vfmaq_laneq_f32(vmulq_laneq_f32(py, t->row1, 1), px, t->row1, 0), pz, t->row1, 2), t->shiftY);
        z = vaddq_f32(vfmaq_laneq_f32(vfmaq_laneq_f32(vmulq_laneq_f32(py, t->row2, 1), px, t->row2, 0), pz, t->row2, 2), t->shiftZ);
    }
    const float32x4_t xz01 = vzip1q_f32(x, z), xz23 = vzip2q_f32(x, z), yy01 = vzip1q_f32(y, y), yy23 = vzip2q_f32(y, y);
    vst1q_f32(&next->x, vzip1q_f32(xz01, yy01));
    next += validBytes & 1;
    vst1q_f32(&next->x, vzip2q_f32(xz01, yy01));
    next += validBytes >> 8 & 1;
    vst1q_f32(&next->x, vzip1q_f32(xz23, yy23));
    next += validBytes >> 16 & 1;
    vst1q_f32(&next->x, vzip2q_f32(xz23, yy23));
    return next + (validBytes >> 24);
}

inline unsigned int writeValidPointsNeon(const uint8_t* depthRow,
                                         unsigned int columns,
                                         unsigned int columnsLeftOver,
                                         const Point2f* rays,
                                         const float* sharedRayY,
                                         float scale,
                                         const std::array<std::array<float, 4>, 3>* extrinsics,
                                         uint32_t minDepth,
                                         uint32_t maxDepth,
                                         Point3f*& out) {
    if(minDepth > UINT16_MAX) return 0;
    NeonTransform transform{};
    if(extrinsics) {
        const auto& e = *extrinsics;
        transform = {vld1q_f32(e[0].data()), vld1q_f32(e[1].data()), vld1q_f32(e[2].data()), vdupq_n_f32(e[0][3]), vdupq_n_f32(e[1][3]), vdupq_n_f32(e[2][3])};
    }
    const NeonTransform* t = extrinsics ? &transform : nullptr;
    const uint16x8_t low = vdupq_n_u16(static_cast<uint16_t>(std::max(minDepth, 1u)));
    const uint16x8_t high = vdupq_n_u16(static_cast<uint16_t>(maxDepth));
    const float32x4_t rowY = vdupq_n_f32(sharedRayY ? *sharedRayY : 0.0f);
    Point3f* next = out;
    unsigned int col = 0;
    for(; col + 8 + columnsLeftOver <= columns; col += 8) {
        const uint16x8_t depth = vreinterpretq_u16_u8(vld1q_u8(depthRow + col * sizeof(uint16_t)));
        const uint16x8_t inRange = vandq_u16(vcgeq_u16(depth, low), vcleq_u16(depth, high));
        const uint64_t validBytes = vget_lane_u64(vreinterpret_u64_u8(vand_u8(vmovn_u16(inRange), vdup_n_u8(1))), 0);
        if(validBytes == 0) continue;
        const float32x4x3_t a = vld3q_f32(&rays[col].x), b = vld3q_f32(&rays[col + 4].x);
        next = writeValidPoints4(vget_low_u16(depth), a.val[0], sharedRayY ? rowY : a.val[1], scale, t, static_cast<uint32_t>(validBytes), next);
        next = writeValidPoints4(vget_high_u16(depth), b.val[0], sharedRayY ? rowY : b.val[1], scale, t, static_cast<uint32_t>(validBytes >> 32), next);
    }
    out = next;
    return col;
}

struct NeonBounds {
    float32x4_t minX, minY, minZ, maxX, maxY, maxZ;

    explicit NeonBounds(const float32x4x3_t& p) : minX(p.val[0]), minY(p.val[1]), minZ(p.val[2]), maxX(minX), maxY(minY), maxZ(minZ) {}
    void add(const float32x4x3_t& p) {
        minX = vminnmq_f32(minX, p.val[0]), minY = vminnmq_f32(minY, p.val[1]), minZ = vminnmq_f32(minZ, p.val[2]);
        maxX = vmaxnmq_f32(maxX, p.val[0]), maxY = vmaxnmq_f32(maxY, p.val[1]), maxZ = vmaxnmq_f32(maxZ, p.val[2]);
    }
};

inline size_t boundingBoxNeon(const Point3f* points, size_t count, Point3f& low, Point3f& high) {
    if(count < 8) return 0;
    NeonBounds a(vld3q_f32(&points[0].x)), b(vld3q_f32(&points[4].x));
    size_t i = 8;
    for(; i + 8 <= count; i += 8) {
        a.add(vld3q_f32(&points[i].x));
        b.add(vld3q_f32(&points[i + 4].x));
    }
    low = {vminnmvq_f32(vminnmq_f32(a.minX, b.minX)), vminnmvq_f32(vminnmq_f32(a.minY, b.minY)), vminnmvq_f32(vminnmq_f32(a.minZ, b.minZ))};
    high = {vmaxnmvq_f32(vmaxnmq_f32(a.maxX, b.maxX)), vmaxnmvq_f32(vmaxnmq_f32(a.maxY, b.maxY)), vmaxnmvq_f32(vmaxnmq_f32(a.maxZ, b.maxZ))};
    return i;
}

}  // namespace utility
}  // namespace dai
#endif
