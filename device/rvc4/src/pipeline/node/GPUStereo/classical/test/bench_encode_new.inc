void encodeClassicalOutputs(const float* d, const float* c, size_t n, int threshold, float depthNum, uint16_t* dispOut, uint16_t* depthOut, uint8_t* confOut) {
    const uint32_t thr = static_cast<uint32_t>(std::max(threshold, 0));
    size_t i = 0;
#if defined(__aarch64__)
    const float32x4_t zero = vdupq_n_f32(0.f), c255 = vdupq_n_f32(255.f), inv255 = vdupq_n_f32(1.f / 255.f), sixteen = vdupq_n_f32(16.f);
    const float32x4_t num = vdupq_n_f32(depthNum), maxDepth = vdupq_n_f32(65535.f);
    const uint32x4_t maxDisp = vdupq_n_u32(65535), thrv = vdupq_n_u32(thr);
    for(; i + 8 <= n; i += 8) {
        uint16x8_t q16, v16;
        uint32x4_t vv[2];
        uint32x4_t qq[2];
        for(int h = 0; h < 2; ++h) {
            const float32x4_t cf = vminq_f32(vmaxnmq_f32(vld1q_f32(c + i + 4 * h), zero), c255);
            const uint32x4_t q = vcvtnq_u32_f32(vmulq_f32(c255, vsqrtq_f32(vmulq_f32(cf, inv255))));
            const float32x4_t df = vld1q_f32(d + i + 4 * h);
            const uint32x4_t valid = vandq_u32(vcgtq_f32(df, zero), vcgeq_u32(q, thrv));
            vv[h] = vandq_u32(vminq_u32(vcvtnq_u32_f32(vmulq_f32(df, sixteen)), maxDisp), valid);
            qq[h] = q;
        }
        q16 = vcombine_u16(vmovn_u32(qq[0]), vmovn_u32(qq[1]));
        v16 = vcombine_u16(vmovn_u32(vv[0]), vmovn_u32(vv[1]));
        if(confOut) vst1_u8(confOut + i, vmovn_u16(q16));
        if(dispOut) vst1q_u16(dispOut + i, v16);
        if(depthOut) {
            uint32x4_t zz[2];
            for(int h = 0; h < 2; ++h) {
                const float32x4_t z = vminq_f32(vmaxnmq_f32(vdivq_f32(num, vcvtq_f32_u32(vv[h])), zero), maxDepth);
                zz[h] = vandq_u32(vcvtq_u32_f32(z), vtstq_u32(vv[h], vv[h]));   // 0 where disparity is 0
            }
            vst1q_u16(depthOut + i, vcombine_u16(vmovn_u32(zz[0]), vmovn_u32(zz[1])));
        }
    }
#endif
    for(; i < n; ++i) {
        const float ci = std::min(std::max(c[i], 0.f), 255.f);
        const uint32_t q = static_cast<uint32_t>(std::lrint(255.f * std::sqrt(ci * (1.f / 255.f))));
        const float di = d[i];
        uint16_t v = 0;
        if(di > 0.f && q >= thr) v = static_cast<uint16_t>(std::min(65535.f, std::nearbyint(di * 16.f)));
        if(confOut) confOut[i] = static_cast<uint8_t>(q);
        if(dispOut) dispOut[i] = v;
        if(depthOut) depthOut[i] = v == 0 ? 0 : static_cast<uint16_t>(std::min(std::max(depthNum / static_cast<float>(v), 0.f), 65535.f));
    }
}
