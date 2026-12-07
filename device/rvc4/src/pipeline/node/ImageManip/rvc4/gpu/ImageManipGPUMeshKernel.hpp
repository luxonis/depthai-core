#pragma once

namespace dai::gate {

// OpenCL source of the WarpGPUMesh kernels, compiled at runtime by WarpGPUMesh::init.
inline const char* kWarpMeshKernelSource = R"CLC(
inline float sample_uchar_constant_border(__global const uchar* srcBytes,
                                          __constant const ushort* borderValue,
                                          int srcWidth,
                                          int srcHeight,
                                          int srcStrideBytes,
                                          int pixelStrideBytes,
                                          int x,
                                          int y,
                                          int channel) {
    if(x < 0 || x >= srcWidth || y < 0 || y >= srcHeight) {
        return (float)borderValue[channel];
    }

    return (float)srcBytes[y * srcStrideBytes + x * pixelStrideBytes + channel];
}

inline float sample_ushort_constant_border(__global const ushort* srcShorts,
                                           __constant const ushort* borderValue,
                                           int srcWidth,
                                           int srcHeight,
                                           int srcStrideShorts,
                                           int channels,
                                           int x,
                                           int y,
                                           int channel) {
    if(x < 0 || x >= srcWidth || y < 0 || y >= srcHeight) {
        return (float)borderValue[channel];
    }

    return (float)srcShorts[y * srcStrideShorts + x * channels + channel];
}

inline void write_border_pixel(__global uchar* dstPixel, __constant const ushort* borderValue, int channels, int bytesPerChannel) {
    for(int c = 0; c < channels; ++c) {
        if(bytesPerChannel == 1) {
            dstPixel[c] = convert_uchar_sat(borderValue[c]);
        } else {
            ((__global ushort*)dstPixel)[c] = borderValue[c];
        }
    }
}

__kernel void warp_perspective_linear(
        __global const uchar* srcBytes,
        __global uchar* dstBytes,
        __global const float* meshX,
        __global const float* meshY,
        __constant const ushort* borderValue,
        int meshHeight,
        int meshWidth,
        int srcOffsetBytes,
        int dstOffsetBytes,
        int srcWidth,
        int srcHeight,
        int srcStrideBytes,
        int dstWidth,
        int dstHeight,
        int dstStrideBytes,
        int channels,
        int bytesPerChannel) {
    const int x = get_global_id(0);
    const int y = get_global_id(1);
    if(x >= dstWidth || y >= dstHeight) {
        return;
    }

    const float xf = (float)x;
    const float yf = (float)y;

    __global const uchar* srcBaseBytes = srcBytes + srcOffsetBytes;
    __global uchar* dstBaseBytes = dstBytes + dstOffsetBytes;

    const int dstPixelStride = channels * bytesPerChannel;
    __global uchar* dstPixel = dstBaseBytes + y * dstStrideBytes + x * dstPixelStride;

    const float meshCoordX = dstWidth > 1 ? xf * ((float)(meshWidth - 1) / (float)(dstWidth - 1)) : 0.0f;
    const float meshCoordY = dstHeight > 1 ? yf * ((float)(meshHeight - 1) / (float)(dstHeight - 1)) : 0.0f;
    const int meshCoordX0 = (int)floor(meshCoordX);
    const int meshCoordY0 = (int)floor(meshCoordY);
    const int meshCoordX1 = min(meshCoordX0 + 1, meshWidth - 1);
    const int meshCoordY1 = min(meshCoordY0 + 1, meshHeight - 1);
    const float tx = meshCoordX - (float)meshCoordX0;
    const float ty = meshCoordY - (float)meshCoordY0;
    const float oneMinusTx = 1.0f - tx;
    const float oneMinusTy = 1.0f - ty;
    const float w00 = oneMinusTx * oneMinusTy;
    const float w10 = tx * oneMinusTy;
    const float w01 = oneMinusTx * ty;
    const float w11 = tx * ty;

    const int meshIndex00 = meshCoordY0 * meshWidth + meshCoordX0;
    const int meshIndex10 = meshCoordY0 * meshWidth + meshCoordX1;
    const int meshIndex01 = meshCoordY1 * meshWidth + meshCoordX0;
    const int meshIndex11 = meshCoordY1 * meshWidth + meshCoordX1;

    const float srcX = meshX[meshIndex00] * w00 + meshX[meshIndex10] * w10 + meshX[meshIndex01] * w01 + meshX[meshIndex11] * w11;
    const float srcY = meshY[meshIndex00] * w00 + meshY[meshIndex10] * w10 + meshY[meshIndex01] * w01 + meshY[meshIndex11] * w11;

    if(srcX <= -1.0f || srcY <= -1.0f || srcX >= (float)srcWidth || srcY >= (float)srcHeight) {
        write_border_pixel(dstPixel, borderValue, channels, bytesPerChannel);
        return;
    }

    const int x0 = (int)floor(srcX);
    const int y0 = (int)floor(srcY);
    const int x1 = x0 + 1;
    const int y1 = y0 + 1;
    const float srcTx = srcX - (float)x0;
    const float srcTy = srcY - (float)y0;
    const float srcOneMinusTx = 1.0f - srcTx;
    const float srcOneMinusTy = 1.0f - srcTy;
    const float srcW00 = srcOneMinusTx * srcOneMinusTy;
    const float srcW10 = srcTx * srcOneMinusTy;
    const float srcW01 = srcOneMinusTx * srcTy;
    const float srcW11 = srcTx * srcTy;

    if(bytesPerChannel == 1) {
        for(int c = 0; c < channels; ++c) {
            const float c00 = sample_uchar_constant_border(
                srcBaseBytes, borderValue, srcWidth, srcHeight, srcStrideBytes, dstPixelStride, x0, y0, c);
            const float c10 = sample_uchar_constant_border(
                srcBaseBytes, borderValue, srcWidth, srcHeight, srcStrideBytes, dstPixelStride, x1, y0, c);
            const float c01 = sample_uchar_constant_border(
                srcBaseBytes, borderValue, srcWidth, srcHeight, srcStrideBytes, dstPixelStride, x0, y1, c);
            const float c11 = sample_uchar_constant_border(
                srcBaseBytes, borderValue, srcWidth, srcHeight, srcStrideBytes, dstPixelStride, x1, y1, c);
            const float value = c00 * srcW00 + c10 * srcW10 + c01 * srcW01 + c11 * srcW11;
            dstPixel[c] = convert_uchar_sat_rte(value);
        }
    } else {
        __global const ushort* srcShorts = (__global const ushort*)srcBaseBytes;
        const int srcStrideShorts = srcStrideBytes / 2;
        __global ushort* dstShorts = (__global ushort*)dstPixel;

        for(int c = 0; c < channels; ++c) {
            const float c00 =
                sample_ushort_constant_border(srcShorts, borderValue, srcWidth, srcHeight, srcStrideShorts, channels, x0, y0, c);
            const float c10 =
                sample_ushort_constant_border(srcShorts, borderValue, srcWidth, srcHeight, srcStrideShorts, channels, x1, y0, c);
            const float c01 =
                sample_ushort_constant_border(srcShorts, borderValue, srcWidth, srcHeight, srcStrideShorts, channels, x0, y1, c);
            const float c11 =
                sample_ushort_constant_border(srcShorts, borderValue, srcWidth, srcHeight, srcStrideShorts, channels, x1, y1, c);
            const float value = c00 * srcW00 + c10 * srcW10 + c01 * srcW01 + c11 * srcW11;
            dstShorts[c] = convert_ushort_sat_rte(value);
        }
    }
}

inline void write_linear_sample(__global const uchar* srcBaseBytes,
                                __global uchar* dstPixel,
                                __constant const ushort* borderValue,
                                float srcX,
                                float srcY,
                                int srcWidth,
                                int srcHeight,
                                int srcStrideBytes,
                                int dstPixelStride,
                                int channels,
                                int bytesPerChannel,
                                int opencvLinear) {
    if(srcX <= -1.0f || srcY <= -1.0f || srcX >= (float)srcWidth || srcY >= (float)srcHeight) {
        write_border_pixel(dstPixel, borderValue, channels, bytesPerChannel);
        return;
    }

    const int x0 = (int)floor(srcX);
    const int y0 = (int)floor(srcY);
    const int x1 = x0 + 1;
    const int y1 = y0 + 1;
    const float srcTx = srcX - (float)x0;
    const float srcTy = srcY - (float)y0;
    const float srcOneMinusTx = 1.0f - srcTx;
    const float srcOneMinusTy = 1.0f - srcTy;
    const float srcW00 = srcOneMinusTx * srcOneMinusTy;
    const float srcW10 = srcTx * srcOneMinusTy;
    const float srcW01 = srcOneMinusTx * srcTy;
    const float srcW11 = srcTx * srcTy;

    if(bytesPerChannel == 1) {
        for(int c = 0; c < channels; ++c) {
            const float c00 = sample_uchar_constant_border(
                srcBaseBytes, borderValue, srcWidth, srcHeight, srcStrideBytes, dstPixelStride, x0, y0, c);
            const float c10 = sample_uchar_constant_border(
                srcBaseBytes, borderValue, srcWidth, srcHeight, srcStrideBytes, dstPixelStride, x1, y0, c);
            const float c01 = sample_uchar_constant_border(
                srcBaseBytes, borderValue, srcWidth, srcHeight, srcStrideBytes, dstPixelStride, x0, y1, c);
            const float c11 = sample_uchar_constant_border(
                srcBaseBytes, borderValue, srcWidth, srcHeight, srcStrideBytes, dstPixelStride, x1, y1, c);
            const float value = c00 * srcW00 + c10 * srcW10 + c01 * srcW01 + c11 * srcW11;
            dstPixel[c] = opencvLinear ? convert_uchar_sat_rtz(value + 0.5f) : convert_uchar_sat_rte(value);
        }
    } else {
        __global const ushort* srcShorts = (__global const ushort*)srcBaseBytes;
        const int srcStrideShorts = srcStrideBytes / 2;
        __global ushort* dstShorts = (__global ushort*)dstPixel;

        for(int c = 0; c < channels; ++c) {
            const float c00 =
                sample_ushort_constant_border(srcShorts, borderValue, srcWidth, srcHeight, srcStrideShorts, channels, x0, y0, c);
            const float c10 =
                sample_ushort_constant_border(srcShorts, borderValue, srcWidth, srcHeight, srcStrideShorts, channels, x1, y0, c);
            const float c01 =
                sample_ushort_constant_border(srcShorts, borderValue, srcWidth, srcHeight, srcStrideShorts, channels, x0, y1, c);
            const float c11 =
                sample_ushort_constant_border(srcShorts, borderValue, srcWidth, srcHeight, srcStrideShorts, channels, x1, y1, c);
            const float value = c00 * srcW00 + c10 * srcW10 + c01 * srcW01 + c11 * srcW11;
            dstShorts[c] = convert_ushort_sat_rte(value);
        }
    }
}

__kernel void warp_perspective_linear_dense_mesh(
        __global const uchar* srcBytes,
        __global uchar* dstBytes,
        __global const float* meshX,
        __global const float* meshY,
        __constant const ushort* borderValue,
        int meshHeight,
        int meshWidth,
        int srcOffsetBytes,
        int dstOffsetBytes,
        int srcWidth,
        int srcHeight,
        int srcStrideBytes,
        int dstWidth,
        int dstHeight,
        int dstStrideBytes,
        int channels,
        int bytesPerChannel,
        int opencvLinear) {
    const int x = get_global_id(0);
    const int y = get_global_id(1);
    if(x >= dstWidth || y >= dstHeight) {
        return;
    }

    __global const uchar* srcBaseBytes = srcBytes + srcOffsetBytes;
    __global uchar* dstBaseBytes = dstBytes + dstOffsetBytes;

    const int dstPixelStride = channels * bytesPerChannel;
    __global uchar* dstPixel = dstBaseBytes + y * dstStrideBytes + x * dstPixelStride;
    const int meshIndex = y * meshWidth + x;
    float srcX = meshX[meshIndex];
    float srcY = meshY[meshIndex];

    if(opencvLinear) {
        if(!isfinite(srcX) || !isfinite(srcY)) {
            write_border_pixel(dstPixel, borderValue, channels, bytesPerChannel);
            return;
        }
        srcX = rint(srcX * SUBPIXEL_SCALE) * (1.0f / SUBPIXEL_SCALE);
        srcY = rint(srcY * SUBPIXEL_SCALE) * (1.0f / SUBPIXEL_SCALE);
    }

    write_linear_sample(srcBaseBytes,
                        dstPixel,
                        borderValue,
                        srcX,
                        srcY,
                        srcWidth,
                        srcHeight,
                        srcStrideBytes,
                        dstPixelStride,
                        channels,
                        bytesPerChannel,
                        opencvLinear);
}

// Dense OpenCV-compatible map stored as sub-pixel offsets from each destination pixel: the source coordinates that the
// dense kernel gets after rint(x * SUBPIXEL_SCALE). An x offset of FIXED_MESH_BORDER samples only the border.
// SUBPIXEL_SCALE and FIXED_MESH_BORDER come from the program build options.
__kernel void warp_perspective_linear_dense_fixed(
        __global const uchar* srcBytes,
        __global uchar* dstBytes,
        __global const short2* meshOffsets,
        __constant const ushort* borderValue,
        int srcOffsetBytes,
        int dstOffsetBytes,
        int srcWidth,
        int srcHeight,
        int srcStrideBytes,
        int dstWidth,
        int dstHeight,
        int dstStrideBytes,
        int channels) {
    const int x = get_global_id(0);
    const int y = get_global_id(1);
    if(x >= dstWidth || y >= dstHeight) {
        return;
    }

    __global const uchar* srcBaseBytes = srcBytes + srcOffsetBytes;
    __global uchar* dstPixel = dstBytes + dstOffsetBytes + y * dstStrideBytes + x * channels;
    const short2 offset = meshOffsets[y * dstWidth + x];
    if(offset.x == FIXED_MESH_BORDER) {
        write_border_pixel(dstPixel, borderValue, channels, 1);
        return;
    }
    const float srcX = (float)(x * SUBPIXEL_SCALE + offset.x) * (1.0f / SUBPIXEL_SCALE);
    const float srcY = (float)(y * SUBPIXEL_SCALE + offset.y) * (1.0f / SUBPIXEL_SCALE);
    write_linear_sample(srcBaseBytes, dstPixel, borderValue, srcX, srcY, srcWidth, srcHeight, srcStrideBytes, channels, channels, 1, 1);
}
)CLC";

}  // namespace dai::gate
