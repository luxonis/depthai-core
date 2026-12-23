#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { DAI_ELEM_U8 = 0, DAI_ELEM_S8 = 1, DAI_ELEM_U16 = 2, DAI_ELEM_S16 = 3, DAI_ELEM_F16 = 4, DAI_ELEM_S32 = 5, DAI_ELEM_F32 = 6, DAI_ELEM_F64 = 7 };
enum { DAI_ERROR_NULL = -1, DAI_ERROR_SIZE = -2, DAI_ERROR_TYPE = -3, DAI_ERROR_STRIDE = -4, DAI_ERROR_OVERLAP = -5, DAI_ERROR_ARG = -6, DAI_ERROR_PANIC = -7 };

typedef struct DaiImage {
    uint8_t* data;
    int64_t stride;
    int32_t width;
    int32_t height;
    uint8_t elem;
    uint8_t channels;
    uint8_t reserved[6];
} DaiImage;

typedef void (*DaiTask)(void* context, int32_t index);

int32_t dai_imgproc_set_simd_cap(int32_t cap, int32_t* level);
int32_t dai_imgproc_mat3_mul(const double* a, const double* b, double* out);
int32_t dai_imgproc_mat3_invert(const double* m, double* out, int32_t* invertible);
int32_t dai_imgproc_parallel_for(int32_t count, double work_ns, DaiTask task, void* context);

#ifdef __cplusplus
}
#endif
