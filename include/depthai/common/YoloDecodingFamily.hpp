#pragma once

#include <cstdint>

enum class YoloDecodingFamily : std::int32_t {
    TLBR,  // top left bottom right anchor free: yolo v6r2, v8, v10, v11
    R1AF,  // anchor free center/size: yolo v6, v6r1
    v5AB,
    v3AB,
    YOLO26,
};
