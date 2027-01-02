#pragma once
#include <cstdint>


struct TemporalFilterParams {
    float alpha = 0.4f;
    uint8_t delta = 20;
};
