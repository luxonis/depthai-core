#pragma once
#include <cstdint>


struct TemporalFilterParams {
    float alpha = 0.4f;
    int delta = 20;
};
