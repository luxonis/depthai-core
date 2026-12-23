#pragma once
#include <cstdint>


struct TemporalFilterParams {
    float alpha = 0.4f; // The normalized weight of the current pixel
    uint8_t delta = 20; // A threshold when a filter is invoked
};
