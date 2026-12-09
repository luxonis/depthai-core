#include <cstddef>
#include <cstdint>

static constexpr int kStatsVersion = 1;

extern "C" {

int dai2dai_stats_version() {
    return kStatsVersion;
}

void dai2dai_frame_stats(const uint8_t* data, size_t size, double* mean, uint32_t* histogram16) {
    uint64_t sum = 0;
    for(int i = 0; i < 16; ++i) {
        histogram16[i] = 0;
    }
    for(size_t i = 0; i < size; ++i) {
        sum += data[i];
        ++histogram16[data[i] >> 4];
    }
    *mean = size ? static_cast<double>(sum) / static_cast<double>(size) : 0.0;
}
}
