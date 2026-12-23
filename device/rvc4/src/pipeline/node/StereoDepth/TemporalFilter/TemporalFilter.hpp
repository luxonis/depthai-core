#pragma once
#include <cstdint>

#include <cstdint>
#include <cstdlib>
#include <vector>
#include <array>
#include <cmath>
#include "TemporalFilterParams.h"

namespace dai
{

    template<typename T>
    class TemporalFilter
    {
    public:
        TemporalFilter();
        ~TemporalFilter();
        int Init(size_t frameSize, float alpha, int delta, int persistenceMode);

        void process(uint8_t* currentFrame, size_t frameHeight, size_t frameWidth);

    private:
        uint8_t persistenceMode = 255; //default value: "invalid"
        uint8_t currFrameIdx = 0;

        ::TemporalFilterParams params = {};

        std::vector<uint8_t> accumulatorFrame;  // Hold the last frame received for the current profile
        std::vector<uint8_t> historyFrame;      // represents the history over the last 8 frames, 1 bit per frame

        bool measureTime = false;

    };

}
