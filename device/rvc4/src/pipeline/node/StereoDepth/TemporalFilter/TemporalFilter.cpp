#include "TemporalFilter.hpp"

#include <algorithm>
#include <cstdint>
#include <type_traits>

#include "imgproc/Depth.hpp"

namespace dai {

namespace {

template <typename T>
constexpr imgproc::Elem elemOf() {
    return std::is_same<T, float>::value ? imgproc::Elem::F32 : std::is_same<T, uint16_t>::value ? imgproc::Elem::U16 : imgproc::Elem::U8;
}

}  // namespace

template<typename T>
TemporalFilter<T>::TemporalFilter() {}

template<typename T>
int TemporalFilter<T>::Init(size_t frameSize, float alpha, int delta, int _persistenceMode) {
    bool resetBuffers = false;
    if(accumulatorFrame.size() < frameSize) accumulatorFrame.assign(frameSize, 0);
    if(historyFrame.size() < frameSize) historyFrame.assign(frameSize, 0);

    if(this->persistenceMode != _persistenceMode) {
        this->persistenceMode = _persistenceMode;
        resetBuffers = true;
    }
    if(alpha != params.alpha) {
        params.alpha = alpha;
        resetBuffers = true;
    }
    if(delta != params.delta) {
        params.delta = delta;
        resetBuffers = true;
    }

    if(resetBuffers) {
        currFrameIdx = 0;
        std::fill(accumulatorFrame.begin(), accumulatorFrame.end(), uint8_t{0});
        std::fill(historyFrame.begin(), historyFrame.end(), uint8_t{0});
    }

    return 0;
}

template <typename T>
TemporalFilter<T>::~TemporalFilter() {}

template<typename T>
void TemporalFilter<T>::process(uint8_t* currentFrame, size_t frameHeight, size_t frameWidth) {
    const int width = static_cast<int>(frameWidth), height = static_cast<int>(frameHeight);
    const std::size_t pixels = frameWidth * frameHeight;
    constexpr auto elem = elemOf<T>();
    if(pixels > 0) {
        imgproc::temporalFilter(
            imgproc::ImageView::wrap(currentFrame, pixels * sizeof(T), width, height, std::int64_t{width} * sizeof(T), elem, 1),
            imgproc::ImageView::wrap(accumulatorFrame.data(), accumulatorFrame.size(), width, height, std::int64_t{width} * sizeof(T), elem, 1),
            imgproc::ImageView::wrap(historyFrame.data(), historyFrame.size(), width, height, width, imgproc::Elem::U8, 1),
            params.alpha,
            params.delta,
            persistenceMode,
            currFrameIdx);
    }

    currFrameIdx = (currFrameIdx + 1) % 8;  // at end of cycle
}

template class TemporalFilter<uint16_t>;
template class TemporalFilter<float>;

}  // namespace dai
