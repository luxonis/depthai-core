#include "depthai/utility/ColorizeDepthFrame.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <tuple>
#include <vector>

#include "utility/ImgFrameView.hpp"

namespace dai {
namespace utility {

static std::pair<float, float> computeAutoDepthRange(const cv::Mat& depth32f, const cv::Mat& invalidMask) {
    std::vector<float> values;
    const int nz = cv::countNonZero(invalidMask == 0);
    if(nz > 0) {
        values.reserve(static_cast<size_t>(nz));
        for(int r = 0; r < depth32f.rows; ++r) {
            const float* d = depth32f.ptr<float>(r);
            const uchar* m = invalidMask.ptr<uchar>(r);
            for(int c = 0; c < depth32f.cols; ++c) {
                if(!m[c]) {
                    values.push_back(d[c]);
                }
            }
        }
    }

    if(values.empty()) {
        return {0.0f, 0.0f};
    }

    std::sort(values.begin(), values.end());
    auto percentile = [&](double p) -> float {
        const size_t idx = static_cast<size_t>(std::round((p / 100.0) * (values.size() - 1)));
        return values[idx];
    };

    return {percentile(3.0), percentile(95.0)};
}

template <typename T>
constexpr int NUM_VALUES = std::numeric_limits<T>::max() + 1;

constexpr float LOG_OFFSET = 1e-6f;

template <typename T>
static std::pair<float, float> computeAutoDepthRange(const cv::Mat& frame) {
    std::vector<uint32_t> counts(NUM_VALUES<T>), odd(NUM_VALUES<T>);  // Two, because equal neighbors in one would wait for each other
    for(int r = 0; r < frame.rows; ++r) {
        const T* d = frame.ptr<T>(r);
        int c = 0;
        for(; c + 2 <= frame.cols; c += 2) {
            ++counts[d[c]];
            ++odd[d[c + 1]];
        }
        if(c < frame.cols) ++counts[d[c]];
    }
    for(int i = 0; i < NUM_VALUES<T>; ++i) counts[i] += odd[i];
    const size_t valid = frame.total() - counts[0];
    if(valid == 0) return {0.0f, 0.0f};
    auto percentile = [&](double p) {
        const auto idx = static_cast<size_t>(std::round((p / 100.0) * (valid - 1)));
        size_t depth = 1;
        for(size_t seen = counts[1]; seen <= idx; seen += counts[depth]) ++depth;
        return static_cast<float>(depth);
    };
    return {percentile(3.0), percentile(95.0)};
}

const std::array<uint32_t, 256>& detail::packedColormap(cv::ColormapTypes colormap) {
    static std::mutex mutex;
    static std::map<int, std::array<uint32_t, 256>> colormaps;  // B | G << 8 | R << 16. Kept, because OpenCV builds a colormap again on every call
    std::lock_guard<std::mutex> lock(mutex);
    auto found = colormaps.find(colormap);
    if(found == colormaps.end()) {
        cv::Mat levels(1, 256, CV_8U), colors;
        std::iota(levels.begin<uint8_t>(), levels.end<uint8_t>(), uint8_t(0));
        cv::applyColorMap(levels, colors, colormap);
        found = colormaps.emplace(colormap, std::array<uint32_t, 256>{}).first;
        for(int i = 0; i < 256; ++i) {
            const auto& color = colors.at<cv::Vec3b>(0, i);
            found->second[i] = color[0] | color[1] << 8 | color[2] << 16;
        }
    }
    return found->second;
}

static const cv::Mat& logDepths() {
    static const cv::Mat logs = [] {
        cv::Mat depths(1, NUM_VALUES<uint16_t>, CV_32F);
        std::iota(depths.begin<float>(), depths.end<float>(), 0.0f);
        depths += LOG_OFFSET;
        cv::log(depths, depths);
        return depths;
    }();
    return logs;
}

template <typename T>
static cv::Mat colorizeByTable(const cv::Mat& frame, float minDepth, float maxDepth, cv::ColormapTypes colormap, bool useLog) {
    if(maxDepth <= minDepth) {
        std::tie(minDepth, maxDepth) = computeAutoDepthRange<T>(frame);
        if(maxDepth <= minDepth) return cv::Mat::zeros(frame.size(), CV_8UC3);
    }
    const int lastDepth = static_cast<int>(std::max(0.0f, std::min(65535.0f, std::ceil(maxDepth))));
    const int used = std::min(NUM_VALUES<T>, lastDepth + 2);  // All deeper values have the color of the last one
    cv::Mat scaled;
    if(useLog) {
        const float logMinDepth = std::log(minDepth + LOG_OFFSET), logMaxDepth = std::log(maxDepth + LOG_OFFSET);
        if(logMaxDepth <= logMinDepth) return cv::Mat::zeros(frame.size(), CV_8UC3);
        scaled = (logDepths().colRange(0, used) - logMinDepth) * (255.0f / (logMaxDepth - logMinDepth));
    } else {
        cv::Mat depths(1, used, CV_32F);
        std::iota(depths.begin<float>(), depths.end<float>(), 0.0f);
        scaled = (depths - minDepth) * (255.0f / (maxDepth - minDepth));
    }
    cv::Mat levels;
    scaled.convertTo(levels, CV_8U);
    const auto& colormapColors = detail::packedColormap(colormap);
    const std::unique_ptr<uint32_t[]> colors(new uint32_t[NUM_VALUES<T>]);
    colors[0] = 0;  // No depth is black
    for(int i = 1; i < used; ++i) colors[i] = colormapColors[levels.at<uint8_t>(0, i)];
    std::fill(colors.get() + used, colors.get() + NUM_VALUES<T>, colors[used - 1]);

    cv::Mat colored(frame.size(), CV_8UC3);
    for(int r = 0; r < frame.rows; ++r) {
        const T* d = frame.ptr<T>(r);
        uint8_t* out = colored.ptr(r);
        int c = 0;
        for(; c + 8 <= frame.cols; c += 8) {  // 8 pixels in three 8-byte writes (little endian)
            const uint64_t p0 = colors[d[c]], p1 = colors[d[c + 1]], p2 = colors[d[c + 2]], p3 = colors[d[c + 3]];
            const uint64_t p4 = colors[d[c + 4]], p5 = colors[d[c + 5]], p6 = colors[d[c + 6]], p7 = colors[d[c + 7]];
            const uint64_t first = p0 | p1 << 24 | p2 << 48, second = p2 >> 16 | p3 << 8 | p4 << 32 | p5 << 56, third = p5 >> 8 | p6 << 16 | p7 << 40;
            std::memcpy(out + 3 * c, &first, 8);
            std::memcpy(out + 3 * c + 8, &second, 8);
            std::memcpy(out + 3 * c + 16, &third, 8);
        }
        for(; c < frame.cols; ++c) std::memcpy(out + 3 * c, &colors[d[c]], 3);
    }
    return colored;
}

cv::Mat colorizeDepthFrame(const cv::Mat& frame, float minDepth, float maxDepth, cv::ColormapTypes colormap, bool useLog) {
    if(frame.empty() || frame.channels() != 1) {
        return cv::Mat::zeros(frame.size(), CV_8UC3);
    }

    try {
        if(frame.depth() == CV_16U && frame.total() >= NUM_VALUES<uint16_t>)  // The table costs more than it saves on smaller frames
            return colorizeByTable<uint16_t>(frame, minDepth, maxDepth, colormap, useLog);
        if(frame.depth() == CV_8U && frame.total() >= NUM_VALUES<uint8_t>) return colorizeByTable<uint8_t>(frame, minDepth, maxDepth, colormap, useLog);

        cv::Mat depth32f;
        frame.convertTo(depth32f, CV_32F);

        cv::Mat invalidMask = depth32f <= 0.0f;
        cv::Mat finiteMask;
        cv::inRange(depth32f, -std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), finiteMask);
        invalidMask |= finiteMask == 0;

        if(maxDepth <= minDepth) {
            const auto range = computeAutoDepthRange(depth32f, invalidMask);
            minDepth = range.first;
            maxDepth = range.second;
            if(maxDepth <= minDepth) {
                return cv::Mat::zeros(frame.size(), CV_8UC3);
            }
        }

        cv::Mat scaled;
        if(useLog) {
            const float logMinDepth = std::log(minDepth + LOG_OFFSET);
            const float logMaxDepth = std::log(maxDepth + LOG_OFFSET);

            if(logMaxDepth <= logMinDepth) {
                return cv::Mat::zeros(frame.size(), CV_8UC3);
            }

            cv::Mat logDepth = depth32f + LOG_OFFSET;
            cv::log(logDepth, logDepth);

            logDepth.setTo(logMinDepth, invalidMask);

            scaled = (logDepth - logMinDepth) * (255.0f / (logMaxDepth - logMinDepth));
        } else {
            scaled = (depth32f - minDepth) * (255.0f / (maxDepth - minDepth));
        }

        cv::Mat depth8U;
        scaled.convertTo(depth8U, CV_8U);

        cv::Mat colored;
        cv::applyColorMap(depth8U, colored, colormap);

        colored.setTo(cv::Scalar::all(0), invalidMask);

        return colored;
    } catch(const cv::Exception&) {
        return cv::Mat::zeros(frame.size(), CV_8UC3);
    }
}

ImgFrame colorizeDepthFrame(const ImgFrame& frame, float minDepth, float maxDepth, cv::ColormapTypes colormap, bool useLog) {
    try {
        const cv::Mat src = getCvFrameView(frame);
        cv::Mat colored = colorizeDepthFrame(src, minDepth, maxDepth, colormap, useLog);

        ImgFrame output;
        output.setMetadata(frame);
        output.setCvFrame(colored, ImgFrame::Type::BGR888i);
        return output;
    } catch(const std::exception&) {
        ImgFrame output;
        if(frame.getWidth() > 0 && frame.getHeight() > 0) {
            output.setSize(frame.getWidth(), frame.getHeight());
            output.setType(ImgFrame::Type::BGR888i);
            std::vector<uint8_t> zeros(static_cast<size_t>(frame.getWidth()) * frame.getHeight() * 3, 0);
            output.setData(std::move(zeros));
        }
        return output;
    }
}

}  // namespace utility
}  // namespace dai
