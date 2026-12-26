#include "depthai/utility/ColorizeDepthFrame.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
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

template <typename T>
static std::pair<float, float> computeAutoDepthRange(const cv::Mat& frame) {
    std::vector<size_t> counts(NUM_VALUES<T>);
    for(int r = 0; r < frame.rows; ++r) {
        const T* d = frame.ptr<T>(r);
        for(int c = 0; c < frame.cols; ++c) ++counts[d[c]];
    }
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

template <typename T>
static cv::Mat colorizeByTable(const cv::Mat& frame, float minDepth, float maxDepth, cv::ColormapTypes colormap, bool useLog) {
    if(maxDepth <= minDepth) {
        std::tie(minDepth, maxDepth) = computeAutoDepthRange<T>(frame);
        if(maxDepth <= minDepth) return cv::Mat::zeros(frame.size(), CV_8UC3);
    }
    cv::Mat depths(1, NUM_VALUES<T>, CV_32F);  // Every possible depth, colored once
    std::iota(depths.begin<float>(), depths.end<float>(), 0.0f);
    const cv::Mat table = colorizeDepthFrame(depths, minDepth, maxDepth, colormap, useLog);
    const auto* colors = table.ptr<cv::Vec3b>();

    cv::Mat colored(frame.size(), CV_8UC3);
    for(int r = 0; r < frame.rows; ++r) {
        const T* d = frame.ptr<T>(r);
        auto* out = colored.ptr<cv::Vec3b>(r);
        for(int c = 0; c < frame.cols; ++c) out[c] = colors[d[c]];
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
            constexpr float EPS = 1e-6f;
            const float logMinDepth = std::log(minDepth + EPS);
            const float logMaxDepth = std::log(maxDepth + EPS);

            if(logMaxDepth <= logMinDepth) {
                return cv::Mat::zeros(frame.size(), CV_8UC3);
            }

            cv::Mat logDepth = depth32f + EPS;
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
