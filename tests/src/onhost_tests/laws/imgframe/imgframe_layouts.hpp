#pragma once
#include "../../../helpers/law_test.hpp"

namespace {

using Type = dai::ImgFrame::Type;
using Bytes = std::vector<uint8_t>;

struct Plane {
    int halfBytesPerPixel, rowsPerPlaneRow;
};
struct Layout {
    Type type;
    int losslessCvType;
    std::vector<Plane> planes;
    bool gray() const {
        return CV_MAT_CN(losslessCvType) == 1;
    }
    bool yuv() const {
        return type == Type::YUV420p || type == Type::NV12 || type == Type::NV21 || type == Type::YUV422i;
    }
};
const std::vector<Layout>& layouts() {
    static const std::vector<Layout> all = {
        {Type::BGR888i, CV_8UC3, {{6, 1}}},
        {Type::RGB888i, CV_8UC3, {{6, 1}}},
        {Type::RGB161616, CV_16UC3, {{12, 1}}},
        {Type::BGRF16F16F16i, CV_16FC3, {{12, 1}}},
        {Type::RGBF16F16F16i, CV_16FC3, {{12, 1}}},
        {Type::BGR888p, CV_8UC3, {{2, 1}, {2, 1}, {2, 1}}},
        {Type::RGB888p, CV_8UC3, {{2, 1}, {2, 1}, {2, 1}}},
        {Type::BGRF16F16F16p, CV_16FC3, {{4, 1}, {4, 1}, {4, 1}}},
        {Type::RGBF16F16F16p, CV_16FC3, {{4, 1}, {4, 1}, {4, 1}}},
        {Type::YUV422i, CV_8UC3, {{4, 1}}},
        {Type::NV12, CV_8UC3, {{2, 1}, {2, 2}}},
        {Type::NV21, CV_8UC3, {{2, 1}, {2, 2}}},
        {Type::YUV420p, CV_8UC3, {{2, 1}, {1, 2}, {1, 2}}},
        {Type::GRAY8, CV_8UC1, {{2, 1}}},
        {Type::RAW8, CV_8UC1, {{2, 1}}},
        {Type::RAW10, CV_16UC1, {{4, 1}}},
        {Type::RAW12, CV_16UC1, {{4, 1}}},
        {Type::RAW14, CV_16UC1, {{4, 1}}},
        {Type::RAW16, CV_16UC1, {{4, 1}}},
        {Type::GRAYF16, CV_16FC1, {{4, 1}}},
        {Type::RAW32, CV_32SC1, {{8, 1}}},
    };
    return all;
}
cv::Mat noise(Rand& r, int w, int h, int cvType) {
    cv::Mat m;
    const bool eightBit = CV_MAT_DEPTH(cvType) == CV_8U, signedInt = CV_MAT_DEPTH(cvType) == CV_32S;
    randomImage(r, w, h, CV_MAKETYPE(CV_8U, CV_MAT_CN(cvType))).convertTo(m, cvType, eightBit ? 1 : 100, signedInt ? -9999 : 0);
    return m;
}
cv::Size randomSize(Rand& r, const Layout& l) {
    const int w = r.integer(1, 70), h = r.integer(1, 40);
    return l.yuv() ? cv::Size(w + w % 2, h + h % 2) : cv::Size(w, h);
}
}  // namespace
