#pragma once

#include <cstddef>
#include <cstdint>
#include <opencv2/core/mat.hpp>
#include <stdexcept>
#include <string>

#include "imgproc/ImageView.hpp"

namespace dai {
namespace utility {
inline imgproc::Elem elemOfDepth(int depth) {
    switch(depth) {
        case CV_8U:
            return imgproc::Elem::U8;
        case CV_8S:
            return imgproc::Elem::S8;
        case CV_16U:
            return imgproc::Elem::U16;
        case CV_16S:
            return imgproc::Elem::S16;
        case CV_16F:
            return imgproc::Elem::F16;
        case CV_32S:
            return imgproc::Elem::S32;
        case CV_32F:
            return imgproc::Elem::F32;
        case CV_64F:
            return imgproc::Elem::F64;
        default:
            break;
    }
    throw std::runtime_error("unsupported cv::Mat depth " + std::to_string(depth));
}

inline imgproc::ConstImageView constView(const cv::Mat& mat) {
    return imgproc::ConstImageView::wrap(mat.data,
                                         static_cast<std::size_t>(mat.dataend - mat.data),
                                         mat.cols,
                                         mat.rows,
                                         static_cast<std::int64_t>(mat.step[0]),
                                         elemOfDepth(mat.depth()),
                                         mat.channels());
}

inline imgproc::ImageView mutableView(cv::Mat& mat) {
    return imgproc::ImageView::wrap(mat.data,
                                    static_cast<std::size_t>(mat.dataend - mat.data),
                                    mat.cols,
                                    mat.rows,
                                    static_cast<std::int64_t>(mat.step[0]),
                                    elemOfDepth(mat.depth()),
                                    mat.channels());
}
}  // namespace utility
}  // namespace dai
