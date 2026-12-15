#include "depthai/utility/matrixOps.hpp"

#include <opencv2/calib3d.hpp>
#include <sstream>
#include <stdexcept>

namespace dai::matrix {

std::array<std::array<float, 3>, 3> cvMatToMatrix3x3(const cv::Mat& cvMat) {
    if(cvMat.rows != 3 || cvMat.cols != 3) {
        throw std::invalid_argument("Expected a 3x3 cv::Mat to convert to 3x3 matrix.");
    }
    std::array<std::array<float, 3>, 3> matrix;
    for(size_t i = 0; i < 3; ++i) {
        for(size_t j = 0; j < 3; ++j) {
            matrix[i][j] = cvMat.at<float>(i, j);
        }
    }
    return matrix;
}

std::array<std::array<float, 4>, 4> cvMatToMatrix4x4(const cv::Mat& cvMat) {
    if(cvMat.rows != 4 || cvMat.cols != 4) {
        throw std::invalid_argument("Expected a 4x4 cv::Mat to convert to 4x4 matrix.");
    }
    std::array<std::array<float, 4>, 4> matrix;
    for(size_t i = 0; i < 4; ++i) {
        for(size_t j = 0; j < 4; ++j) {
            matrix[i][j] = cvMat.at<float>(i, j);
        }
    }
    return matrix;
}

cv::Mat matrix3x3ToCvMat(const std::array<std::array<float, 3>, 3>& matrix) {
    cv::Mat cvMat(3, 3, CV_32F);
    for(size_t i = 0; i < 3; ++i) {
        for(size_t j = 0; j < 3; ++j) {
            cvMat.at<float>(i, j) = matrix[i][j];
        }
    }
    return cvMat;
}

cv::Mat matrix4x4ToCvMat(const std::array<std::array<float, 4>, 4>& matrix) {
    cv::Mat cvMat(4, 4, CV_32F);
    for(size_t i = 0; i < 4; ++i) {
        for(size_t j = 0; j < 4; ++j) {
            cvMat.at<float>(i, j) = matrix[i][j];
        }
    }
    return cvMat;
}

cv::Mat vecToCvMat(const std::vector<float>& v) {
    return cv::Mat(1, static_cast<int>(v.size()), CV_32FC1, const_cast<float*>(v.data())).clone();
}

std::pair<cv::Mat, cv::Mat> computeRectificationMatrices(
    const cv::Mat& M1, const cv::Mat& d1, const cv::Mat& M2, const cv::Mat& d2, cv::Size imageSize, const cv::Mat& R, const cv::Mat& T) {
    cv::Mat m1, m2, dist1, dist2, r, t;
    M1.convertTo(m1, CV_64FC1);
    M2.convertTo(m2, CV_64FC1);
    d1.convertTo(dist1, CV_64FC1);
    d2.convertTo(dist2, CV_64FC1);
    R.convertTo(r, CV_64FC1);
    T.convertTo(t, CV_64FC1);
    t = t.t();

    cv::Mat r1, r2, p1, p2, q;
    cv::stereoRectify(m1, dist1, m2, dist2, imageSize, r, t, r1, r2, p1, p2, q);  // todo expose alpha param to user for increased fov, maybe flags?

    cv::Mat R1, R2;
    r1.convertTo(R1, CV_32FC1);
    r2.convertTo(R2, CV_32FC1);
    return {R1, R2};
}

std::string matToString(const cv::Mat& mat) {
    std::ostringstream oss;
    oss << mat;
    return oss.str();
}

}  // namespace dai::matrix
