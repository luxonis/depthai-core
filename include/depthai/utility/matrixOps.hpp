#pragma once
#include "depthai/common/Point2f.hpp"
#include "depthai/common/Point3f.hpp"
#include "depthai/config/config.hpp"
#define _USE_MATH_DEFINES

#include <array>
#include <cmath>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include <opencv2/core.hpp>
#endif
namespace dai {
namespace matrix {

constexpr float MATRIX_EQ_EPSILON = 1e-6f;

std::array<std::array<float, 3>, 3> matMul(const std::array<std::array<float, 3>, 3>& A, const std::array<std::array<float, 3>, 3>& B);
std::vector<std::vector<float>> matMul(const std::vector<std::vector<float>>& A, const std::vector<std::vector<float>>& B);
std::array<std::array<float, 4>, 4> matMul(const std::array<std::array<float, 4>, 4>& A, const std::array<std::array<float, 4>, 4>& B);

std::vector<float> matVecMul(const std::vector<std::vector<float>>& matrix, const std::vector<float>& vec);
std::array<float, 3> matVecMul(const std::array<std::array<float, 3>, 3>& matrix, const std::array<float, 3>& vec);

bool mateq(const std::vector<std::vector<float>>& A, const std::vector<std::vector<float>>& B, float epsilon = MATRIX_EQ_EPSILON);
bool mateq(const std::array<std::array<float, 3>, 3>& A, const std::array<std::array<float, 3>, 3>& B, float epsilon = MATRIX_EQ_EPSILON);

bool matInv(std::vector<std::vector<float>>& A, std::vector<std::vector<float>>& inverse);

std::array<std::array<float, 2>, 2> getMatrixInverse(const std::array<std::array<float, 2>, 2>& matrix);
std::array<std::array<float, 3>, 3> getMatrixInverse(const std::array<std::array<float, 3>, 3>& matrix);
std::array<std::array<float, 3>, 3> getHomographyMatrix(const std::array<dai::Point2f, 4>& srcPoints, const std::array<dai::Point2f, 4>& dstPoints);

std::vector<std::vector<float>> createRotationMatrix(float theta);
std::vector<std::vector<float>> createScalingMatrix(float scaleX, float scaleY);
std::vector<std::vector<float>> createTranslationMatrix(float dx, float dy);
std::array<std::array<float, 4>, 4> createTransformationMatrix(const std::vector<std::vector<float>>& rotation, const dai::Point3f& translation);
std::array<std::array<float, 4>, 4> createTransformationMatrix(const std::array<std::array<float, 3>, 3>& rotation, const dai::Point3f& translation);
/**
 * Re-express a source -> local-origin pose in a new target frame.
 *
 * Both inputs are 4x4 homogeneous transforms in the same length unit. The result is
 * source -> target = localOriginToTarget * sourceToLocalOrigin, the composition used by
 * ImgTransformation::rebaseExtrinsics and the device-side multi-device rebasers.
 */
std::array<std::array<float, 4>, 4> rebaseTransformation(const std::array<std::array<float, 4>, 4>& sourceToLocalOrigin,
                                                         const std::array<std::array<float, 4>, 4>& localOriginToTarget);
dai::Point3f transformPoint3f(const std::array<std::array<float, 4>, 4>& matrix, const dai::Point3f& point);
/** True when every component of the point is finite (no NaN or infinity). */
bool isFinitePoint3f(const dai::Point3f& point);
std::array<float, 4> dehomogenizePoint4(const std::array<float, 4>& point);
std::array<float, 3> dehomogenizePoint3(const std::array<float, 3>& point);

std::vector<float> matrixToVector(const std::vector<std::vector<float>>& R);
std::vector<float> matrix3x3ToVector(const std::array<std::array<float, 3>, 3>& R);
std::vector<float> rotationMatrixToVector(const std::vector<std::vector<float>>& R);
std::vector<std::vector<float>> matrix3x3ToVectorMatrix(const std::array<std::array<float, 3>, 3>& R);
std::array<std::array<float, 3>, 3> vectorMatrixToMatrix3x3(const std::vector<std::vector<float>>& R);
bool isValidIntrinsicsMatrix(const std::vector<std::vector<float>>& intrinsics);
/**
 * Validate that a matrix is a finite, proper 3x3 rotation matrix.
 *
 * @throws std::runtime_error when the matrix is not a valid rotation matrix.
 */
void validateRotationMatrix3x3(const std::vector<std::vector<float>>& rotationMatrix);
std::vector<std::vector<float>> extractRotationMatrix(const std::vector<std::vector<float>>& transform);
std::vector<float> extractTranslationVector(const std::vector<std::vector<float>>& transform);

std::array<std::array<float, 3>, 3> getRotationMatrixFromProjection4x4(const std::array<std::array<float, 4>, 4>& projection);

std::vector<std::vector<float>> rvecToRotationMatrix(const double rvec[3]);
std::pair<std::vector<std::vector<float>>, std::vector<float>> invertSe3(const std::vector<std::vector<float>>& rotation,
                                                                         const std::vector<float>& translation);
void invertSe3Matrix4x4InPlace(std::vector<std::vector<float>>& mat);
std::array<std::array<float, 4>, 4> invertSe3Matrix4x4(const std::array<std::array<float, 4>, 4>& matrix);

void printMatrix(std::vector<std::vector<float>>& matrix);

std::vector<std::vector<float>> toVecMatrix4x4(const std::array<std::array<float, 4>, 4>& m);
bool isIdentity4x4(const std::vector<std::vector<float>>& m, float epsilon = MATRIX_EQ_EPSILON);

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT

std::array<std::array<float, 3>, 3> cvMatToMatrix3x3(const cv::Mat& cvMat);

std::array<std::array<float, 4>, 4> cvMatToMatrix4x4(const cv::Mat& cvMat);

cv::Mat matrix3x3ToCvMat(const std::array<std::array<float, 3>, 3>& matrix);

cv::Mat matrix4x4ToCvMat(const std::array<std::array<float, 4>, 4>& matrix);

/** Copy a float vector into a new rows x cols cv::Mat of the given type. */
cv::Mat vecToCvMat(int rows, int cols, int type, const std::vector<float>& orig);

/**
 * Compute the rectification rotations R1 and R2 (CV_32FC1) with cv::stereoRectify.
 * M = intrinsics, d = distortion, R and T = rotation and translation from camera 1 to camera 2.
 */
std::pair<cv::Mat, cv::Mat> computeRectificationMatrices(
    const cv::Mat& M1, const cv::Mat& d1, const cv::Mat& M2, const cv::Mat& d2, cv::Size imageSize, const cv::Mat& R, const cv::Mat& T);

std::string matToString(const cv::Mat& mat);

/**
 * Shift each pixel of a CV_16UC1 depth image along its row by depthLut[depth] pixels.
 * A shifted pixel also fills its neighbor on the shiftPositive side. shiftPositive also sets the scan order
 * (true: right to left, false: left to right). Input pixels with depth 0 are skipped.
 */
void shiftDepthImg(const cv::Mat& input, cv::Mat& output, const std::array<int, 65536>& depthLut, bool shiftPositive);

#endif

}  // namespace matrix
}  // namespace dai
