#include "depthai/utility/matrixOps.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include <cstring>
    #include <opencv2/calib3d.hpp>
    #include <opencv2/imgproc.hpp>
    #include <sstream>

    #include "depthai/utility/RectificationAlpha.hpp"
#endif

namespace dai {
namespace matrix {

std::vector<float> matVecMul(const std::vector<std::vector<float>>& matrix, const std::vector<float>& vec) {
    if(matrix.empty()) {
        throw std::runtime_error("Matrix should not be empty");
    }
    if(vec.empty()) {
        throw std::runtime_error("Vector should not be empty");
    }

    std::vector<float> res(matrix.size(), 0.0f);
    for(size_t i = 0; i < matrix.size(); ++i) {
        if(matrix[i].size() != vec.size()) {
            throw std::runtime_error("All matrix rows dimensions need to match the vector size.");
        }
        for(size_t j = 0; j < vec.size(); ++j) {
            res[i] += matrix[i][j] * vec[j];
        }
    }
    return res;
}

std::array<float, 3> matVecMul(const std::array<std::array<float, 3>, 3>& matrix, const std::array<float, 3>& vec) {
    std::array<float, 3> res = {0.0f, 0.0f, 0.0f};
    for(size_t i = 0; i < 3; ++i) {
        for(size_t j = 0; j < 3; ++j) {
            res[i] += matrix[i][j] * vec[j];
        }
    }
    return res;
}

std::array<float, 4> matVecMul(const std::array<std::array<float, 4>, 4>& matrix, const std::array<float, 4>& vec) {
    std::array<float, 4> res = {0.0f, 0.0f, 0.0f, 0.0f};
    for(size_t i = 0; i < 4; ++i) {
        for(size_t j = 0; j < 4; ++j) {
            res[i] += matrix[i][j] * vec[j];
        }
    }
    return res;
}

bool mateq(const std::vector<std::vector<float>>& A, const std::vector<std::vector<float>>& B, float epsilon) {
    if(A.size() != B.size()) return false;
    if(A.empty()) return true;

    size_t columns = A[0].size();
    for(size_t i = 0; i < A.size(); ++i) {
        if(A[i].size() != columns || B[i].size() != columns) return false;
        for(size_t j = 0; j < columns; ++j) {
            if(std::abs(A[i][j] - B[i][j]) > epsilon) return false;
        }
    }
    return true;
}

bool mateq(const std::array<std::array<float, 3>, 3>& A, const std::array<std::array<float, 3>, 3>& B, float epsilon) {
    for(size_t i = 0; i < 3; ++i) {
        for(size_t j = 0; j < 3; ++j) {
            if(std::abs(A[i][j] - B[i][j]) > epsilon) return false;
        }
    }
    return true;
}

std::array<std::array<float, 3>, 3> matMul(const std::array<std::array<float, 3>, 3>& A, const std::array<std::array<float, 3>, 3>& B) {
    std::array<std::array<float, 3>, 3> res = {{{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}};

    for(size_t i = 0; i < 3; ++i) {
        for(size_t j = 0; j < 3; ++j) {
            for(size_t k = 0; k < 3; ++k) {
                res[i][j] += A[i][k] * B[k][j];
            }
        }
    }

    return res;
}

std::array<std::array<float, 4>, 4> matMul(const std::array<std::array<float, 4>, 4>& A, const std::array<std::array<float, 4>, 4>& B) {
    std::array<std::array<float, 4>, 4> res = {{{0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}}};

    for(size_t i = 0; i < 4; ++i) {
        for(size_t j = 0; j < 4; ++j) {
            for(size_t k = 0; k < 4; ++k) {
                res[i][j] += A[i][k] * B[k][j];
            }
        }
    }

    return res;
}

std::vector<std::vector<float>> matMul(const std::vector<std::vector<float>>& A, const std::vector<std::vector<float>>& B) {
    if(A.empty()) {
        throw std::runtime_error("First matrix should not be empty");
    }
    if(B.empty()) {
        throw std::runtime_error("Second matrix should not be empty");
    }

    size_t n = A.size();
    size_t m = A[0].size();
    size_t q = B[0].size();
    std::vector<std::vector<float>> res(n, std::vector<float>(q, 0.0f));

    for(size_t i = 0; i < n; ++i) {
        for(size_t j = 0; j < q; ++j) {
            if(A[i].size() != m) {
                throw std::runtime_error("All rows of the matrix A need to have the same number of columns.");
            }
            if(A[i].size() != B.size()) {
                throw std::runtime_error("Number of columns of A need to match number of rows of B for multiplication.");
            }
            for(size_t k = 0; k < m; ++k) {
                if(B[k].size() != q) {
                    throw std::runtime_error("All rows of the matrix B need to have the same number of columns.");
                }
                res[i][j] += A[i][k] * B[k][j];
            }
        }
    }

    return res;
}

bool isValidIntrinsicsMatrix(const std::vector<std::vector<float>>& intrinsics) {
    if(intrinsics.size() != 3 || intrinsics[0].size() != 3 || intrinsics[1].size() != 3 || intrinsics[2].size() != 3) {
        return false;
    }

    for(const auto& row : intrinsics) {
        if(!std::all_of(row.begin(), row.end(), [](float value) { return std::isfinite(value); })) {
            return false;
        }
    }

    return intrinsics[0][0] > 0.0f && intrinsics[1][1] > 0.0f && intrinsics[1][0] == 0.0f && intrinsics[2][0] == 0.0f && intrinsics[2][1] == 0.0f
           && intrinsics[2][2] == 1.0f;
}

void validateRotationMatrix3x3(const std::vector<std::vector<float>>& rotationMatrix) {
    constexpr float rotationTolerance = 1e-3f;

    if(rotationMatrix.size() != 3) {
        throw std::runtime_error("Rotation Matrix size should always be 3x3 ");
    }
    for(const auto& row : rotationMatrix) {
        if(row.size() != 3) {
            throw std::runtime_error("Rotation Matrix size should always be 3x3 ");
        }
    }

    for(const auto& row : rotationMatrix) {
        for(const auto value : row) {
            if(!std::isfinite(value)) {
                throw std::runtime_error("Rotation Matrix values should be finite.");
            }
        }
    }

    for(size_t row = 0; row < 3; ++row) {
        for(size_t column = 0; column < 3; ++column) {
            float dot = 0.0f;
            for(size_t index = 0; index < 3; ++index) {
                dot += rotationMatrix[index][row] * rotationMatrix[index][column];
            }
            const float expected = row == column ? 1.0f : 0.0f;
            if(std::abs(dot - expected) > rotationTolerance) {
                throw std::runtime_error("Rotation Matrix must be orthonormal.");
            }
        }
    }

    const float determinant = rotationMatrix[0][0] * (rotationMatrix[1][1] * rotationMatrix[2][2] - rotationMatrix[1][2] * rotationMatrix[2][1])
                              - rotationMatrix[0][1] * (rotationMatrix[1][0] * rotationMatrix[2][2] - rotationMatrix[1][2] * rotationMatrix[2][0])
                              + rotationMatrix[0][2] * (rotationMatrix[1][0] * rotationMatrix[2][1] - rotationMatrix[1][1] * rotationMatrix[2][0]);
    if(std::abs(determinant - 1.0f) > rotationTolerance) {
        throw std::runtime_error("Rotation Matrix determinant should be 1.");
    }
}

static void getCofactor(std::vector<std::vector<float>>& A, std::vector<std::vector<float>>& temp, size_t p, size_t q, size_t n) {
    size_t i = 0, j = 0;

    for(size_t row = 0; row < n; ++row) {
        for(size_t col = 0; col < n; ++col) {
            if(row != p && col != q) {
                temp[i][j++] = A[row][col];

                if(j == n - 1) {
                    j = 0;
                    ++i;
                }
            }
        }
    }
}

static float determinant(std::vector<std::vector<float>>& A, size_t n) {
    float D = 0;  // Initialize result

    if(n == 1) return A[0][0];

    std::vector<std::vector<float>> temp(n, std::vector<float>(n, 0));  // To store cofactors
    int sign = 1;                                                       // To store sign multiplier

    for(size_t f = 0; f < n; ++f) {
        getCofactor(A, temp, 0, f, n);
        D += sign * A[0][f] * determinant(temp, n - 1);

        sign = -sign;
    }

    return D;
}

static void adjoint(std::vector<std::vector<float>>& A, std::vector<std::vector<float>>& adj) {
    if(A.size() == 1) {
        adj[0][0] = 1;
        return;
    }

    int sign = 1;
    std::vector<std::vector<float>> temp(A.size(), std::vector<float>(A.size(), 0));

    for(size_t i = 0; i < A.size(); ++i) {
        for(size_t j = 0; j < A.size(); ++j) {
            getCofactor(A, temp, i, j, A.size());

            sign = ((i + j) % 2 == 0) ? 1 : -1;

            adj[j][i] = (sign) * (determinant(temp, A.size() - 1));
        }
    }
}

bool matInv(std::vector<std::vector<float>>& A, std::vector<std::vector<float>>& inverse) {
    if(A[0].size() != A.size()) {
        throw std::runtime_error("Not a Square Matrix ");
    }

    float det = determinant(A, A.size());
    if(det == 0) {
        return false;
    }

    std::vector<std::vector<float>> adj(A.size(), std::vector<float>(A.size(), 0));
    adjoint(A, adj);

    std::vector<float> temp;
    for(size_t i = 0; i < A.size(); ++i) {
        for(size_t j = 0; j < A.size(); ++j) {
            temp.push_back(adj[i][j] / det);
        }
        inverse.push_back(temp);
        temp.clear();
    }

    return true;
}

std::vector<std::vector<float>> createRotationMatrix(float theta) {
    float radian = theta * static_cast<float>(M_PI) / 180.0f;  // convert degree to radian
    std::vector<std::vector<float>> rotationMatrix = {{std::cos(radian), -std::sin(radian), 0}, {std::sin(radian), std::cos(radian), 0}, {0, 0, 1}};
    return rotationMatrix;
}

std::vector<std::vector<float>> createScalingMatrix(float scaleX, float scaleY) {
    std::vector<std::vector<float>> scalingMatrix = {{scaleX, 0, 0}, {0, scaleY, 0}, {0, 0, 1}};
    return scalingMatrix;
}

std::vector<std::vector<float>> createTranslationMatrix(float dx, float dy) {
    std::vector<std::vector<float>> translationMatrix = {{1, 0, dx}, {0, 1, dy}, {0, 0, 1}};
    return translationMatrix;
}

std::array<std::array<float, 4>, 4> createTransformationMatrixInternal(const std::array<std::array<float, 3>, 3>& rotation,
                                                                       const std::array<float, 3>& translation) {
    std::array<std::array<float, 4>, 4> transformationMatrix = {{{0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 1}}};

    for(size_t i = 0; i < 3; ++i) {
        for(size_t j = 0; j < 3; ++j) {
            transformationMatrix[i][j] = rotation[i][j];
        }
    }

    transformationMatrix[0][3] = translation[0];
    transformationMatrix[1][3] = translation[1];
    transformationMatrix[2][3] = translation[2];
    return transformationMatrix;
}

std::array<std::array<float, 4>, 4> createTransformationMatrix(const std::vector<std::vector<float>>& rotation, const dai::Point3f& translation) {
    if(rotation.size() != 3 || rotation[0].size() != 3 || rotation[1].size() != 3 || rotation[2].size() != 3) {
        throw std::invalid_argument("Expected a 3x3 rotation matrix.");
    }
    std::array<std::array<float, 3>, 3> rotationArray;
    for(size_t i = 0; i < 3; ++i) {
        for(size_t j = 0; j < 3; ++j) {
            rotationArray[i][j] = rotation[i][j];
        }
    }
    return createTransformationMatrixInternal(rotationArray, {translation.x, translation.y, translation.z});
}

std::array<std::array<float, 4>, 4> createTransformationMatrix(const std::array<std::array<float, 3>, 3>& rotation, const dai::Point3f& translation) {
    return createTransformationMatrixInternal(rotation, {translation.x, translation.y, translation.z});
}

std::array<std::array<float, 4>, 4> rebaseTransformation(const std::array<std::array<float, 4>, 4>& sourceToLocalOrigin,
                                                         const std::array<std::array<float, 4>, 4>& localOriginToTarget) {
    return matMul(localOriginToTarget, sourceToLocalOrigin);
}

dai::Point3f transformPoint3f(const std::array<std::array<float, 4>, 4>& matrix, const dai::Point3f& point) {
    auto res = matVecMul(matrix, std::array<float, 4>{point.x, point.y, point.z, 1.0f});
    auto dehomogenized = dehomogenizePoint4(res);
    return {dehomogenized[0], dehomogenized[1], dehomogenized[2]};
}

bool isFinitePoint3f(const dai::Point3f& point) {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

std::array<float, 4> dehomogenizePoint4(const std::array<float, 4>& point) {
    if(std::abs(point[3]) < 1e-6f) {
        throw std::runtime_error("Cannot dehomogenize point with w close to zero.");
    }
    return {point[0] / point[3], point[1] / point[3], point[2] / point[3], 1.0f};
}

std::array<float, 3> dehomogenizePoint3(const std::array<float, 3>& point) {
    if(std::abs(point[2]) < 1e-6f) {
        throw std::runtime_error("Cannot dehomogenize point with z close to zero.");
    }
    return {point[0] / point[2], point[1] / point[2], 1.0f};
}

void printMatrix(std::vector<std::vector<float>>& matrix) {
    for(size_t i = 0; i < matrix.size(); ++i) {
        for(size_t j = 0; j < matrix[0].size(); ++j) {
            std::cout << matrix[i][j] << " ";
        }
        std::cout << std::endl;
    }
}

std::vector<float> rotationMatrixToVector(const std::vector<std::vector<float>>& R) {
    return matrixToVector(R);
}

std::vector<float> matrixToVector(const std::vector<std::vector<float>>& R) {
    if(R.size() != 3 || R[0].size() != 3 || R[1].size() != 3 || R[2].size() != 3) {
        throw std::invalid_argument("Expected a 3x3 rotation matrix.");
    }

    Eigen::Matrix3d rotation;
    for(size_t row = 0; row < 3; ++row) {
        for(size_t col = 0; col < 3; ++col) {
            rotation(row, col) = R[row][col];
        }
    }
    const Eigen::AngleAxisd angleAxis(rotation);  // Stable near 0 and pi; acos(trace) loses small rotations with float input
    const Eigen::Vector3d rotationVector = angleAxis.angle() * angleAxis.axis();
    return {static_cast<float>(rotationVector.x()), static_cast<float>(rotationVector.y()), static_cast<float>(rotationVector.z())};
}
std::vector<std::vector<float>> matrix3x3ToVectorMatrix(const std::array<std::array<float, 3>, 3>& R) {
    std::vector<std::vector<float>> vectorR;
    for(size_t i = 0; i < 3; ++i) {
        std::vector<float> row;
        for(size_t j = 0; j < 3; ++j) {
            row.push_back(R[i][j]);
        }
        vectorR.push_back(row);
    }
    return vectorR;
}

std::array<std::array<float, 3>, 3> vectorMatrixToMatrix3x3(const std::vector<std::vector<float>>& R) {
    std::array<std::array<float, 3>, 3> matrix{};
    if(R.size() == 0) {
        return matrix;
    }
    if(R.size() != 3 || R[0].size() != 3 || R[1].size() != 3 || R[2].size() != 3) {
        throw std::invalid_argument("Expected a 3x3 vector matrix to convert to 3x3 matrix.");
    }
    for(size_t i = 0; i < 3; ++i) {
        for(size_t j = 0; j < 3; ++j) {
            matrix[i][j] = R[i][j];
        }
    }

    return matrix;
}

std::vector<float> matrix3x3ToVector(const std::array<std::array<float, 3>, 3>& R) {
    std::vector<std::vector<float>> vectorR = matrix3x3ToVectorMatrix(R);
    return matrixToVector(vectorR);
}

std::array<std::array<float, 3>, 3> getRotationMatrixFromProjection4x4(const std::array<std::array<float, 4>, 4>& projection) {
    std::array<std::array<float, 3>, 3> rotationMatrix = {{{projection[0][0], projection[0][1], projection[0][2]},
                                                           {projection[1][0], projection[1][1], projection[1][2]},
                                                           {projection[2][0], projection[2][1], projection[2][2]}}};
    return rotationMatrix;
}

std::vector<std::vector<float>> rvecToRotationMatrix(const double rvec[3]) {
    double theta = std::sqrt(rvec[0] * rvec[0] + rvec[1] * rvec[1] + rvec[2] * rvec[2]);

    std::vector<std::vector<float>> R(3, std::vector<float>(3, 0.0f));

    if(theta < 1e-10) {
        R[0][0] = R[1][1] = R[2][2] = 1.0f;
        return R;
    }

    double ux = rvec[0] / theta;
    double uy = rvec[1] / theta;
    double uz = rvec[2] / theta;

    double c = std::cos(theta);
    double s = std::sin(theta);
    double one_minus_c = 1.0 - c;

    R[0][0] = c + ux * ux * one_minus_c;
    R[0][1] = ux * uy * one_minus_c - uz * s;
    R[0][2] = ux * uz * one_minus_c + uy * s;

    R[1][0] = uy * ux * one_minus_c + uz * s;
    R[1][1] = c + uy * uy * one_minus_c;
    R[1][2] = uy * uz * one_minus_c - ux * s;

    R[2][0] = uz * ux * one_minus_c - uy * s;
    R[2][1] = uz * uy * one_minus_c + ux * s;
    R[2][2] = c + uz * uz * one_minus_c;

    return R;
}

std::vector<std::vector<float>> extractRotationMatrix(const std::vector<std::vector<float>>& transform) {
    if(transform.size() < 3) {
        throw std::invalid_argument("Expected at least 3 rows in transform matrix.");
    }
    std::vector<std::vector<float>> rotation(3, std::vector<float>(3, 0.0f));
    for(int row = 0; row < 3; ++row) {
        if(transform[row].size() < 3) {
            throw std::invalid_argument("Expected at least 3 columns in transform matrix.");
        }
        for(int col = 0; col < 3; ++col) {
            rotation[row][col] = transform[row][col];
        }
    }
    return rotation;
}

std::vector<float> extractTranslationVector(const std::vector<std::vector<float>>& transform) {
    if(transform.size() < 3) {
        throw std::invalid_argument("Expected at least 3 rows in transform matrix.");
    }
    std::vector<float> translation(3, 0.0f);
    for(int row = 0; row < 3; ++row) {
        if(transform[row].size() < 4) {
            throw std::invalid_argument("Expected at least 4 columns in transform matrix.");
        }
        translation[row] = transform[row][3];
    }
    return translation;
}

std::pair<std::vector<std::vector<float>>, std::vector<float>> invertSe3(const std::vector<std::vector<float>>& rotation,
                                                                         const std::vector<float>& translation) {
    if(rotation.size() != 3 || translation.size() != 3) {
        throw std::invalid_argument("Expected a 3x3 rotation matrix and 3x1 translation vector.");
    }
    for(const auto& row : rotation) {
        if(row.size() != 3) {
            throw std::invalid_argument("Expected a 3x3 rotation matrix and 3x1 translation vector.");
        }
    }

    std::vector<std::vector<float>> invertedRotation = {
        {rotation[0][0], rotation[1][0], rotation[2][0]},
        {rotation[0][1], rotation[1][1], rotation[2][1]},
        {rotation[0][2], rotation[1][2], rotation[2][2]},
    };
    std::vector<float> invertedTranslation(3, 0.0f);
    for(int row = 0; row < 3; ++row) {
        for(int col = 0; col < 3; ++col) {
            invertedTranslation[row] -= invertedRotation[row][col] * translation[col];
        }
    }

    return {invertedRotation, invertedTranslation};
}

std::array<std::array<float, 2>, 2> getMatrixInverse(const std::array<std::array<float, 2>, 2>& matrix) {
    auto det = matrix[0][0] * matrix[1][1] - matrix[0][1] * matrix[1][0];
    if(det == 0) {
        throw std::runtime_error("Determinant is zero");
    }
    return {{{matrix[1][1] / det, -matrix[0][1] / det}, {-matrix[1][0] / det, matrix[0][0] / det}}};
}

std::array<std::array<float, 3>, 3> getMatrixInverse(const std::array<std::array<float, 3>, 3>& matrix_float) {
    std::array<std::array<double, 3>, 3> matrix;
    for(int i = 0; i < 3; ++i)
        for(int j = 0; j < 3; ++j) matrix[i][j] = static_cast<double>(matrix_float[i][j]);

    std::array<std::array<float, 3>, 3> inv;
    double det = matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1])
                 - matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0])
                 + matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0]);

    if(det == 0) {
        throw std::runtime_error("Matrix is singular and cannot be inverted.");
    }

    std::array<std::array<double, 3>, 3> adj;

    adj[0][0] = (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1]);
    adj[0][1] = -(matrix[0][1] * matrix[2][2] - matrix[0][2] * matrix[2][1]);
    adj[0][2] = (matrix[0][1] * matrix[1][2] - matrix[0][2] * matrix[1][1]);

    adj[1][0] = -(matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0]);
    adj[1][1] = (matrix[0][0] * matrix[2][2] - matrix[0][2] * matrix[2][0]);
    adj[1][2] = -(matrix[0][0] * matrix[1][2] - matrix[0][2] * matrix[1][0]);

    adj[2][0] = (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0]);
    adj[2][1] = -(matrix[0][0] * matrix[2][1] - matrix[0][1] * matrix[2][0]);
    adj[2][2] = (matrix[0][0] * matrix[1][1] - matrix[0][1] * matrix[1][0]);

    double invDet = 1.0 / det;

    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) {
            inv[i][j] = static_cast<float>(adj[i][j] * invDet);
        }
    }

    return inv;
}

std::array<std::array<float, 3>, 3> getHomographyMatrix(const std::array<dai::Point2f, 4>& srcPoints, const std::array<dai::Point2f, 4>& dstPoints) {
    Eigen::Matrix<double, 8, 8> A = Eigen::Matrix<double, 8, 8>::Zero();
    Eigen::Matrix<double, 8, 1> b = Eigen::Matrix<double, 8, 1>::Zero();

    for(int i = 0; i < 4; ++i) {
        const double x = srcPoints[i].x;
        const double y = srcPoints[i].y;
        const double u = dstPoints[i].x;
        const double v = dstPoints[i].y;

        A(2 * i, 0) = x;
        A(2 * i, 1) = y;
        A(2 * i, 2) = 1.0;
        A(2 * i, 6) = -u * x;
        A(2 * i, 7) = -u * y;
        b(2 * i) = u;

        A(2 * i + 1, 3) = x;
        A(2 * i + 1, 4) = y;
        A(2 * i + 1, 5) = 1.0;
        A(2 * i + 1, 6) = -v * x;
        A(2 * i + 1, 7) = -v * y;
        b(2 * i + 1) = v;
    }

    Eigen::FullPivLU<Eigen::Matrix<double, 8, 8>> lu(A);
    if(!lu.isInvertible() || lu.rank() != 8) {
        throw std::runtime_error("Cannot compute homography matrix from the provided point pairs.");
    }

    const Eigen::Matrix<double, 8, 1> solution = lu.solve(b);
    if(!solution.allFinite()) {
        throw std::runtime_error("Cannot compute homography matrix from the provided point pairs.");
    }

    const double residual = (A * solution - b).norm();
    const double scale = std::max({1.0, A.norm() * solution.norm(), b.norm()});
    const double relativeResidual = residual / scale;
    if(relativeResidual > 1e-10) {
        throw std::runtime_error("Cannot compute homography matrix from the provided point pairs.");
    }

    const Eigen::Matrix<double, 3, 3> homography =
        (Eigen::Matrix<double, 3, 3>() << solution(0), solution(1), solution(2), solution(3), solution(4), solution(5), solution(6), solution(7), 1.0)
            .finished();

    if(!homography.allFinite()) {
        throw std::runtime_error("Computed homography contains non-finite values; cannot construct float result.");
    }

    std::array<std::array<float, 3>, 3> result{};
    for(size_t row = 0; row < 3; ++row) {
        for(size_t col = 0; col < 3; ++col) {
            result[row][col] = static_cast<float>(homography(row, col));
        }
    }

    return result;
}

void invertSe3Matrix4x4InPlace(std::vector<std::vector<float>>& mat) {
    if(mat.size() != 4) {
        throw std::invalid_argument("Expected a 4x4 matrix.");
    }
    for(const auto& row : mat) {
        if(row.size() != 4) {
            throw std::invalid_argument("Expected a 4x4 matrix.");
        }
    }

    const float r00 = mat[0][0], r01 = mat[0][1], r02 = mat[0][2];
    const float r10 = mat[1][0], r11 = mat[1][1], r12 = mat[1][2];
    const float r20 = mat[2][0], r21 = mat[2][1], r22 = mat[2][2];

    const float tx = mat[0][3], ty = mat[1][3], tz = mat[2][3];

    mat[0][3] = -(r00 * tx + r10 * ty + r20 * tz);
    mat[1][3] = -(r01 * tx + r11 * ty + r21 * tz);
    mat[2][3] = -(r02 * tx + r12 * ty + r22 * tz);

    mat[0][0] = r00;
    mat[0][1] = r10;
    mat[0][2] = r20;
    mat[1][0] = r01;
    mat[1][1] = r11;
    mat[1][2] = r21;
    mat[2][0] = r02;
    mat[2][1] = r12;
    mat[2][2] = r22;

    mat[3][0] = 0.0f;
    mat[3][1] = 0.0f;
    mat[3][2] = 0.0f;
    mat[3][3] = 1.0f;
}

std::array<std::array<float, 4>, 4> invertSe3Matrix4x4(const std::array<std::array<float, 4>, 4>& matrix) {
    std::array<std::array<float, 4>, 4> inv = {{{0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}}};

    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) {
            inv[i][j] = matrix[j][i];
        }
    }

    for(int i = 0; i < 3; ++i) {
        float newTrans = 0.0f;
        for(int j = 0; j < 3; ++j) {
            newTrans -= inv[i][j] * matrix[j][3];
        }
        inv[i][3] = newTrans;
    }

    inv[3][3] = 1.0f;
    return inv;
}

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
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

void initUndistortRectifyMap(cv::InputArray cameraMatrix,
                             cv::InputArray distortion,
                             cv::InputArray rotation,
                             cv::InputArray newCameraMatrix,
                             cv::Size size,
                             int mapType,
                             cv::Mat& map1,
                             cv::Mat& map2) {
    cv::initUndistortRectifyMap(cameraMatrix, distortion, rotation, newCameraMatrix, size, mapType, map1, map2);
    if(distortion.empty()) return;

    std::array<double, 14> coefficients{};
    distortion.getMat().reshape(1, 1).convertTo(cv::Mat(1, static_cast<int>(distortion.total()), CV_64F, coefficients.data()), CV_64F);
    const double limit = impl::radialDistortionLimit(coefficients);

    cv::Matx33d camera, newCamera, rectification = cv::Matx33d::eye();
    cameraMatrix.getMat().convertTo(camera, CV_64F);
    newCameraMatrix.getMat().colRange(0, 3).convertTo(newCamera, CV_64F);  // cv::stereoRectify gives 3x4 projections
    if(!rotation.empty()) rotation.getMat().convertTo(rectification, CV_64F);
    const cv::Matx33d pixelToRay = (newCamera * rectification).inv();
    const auto isInsideLimit = [&](double col, double row) {
        const cv::Vec3d ray = pixelToRay * cv::Vec3d(col, row, 1);
        return ray[2] > 0 && std::hypot(ray[0], ray[1]) <= limit * ray[2];
    };
    const double right = size.width - 1, bottom = size.height - 1;
    if(isInsideLimit(0, 0) && isInsideLimit(right, 0) && isInsideLimit(0, bottom) && isInsideLimit(right, bottom)) return;

    const cv::Point2d principalPoint(camera(0, 2), camera(1, 2));
    std::vector<int> cols;
    std::vector<cv::Point3d> raysAtLimit;
    std::vector<double> scales;
    std::vector<cv::Point2d> points;
    cv::Mat source, source1, source2;
    for(int row = 0; row < size.height; ++row) {
        cols.clear();
        raysAtLimit.clear();
        scales.clear();
        for(int col = 0; col < size.width; ++col) {
            const cv::Vec3d ray = pixelToRay * cv::Vec3d(col, row, 1);
            const double depth = std::max(ray[2], 1e-3);  // A ray beside or behind the camera is a very wide one, not a mirrored one
            const double x = ray[0] / depth, y = ray[1] / depth;
            const double scale = std::sqrt(x * x + y * y) / limit;
            if(scale > 1) {
                cols.push_back(col);
                raysAtLimit.emplace_back(x / scale, y / scale, 1);
                scales.push_back(scale);
            }
        }
        if(cols.empty()) continue;

        cv::projectPoints(raysAtLimit, cv::Vec3d(), cv::Vec3d(), cameraMatrix, distortion, points);
        for(size_t i = 0; i < points.size(); ++i) points[i] = principalPoint + (points[i] - principalPoint) * scales[i];
        cv::Mat(points).convertTo(source, CV_32F);
        cv::convertMaps(source, cv::noArray(), source1, source2, mapType);
        for(size_t i = 0; i < cols.size(); ++i) {
            std::memcpy(map1.ptr(row, cols[i]), source1.ptr(static_cast<int>(i)), map1.elemSize());
            if(!map2.empty()) std::memcpy(map2.ptr(row, cols[i]), source2.ptr(static_cast<int>(i)), map2.elemSize());
        }
    }
}

std::string matToString(const cv::Mat& mat) {
    std::ostringstream oss;
    oss << mat;
    return oss.str();
}

#endif

std::vector<std::vector<float>> toVecMatrix4x4(const std::array<std::array<float, 4>, 4>& m) {
    std::vector<std::vector<float>> result(4, std::vector<float>(4));
    for(int i = 0; i < 4; ++i)
        for(int j = 0; j < 4; ++j) result[i][j] = m[i][j];
    return result;
}

bool isIdentity4x4(const std::vector<std::vector<float>>& m, float epsilon) {
    for(int i = 0; i < 4; ++i)
        for(int j = 0; j < 4; ++j)
            if(std::abs(m[i][j] - (i == j ? 1.0f : 0.0f)) > epsilon) return false;
    return true;
}

}  // namespace matrix
}  // namespace dai
