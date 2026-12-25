#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <opencv2/core.hpp>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "depthai/utility/matrixOps.hpp"
#include "utility/DistortionRefinementUtils.hpp"

namespace dai::gate {

struct UndistortMesh {
    std::size_t width = 0;
    std::size_t height = 0;
    std::shared_ptr<const std::vector<float>> x;
    std::shared_ptr<const std::vector<float>> y;
};

inline std::size_t getUndistortMeshDimension(std::size_t dstSize) {
    constexpr std::size_t UNDISTORT_MESH_STEP = 8;
    if(dstSize < 2) {
        throw std::runtime_error("WarpGPUMesh undistortion requires output dimensions of at least 2 pixels");
    }

    const auto meshCells = (dstSize - 1 + UNDISTORT_MESH_STEP - 1) / UNDISTORT_MESH_STEP;
    return std::min(dstSize, meshCells + 1);
}

struct UndistortMeshAxis {
    std::vector<int> pixels;
    std::vector<float> weights;

    UndistortMeshAxis(std::size_t meshSize, std::size_t dstSize) : pixels(2 * meshSize), weights(meshSize) {
        for(std::size_t i = 0; i < meshSize; ++i) {
            const float position = static_cast<float>(i) * static_cast<float>(dstSize - 1) / static_cast<float>(meshSize - 1);
            const int pixel = static_cast<int>(position);
            pixels[2 * i] = pixel;
            pixels[2 * i + 1] = std::min(pixel + 1, static_cast<int>(dstSize) - 1);
            weights[i] = position - static_cast<float>(pixel);
        }
    }
};

class OpenCvUndistortModel {
    static constexpr int OPENCV_BLOCK_SIZE = 4;

    std::array<double, 14> k{};
    cv::Matx33d source;
    cv::Matx33d inverseTarget;
    cv::Matx33d tilt;

    cv::Point2f mapBlockPixel(double x, double y) const {
        const double x2 = x * x;
        const double y2 = y * y;
        const double r2 = x2 + y2;
        const double xy2 = x * y * 2.0;
        const double radial = std::fma(std::fma(std::fma(k[4], r2, k[1]), r2, k[0]), r2, 1.0) / std::fma(std::fma(std::fma(k[7], r2, k[6]), r2, k[5]), r2, 1.0);
        const double r4 = r2 * r2;
        double xd = std::fma(std::fma(2.0, x2, r2), k[3], x * radial);
        double yd = std::fma(std::fma(2.0, y2, r2), k[2], y * radial);
        xd = std::fma(k[2], xy2, xd);
        yd = std::fma(k[3], xy2, yd);
        xd = std::fma(k[8], r2, std::fma(k[9], r4, xd));
        yd = std::fma(k[10], r2, std::fma(k[11], r4, yd));
        const auto tilted = [&](int row) { return std::fma(tilt(row, 0), xd, std::fma(tilt(row, 1), yd, tilt(row, 2))); };
        const double depth = tilted(2);
        const double scale = depth == 0.0 ? 1.0 : 1.0 / depth;
        return {static_cast<float>(std::fma(source(0, 0) * scale, tilted(0), source(0, 2))),
                static_cast<float>(std::fma(source(1, 1) * scale, tilted(1), source(1, 2)))};
    }

    cv::Point2f mapTailPixel(double x, double y) const {
        const double x2 = x * x;
        const double y2 = y * y;
        const double r2 = x2 + y2;
        const double xy2 = 2 * x * y;
        const double radial = (1 + ((k[4] * r2 + k[1]) * r2 + k[0]) * r2) / (1 + ((k[7] * r2 + k[6]) * r2 + k[5]) * r2);
        const double xd = x * radial + k[2] * xy2 + k[3] * (r2 + 2 * x2) + k[8] * r2 + k[9] * r2 * r2;
        const double yd = y * radial + k[2] * (r2 + 2 * y2) + k[3] * xy2 + k[10] * r2 + k[11] * r2 * r2;
        const cv::Vec3d tilted = tilt * cv::Vec3d(xd, yd, 1);
        const double scale = tilted(2) != 0.0 ? 1.0 / tilted(2) : 1.0;
        return {static_cast<float>(source(0, 0) * scale * tilted(0) + source(0, 2)), static_cast<float>(source(1, 1) * scale * tilted(1) + source(1, 2))};
    }

   public:
    OpenCvUndistortModel(const cv::Mat& cameraMatrix, const cv::Mat& newCameraMatrix, const std::vector<float>& distCoeffs)
        : source(cv::Mat_<double>(cameraMatrix)), inverseTarget(cv::Mat_<double>(cv::Mat_<double>(newCameraMatrix).inv(cv::DECOMP_LU))) {
        const auto count = distCoeffs.size();
        if(count != 4 && count != 5 && count != 8 && count != 12 && count != 14) {
            throw std::runtime_error("WarpGPUMesh undistortion requires 4, 5, 8, 12 or 14 distortion coefficients");
        }
        std::copy(distCoeffs.begin(), distCoeffs.end(), k.begin());

        const double cosX = std::cos(k[12]), sinX = std::sin(k[12]);
        const double cosY = std::cos(k[13]), sinY = std::sin(k[13]);
        const cv::Matx33d rotationX(1, 0, 0, 0, cosX, sinX, 0, -sinX, cosX);
        const cv::Matx33d rotationY(cosY, 0, -sinY, 0, 1, 0, sinY, 0, cosY);
        const cv::Matx33d rotation = rotationY * rotationX;
        tilt = cv::Matx33d(rotation(2, 2), 0, -rotation(0, 2), 0, rotation(2, 2), -rotation(1, 2), 0, 0, 1) * rotation;
    }

    void mapRow(const std::vector<int>& dstX, int dstY, int dstWidth, float* srcX, float* srcY) const {
        const auto& inverse = inverseTarget;
        cv::Vec3d position(dstY * inverse(0, 1) + inverse(0, 2), dstY * inverse(1, 1) + inverse(1, 2), dstY * inverse(2, 1) + inverse(2, 2));
        const cv::Vec3d step(inverse(0, 0), inverse(1, 0), inverse(2, 0));
        const cv::Vec3d blockStep = step * static_cast<double>(OPENCV_BLOCK_SIZE);
        const int blocksEnd = dstWidth / OPENCV_BLOCK_SIZE * OPENCV_BLOCK_SIZE;
        int start = 0;
        for(std::size_t i = 0; i < dstX.size(); ++i) {
            const int x = dstX[i];
            for(; start + OPENCV_BLOCK_SIZE <= std::min(x, blocksEnd); start += OPENCV_BLOCK_SIZE) position += blockStep;
            for(; start >= blocksEnd && start < x; ++start) position += step;
            const cv::Vec3d pixel = position + step * static_cast<double>(x - start);
            const double scale = 1.0 / pixel(2);
            const auto mapped = x < blocksEnd ? mapBlockPixel(pixel(0) * scale, pixel(1) * scale) : mapTailPixel(pixel(0) * scale, pixel(1) * scale);
            srcX[i] = mapped.x;
            srcY[i] = mapped.y;
        }
    }
};

inline UndistortMesh buildUndistortMesh(const cv::Mat& cameraMatrix,
                                        const cv::Mat& newCameraMatrix,
                                        const std::vector<float>& distCoeffs,
                                        std::size_t dstWidth,
                                        std::size_t dstHeight,
                                        const DistortionRefinement* refinement) {
    UndistortMesh mesh;
    mesh.width = getUndistortMeshDimension(dstWidth);
    mesh.height = getUndistortMeshDimension(dstHeight);
    auto meshX = std::make_shared<std::vector<float>>();
    auto meshY = std::make_shared<std::vector<float>>();
    meshX->reserve(mesh.width * mesh.height);
    meshY->reserve(mesh.width * mesh.height);

    const OpenCvUndistortModel model(cameraMatrix, newCameraMatrix, distCoeffs);
    std::optional<utility::DistortionRefinementEvaluator> evaluator;
    if(refinement != nullptr) evaluator.emplace(*refinement, matrix::cvMatToMatrix3x3(cameraMatrix));

    const UndistortMeshAxis columns(mesh.width, dstWidth);
    const UndistortMeshAxis rows(mesh.height, dstHeight);
    std::vector<float> topX(columns.pixels.size()), topY(topX), bottomX(topX), bottomY(topX);
    for(std::size_t row = 0; row < mesh.height; ++row) {
        model.mapRow(columns.pixels, rows.pixels[2 * row], static_cast<int>(dstWidth), topX.data(), topY.data());
        model.mapRow(columns.pixels, rows.pixels[2 * row + 1], static_cast<int>(dstWidth), bottomX.data(), bottomY.data());
        const float ty = rows.weights[row];
        for(std::size_t col = 0; col < mesh.width; ++col) {
            const float tx = columns.weights[col];
            const auto interpolate = [&](const std::vector<float>& top, const std::vector<float>& bottom) {
                return top[2 * col] * (1.0f - tx) * (1.0f - ty) + top[2 * col + 1] * tx * (1.0f - ty) + bottom[2 * col] * (1.0f - tx) * ty
                       + bottom[2 * col + 1] * tx * ty;
            };
            std::array<double, 2> pixel{{interpolate(topX, bottomX), interpolate(topY, bottomY)}};
            if(evaluator) pixel = evaluator->refine(pixel);
            meshX->push_back(static_cast<float>(pixel[0]));
            meshY->push_back(static_cast<float>(pixel[1]));
        }
    }

    mesh.x = std::move(meshX);
    mesh.y = std::move(meshY);
    return mesh;
}

}  // namespace dai::gate
