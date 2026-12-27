
#include "VppImpl.hpp"

#include <tbb/global_control.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <random>
#include <set>
#include <thread>

namespace dai {
namespace gate {

uint8_t VppImpl::getRandomGrayValue() {
    thread_local uint32_t state = 0x12345678u ^ static_cast<uint32_t>(std::hash<std::thread::id>{}(std::this_thread::get_id()));
    state = state * 1664525u + 1013904223u;
    return static_cast<uint8_t>((state >> 16) & 0xFF);
}

void VppImpl::randomColorPatch(NonuniformPatch& patch) {
    for(int y = 0; y < patch.colors.rows; ++y) {
        uint8_t* colorsRow = patch.colors.ptr<uint8_t>(y);
        for(int x = 0; x < patch.colors.cols; ++x) {
            colorsRow[x] = getRandomGrayValue();
        }
    }
}

uint8_t VppImpl::getPatchColor(const cv::Mat& img, const UniformPatch& patch, VppConfig::PatchColoringType coloringType) {
    uint8_t color;
    switch(coloringType) {
        case VppConfig::RANDOM: {
            color = getRandomGrayValue();
            break;
        }

        case VppConfig::MAXDIST: {
            int startX = std::max(0, patch.startX);
            int startY = std::max(0, patch.startY);
            int endX = std::min(static_cast<int>(img.cols), patch.startX + static_cast<int>(patch.width));
            int endY = std::min(static_cast<int>(img.rows), patch.startY + static_cast<int>(patch.height));
            if(endY < 0 || endX < 0) {
                return 0;
            }
            color = findFarthestColor(img, startX, startY, endX, endY);
            break;
        }

        default: {
            color = 0;
            break;
        }
    }

    return color;
}

bool VppImpl::markOccupied(cv::Mat& occupancyMask, int startX, int startY, int width, int height, float dispDiff) {
    if(dispDiff > 0.0f) width += 1;

    int endX = std::min(startX + width, occupancyMask.cols);
    int endY = std::min(startY + height, occupancyMask.rows);
    startX = std::max(startX, 0);
    startY = std::max(startY, 0);

    if(endX <= 0 || endY <= 0 || startX >= occupancyMask.cols || startY >= occupancyMask.rows) return true;

    if(endX <= startX || endY <= startY) return true;
    for(int y = startY; y < endY; ++y) {
        const uint8_t* row = occupancyMask.ptr<uint8_t>(y);
        if(std::any_of(row + startX, row + endX, [](uint8_t value) { return value != 0; })) return true;
    }
    for(int y = startY; y < endY; ++y) {
        uint8_t* row = occupancyMask.ptr<uint8_t>(y);
        std::fill(row + startX, row + endX, uint8_t{255});
    }
    return false;
}

uint8_t VppImpl::findFarthestColor(const cv::Mat& img, int startX, int startY, int endX, int endY) {
    uint16_t bins[256] = {};  // Manual histogram: faster than calcHist on small ROIs
    uint16_t maxCount = 0;
    uint8_t dominant = 0;
    for(int y = startY; y < endY; ++y) {
        const uint8_t* row = img.ptr<uint8_t>(y);
        for(int x = startX; x < endX; ++x) {
            const uint8_t value = row[x];
            const uint16_t count = ++bins[value];
            if(count > maxCount || (count == maxCount && value < dominant)) {
                maxCount = count;
                dominant = value;
            }
        }
    }
    return dominant < 128 ? 255 : 0;
}

cv::Mat VppImpl::getDisparityMask(const cv::Mat& disparity, const cv::Mat& img, const cv::Mat& confidence) {
    if(!parameters.injectionParameters.useInjection) {
        if(allValidMask.size() != disparity.size()) {
            allValidMask.create(disparity.size(), CV_8UC1);
            allValidMask.setTo(255);
        }
        return allValidMask;
    }
    cv::Mat combinedMask = getLowTextureMask(img, disparity.size());
    if(!confidence.empty()) {
        cv::Mat highConfidenceMask;
        cv::compare(confidence, parameters.injectionParameters.confidenceThreshold, highConfidenceMask, cv::CMP_GT);
        cv::bitwise_and(combinedMask, highConfidenceMask, combinedMask);
    }

    if(parameters.injectionParameters.useMorphology) {
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, {3, 3});

        cv::morphologyEx(combinedMask, combinedMask, cv::MORPH_CLOSE, kernel, cv::Point(-1, -1), parameters.injectionParameters.morphologyIterations);
        cv::morphologyEx(
            combinedMask, combinedMask, cv::MORPH_OPEN, kernel, cv::Point(-1, -1), std::max(1, parameters.injectionParameters.morphologyIterations / 2));
    }

    return combinedMask;
}

cv::Mat VppImpl::getLowTextureMask(const cv::Mat& img, const cv::Size& size) {  // Sobel magnitude, only at the pixels a nearest resize to size keeps
    cv::Mat derivative, smoothing;
    cv::getDerivKernels(derivative, smoothing, 1, 0, parameters.injectionParameters.kernelSize);
    const int radius = std::max(derivative.rows, smoothing.rows) / 2;
    const double stepX = 1.0 / (static_cast<double>(size.width) / img.cols);
    const double stepY = 1.0 / (static_cast<double>(size.height) / img.rows);

    std::vector<float> columns(img.cols + 2 * radius);
    std::vector<float> gradientX(img.cols), gradientY(img.cols);
    const auto filterRow = [&](const cv::Mat& columnKernel, const cv::Mat& rowKernel, int y, std::vector<float>& out) {
        std::fill(columns.begin(), columns.end(), 0.0f);
        std::fill(out.begin(), out.end(), 0.0f);
        float* column = columns.data() + radius;
        for(int k = 0; k < columnKernel.rows; ++k) {
            const uint8_t* row = img.ptr<uint8_t>(cv::borderInterpolate(y + k - columnKernel.rows / 2, img.rows, cv::BORDER_REFLECT_101));
            const float weight = columnKernel.at<float>(k);
            for(int x = 0; x < img.cols; ++x) column[x] += weight * row[x];
        }
        for(int x = 1; x <= radius; ++x) {
            column[-x] = column[cv::borderInterpolate(-x, img.cols, cv::BORDER_REFLECT_101)];
            column[img.cols - 1 + x] = column[cv::borderInterpolate(img.cols - 1 + x, img.cols, cv::BORDER_REFLECT_101)];
        }
        for(int k = 0; k < rowKernel.rows; ++k) {
            const float* source = column + k - rowKernel.rows / 2;
            const float weight = rowKernel.at<float>(k);
            for(int x = 0; x < img.cols; ++x) out[x] += weight * source[x];
        }
    };

    cv::Mat mask(size, CV_8UC1);
    for(int y = 0; y < size.height; ++y) {
        const int imgY = std::min(cvFloor(y * stepY), img.rows - 1);
        filterRow(smoothing, derivative, imgY, gradientX);
        filterRow(derivative, smoothing, imgY, gradientY);
        uint8_t* maskRow = mask.ptr<uint8_t>(y);
        for(int x = 0; x < size.width; ++x) {
            const int imgX = std::min(cvFloor(x * stepX), img.cols - 1);
            const float energy = std::sqrt(gradientX[imgX] * gradientX[imgX] + gradientY[imgX] * gradientY[imgX]);
            maskRow[x] = energy > parameters.injectionParameters.textureThreshold ? 0 : 255;
        }
    }
    return mask;
}

void VppImpl::drawPatch(cv::Mat& img, const UniformPatch& patch) {
    int startXnonzero = std::max(patch.startX, 0);
    int endX = std::min(patch.startX + patch.width, img.cols);
    int width = endX - startXnonzero;

    if(width <= 0) return;

    const auto scale = static_cast<float>(1.0 - parameters.blending);
    const float offset = parameters.blending * patch.color;
    for(int y = patch.startY; y < patch.startY + patch.height; ++y) {
        uint8_t* row = img.ptr<uint8_t>(y);
        for(int x = startXnonzero; x < endX; ++x) row[x] = cv::saturate_cast<uint8_t>(row[x] * scale + offset);
    }
}

void VppImpl::drawPatch(cv::Mat& img, const UniformPatch& patch, float subpixelShift) {
    CV_Assert(img.type() == CV_8UC1);
    CV_Assert(subpixelShift >= 0.f && subpixelShift <= 1.f);

    const int imgRows = img.rows;
    const int imgCols = img.cols;
    const int patchRows = patch.height;
    const int patchCols = patch.width;
    const float blendWeightA = parameters.blending;
    const float blendWeightB = (1. - parameters.blending);
    const float subpixelWeightA = subpixelShift;
    const float subpixelWeightB = (1. - subpixelShift);

    for(int y = 0; y < patch.height; ++y) {
        const int iy = patch.startY + y;
        if(iy < 0 || iy >= imgRows) continue;

        uint8_t* imgRow = img.ptr<uint8_t>(iy);
        int ix = patch.startX;
        if((ix >= 0 && ix < imgCols)) {
            uint8_t& imgPixel = imgRow[ix];
            float patchColor = subpixelWeightA * imgPixel + subpixelWeightB * static_cast<float>(patch.color);
            imgPixel = static_cast<uint8_t>(std::round(patchColor * blendWeightA + blendWeightB * static_cast<float>(imgPixel)));
        }

        for(int x = 1; x < patchCols; ++x) {
            ix = patch.startX + x;
            if(ix < 0 || ix > imgCols - 1) continue;
            uint8_t& imgPixel = imgRow[ix];
            imgRow[ix] = static_cast<uint8_t>(std::round(static_cast<float>(patch.color) * blendWeightA + blendWeightB * static_cast<float>(imgPixel)));
        }
        ix = patch.startX + patchCols;
        if((ix >= 0 && ix < imgCols)) {
            uint8_t& imgPixel = imgRow[ix];
            float patchColor = subpixelWeightA * static_cast<float>(patch.color) + subpixelWeightB * imgPixel;
            imgPixel = static_cast<uint8_t>(std::round(patchColor * blendWeightA + blendWeightB * static_cast<float>(imgPixel)));
        }
    }
}

void VppImpl::drawPatch(cv::Mat& img, const NonuniformPatch& patch, float subpixelShift) {
    CV_Assert(img.type() == CV_8UC1);
    CV_Assert(subpixelShift >= 0.f && subpixelShift < 1.f);

    const int imgRows = img.rows;
    const int imgCols = img.cols;
    const int patchRows = patch.colors.rows;
    const int patchCols = patch.colors.cols;
    const float blendWeightA = parameters.blending;
    const float blendWeightB = (1. - parameters.blending);
    const float subpixelWeightA = subpixelShift;
    const float subpixelWeightB = (1. - subpixelShift);

    for(int y = 0; y < patchRows; ++y) {
        const int iy = patch.startY + y;
        if(iy < 0 || iy >= imgRows) continue;

        uint8_t* imgRow = img.ptr<uint8_t>(iy);
        const uint8_t* patchRow = patch.colors.ptr<uint8_t>(y);
        int ix = patch.startX;
        if((ix >= 0 && ix < imgCols)) {
            uint8_t& imgPixel = imgRow[ix];
            float patchColor = subpixelWeightA * imgPixel + subpixelWeightB * static_cast<float>(patchRow[0]);
            imgPixel = static_cast<uint8_t>(std::round(patchColor * blendWeightA + blendWeightB * static_cast<float>(imgPixel)));
        }

        for(int x = 1; x < patchCols; ++x) {
            ix = patch.startX + x;
            if(ix < 0 || ix > imgCols - 1) continue;
            uint8_t& imgPixel = imgRow[ix];
            float patchColor = subpixelWeightA * static_cast<float>(patchRow[x - 1]) + subpixelWeightB * static_cast<float>(patchRow[x]);
            imgRow[ix] = static_cast<uint8_t>(std::round(static_cast<float>(patchColor) * blendWeightA + blendWeightB * static_cast<float>(imgPixel)));
        }
        ix = patch.startX + patchCols;
        if((ix >= 0 && ix < imgCols)) {
            uint8_t& imgPixel = imgRow[ix];
            float patchColor = subpixelWeightA * static_cast<float>(patchRow[patchCols - 1]) + subpixelWeightB * imgPixel;
            imgPixel = static_cast<uint8_t>(std::round(patchColor * blendWeightA + blendWeightB * static_cast<float>(imgPixel)));
        }
    }
}

void VppImpl::drawPatch(cv::Mat& img, const NonuniformPatch& patch) {
    CV_Assert(img.type() == CV_8UC1);
    CV_Assert(patch.colors.type() == CV_8UC1);
    CV_Assert(patch.colors.rows > 0 && patch.colors.cols > 0);

    const int imgRows = img.rows;
    const int imgCols = img.cols;
    const int patchRows = patch.colors.rows;
    const int patchCols = patch.colors.cols;

    const float blendWeightA = parameters.blending;
    const float blendWeightB = (1.0f - parameters.blending);

    for(int y = 0; y < patchRows; ++y) {
        const int iy = patch.startY + y;
        if(iy < 0 || iy >= imgRows) continue;

        uint8_t* imgRow = img.ptr<uint8_t>(iy);
        const uint8_t* patchRow = patch.colors.ptr<uint8_t>(y);

        for(int x = 0; x < patchCols; ++x) {
            const int ix = patch.startX + x;
            if(ix < 0 || ix >= imgCols) continue;

            imgRow[ix] = static_cast<uint8_t>(std::round(patchRow[x] * blendWeightA + imgRow[ix] * blendWeightB));
        }
    }
}

bool VppImpl::markSinglePixelOccupied(uint8_t* occupied, int width, int startX, float subpixelShift) {  // Same footprint as markOccupied, incl. clip at x = -1
    const int first = std::max(0, startX);
    const int end = std::min(width, startX + (subpixelShift > 0.0f ? 2 : 1));
    if(end <= first) return true;
    if(occupied[first] || (end - first == 2 && occupied[first + 1])) return true;
    occupied[first] = 255;
    if(end - first == 2) occupied[first + 1] = 255;
    return false;
}

void VppImpl::drawSinglePixel(uint8_t& left, uint8_t* right, int width, int startX, float subpixelShift, uint8_t color) {
    const float blendWeightA = parameters.blending;  // Same operation order and rounding as the nonuniform drawPatch overloads
    const float blendWeightB = 1.0f - parameters.blending;
    left = static_cast<uint8_t>(std::round(color * blendWeightA + left * blendWeightB));
    if(startX >= 0 && startX < width) {
        auto& pixel = right[startX];
        const float patchColor = subpixelShift * pixel + (1.0f - subpixelShift) * static_cast<float>(color);
        pixel = static_cast<uint8_t>(std::round(patchColor * blendWeightA + blendWeightB * static_cast<float>(pixel)));
    }
    const int endX = startX + 1;
    if(endX >= 0 && endX < width) {
        auto& pixel = right[endX];
        const float patchColor = subpixelShift * static_cast<float>(color) + (1.0f - subpixelShift) * pixel;
        pixel = static_cast<uint8_t>(std::round(patchColor * blendWeightA + blendWeightB * static_cast<float>(pixel)));
    }
}

void VppImpl::processSinglePixel(cv::Mat& imgLeft, cv::Mat& imgRight, const cv::Mat& disparity, const cv::Mat& mask) {
    cv::Mat usedRight = cv::Mat::zeros(imgRight.size(), CV_8UC1);
    cv::parallel_for_(cv::Range(0, disparity.rows), [&](const cv::Range& range) {
        for(int y = range.start; y < range.end; ++y) {
            auto* leftRow = imgLeft.ptr<uint8_t>(y);
            auto* rightRow = imgRight.ptr<uint8_t>(y);
            auto* occupied = usedRight.ptr<uint8_t>(y);
            const auto* dispRow = disparity.ptr<float>(y);
            const auto* maskRow = mask.ptr<uint8_t>(y);
            for(int x = 0; x < disparity.cols; ++x) {
                const float disp = dispRow[x];
                if(disp <= 0.0f || maskRow[x] == 0) continue;
                const int rounded = std::ceil(disp);
                const float subpixelShift = static_cast<float>(rounded) - disp;
                const int rightX = x - rounded;
                if(markSinglePixelOccupied(occupied, imgRight.cols, rightX, subpixelShift)) continue;
                drawSinglePixel(leftRow[x], rightRow, imgRight.cols, rightX, subpixelShift, getRandomGrayValue());
            }
        }
    });
}

void VppImpl::process(cv::Mat& imgLeft, cv::Mat& imgRight, const cv::Mat& disparity, const cv::Mat& confidence) {
    if(imgLeft.empty() || imgRight.empty() || disparity.empty()) {
        throw std::runtime_error("VPP node: Error: One or more input matrices are empty.\n");
    }

    CV_Assert(imgLeft.channels() == 1);
    CV_Assert(imgRight.channels() == 1);
    CV_Assert(disparity.channels() == 1);
    if(!confidence.empty()) {
        CV_Assert(confidence.channels() == 1);
    }

    CV_Assert(disparity.type() == CV_32F);
    if(!confidence.empty()) {
        CV_Assert(confidence.type() == CV_32F);
    }
    CV_Assert(imgLeft.type() == CV_8UC1);
    CV_Assert(imgRight.type() == CV_8UC1);
    const float ratioX = static_cast<float>(imgLeft.cols) / disparity.cols;
    const float ratioY = static_cast<float>(imgLeft.rows) / disparity.rows;

    const uint8_t patchSizeX = std::min(parameters.maxPatchSize, uint8_t(ratioX));
    const uint8_t patchSizeY = std::min(parameters.maxPatchSize, uint8_t(ratioY));

    const float blending = parameters.blending;
    const auto mask = getDisparityMask(disparity, imgLeft, confidence);

    tbb::global_control c(tbb::global_control::max_allowed_parallelism, parameters.maxNumThreads);
    if(disparity.size() == imgLeft.size() && imgLeft.size() == imgRight.size() && parameters.maxPatchSize > 0 && !parameters.uniformPatch) {
        processSinglePixel(imgLeft, imgRight, disparity, mask);  // Full-res nonuniform priors give 1x1 patches: no ROI, same mask and scan order
        return;
    }

    cv::Mat usedRight = cv::Mat::zeros(imgRight.size(), CV_8UC1);
    cv::parallel_for_(cv::Range(0, disparity.rows), [&](const cv::Range& range) {
        UniformPatch uniformPatch;
        std::vector<NonuniformPatch> patches;
        patches.reserve(parameters.maxPatchSize * parameters.maxPatchSize);
        for(int j = 1; j <= parameters.maxPatchSize; ++j) {
            for(int i = 1; i <= parameters.maxPatchSize; ++i) {
                NonuniformPatch patch;
                patch.colors = cv::Mat(j, i, CV_8UC1);
                patches.push_back(patch);
            }
        }
        for(int y = range.start; y < range.end; ++y) {
            const float* dispRow = disparity.ptr<float>(y);
            const uint8_t* maskRow = mask.ptr<uint8_t>(y);
            const int startDisparityPixelY = std::ceil(y * ratioY);
            const int endDisparityPixelY = int((y + 1) * ratioY);
            for(int x = 0; x < disparity.cols; ++x) {
                const float disp = dispRow[x];
                if(disp <= 0.0f || maskRow[x] == 0) {
                    continue;
                }
                const int dispRounded = std::ceil(disp * ratioX);
                const float dispDiff = static_cast<float>(dispRounded) - disp * ratioX;

                const int startDisparityPixelX = std::ceil(x * ratioX);
                const int endDisparityPixelX = int((x + 1) * ratioX);

                const int dispartyPixelWidthX = endDisparityPixelX - startDisparityPixelX;
                const int dispartyPixelWidthY = endDisparityPixelY - startDisparityPixelY;

                const int patchWidthX = std::min(int(patchSizeX), dispartyPixelWidthX);
                const int patchWidthY = std::min(int(patchSizeY), dispartyPixelWidthY);

                const int startX = startDisparityPixelX + (dispartyPixelWidthX - patchWidthX) / 2;
                const int startY = startDisparityPixelY + (dispartyPixelWidthY - patchWidthY) / 2;

                if(startX - dispRounded + patchWidthX < 0 || patchWidthX <= 0 || patchWidthY <= 0) {
                    continue;
                }
                if(markOccupied(usedRight, startX - dispRounded, startY, patchWidthX, patchWidthY, dispDiff)) {
                    continue;
                }
                if(parameters.uniformPatch) {
                    uniformPatch.width = patchWidthX;
                    uniformPatch.height = patchWidthY;
                    uniformPatch.startY = startY;
                    uniformPatch.startX = startX;
                    uniformPatch.color = getPatchColor(imgLeft, uniformPatch, parameters.patchColoringType);

                    drawPatch(imgLeft, uniformPatch);

                    uniformPatch.startX = startX - dispRounded;
                    drawPatch(imgRight, uniformPatch, dispDiff);

                } else {
                    auto& patch = patches[(patchWidthY - 1) * (parameters.maxPatchSize) + (patchWidthX - 1)];

                    patch.startY = startY;
                    patch.startX = startX;
                    randomColorPatch(patch);

                    drawPatch(imgLeft, patch);

                    patch.startX = startX - dispRounded;
                    drawPatch(imgRight, patch, dispDiff);
                }
            }
        }
    });
}

}  // namespace gate
}  // namespace dai
