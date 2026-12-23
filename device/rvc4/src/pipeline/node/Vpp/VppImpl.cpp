
#include "VppImpl.hpp"

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <numeric>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>

#include "imgproc/Arith.hpp"
#include "imgproc/Convert.hpp"
#include "imgproc/Filter.hpp"
#include "imgproc/Resize.hpp"

namespace dai {
namespace gate {

namespace {

template <typename Body>
void forEachRowRange(int rows, int maxThreads, const Body& body) {
    if(maxThreads <= 1 || rows <= 1) {
        body(0, rows);
        return;
    }
    tbb::task_arena arena(maxThreads);
    arena.execute(
        [&] { tbb::parallel_for(tbb::blocked_range<int>(0, rows), [&](const tbb::blocked_range<int>& range) { body(range.begin(), range.end()); }); });
}

}  // namespace

uint8_t VppImpl::getRandomGrayValue() {
    thread_local uint32_t state = 0x12345678u ^ static_cast<uint32_t>(std::hash<std::thread::id>{}(std::this_thread::get_id()));
    state = state * 1664525u + 1013904223u;
    return static_cast<uint8_t>((state >> 16) & 0xFF);
}

void VppImpl::randomColorPatch(NonuniformPatch& patch) {
    for(int y = 0; y < patch.rows; ++y) {
        uint8_t* colorsRow = patch.colors + static_cast<size_t>(y) * patch.cols;
        for(int x = 0; x < patch.cols; ++x) {
            colorsRow[x] = getRandomGrayValue();
        }
    }
}

uint8_t VppImpl::getPatchColor(const imgproc::ConstImageView& img, const UniformPatch& patch, VppConfig::PatchColoringType coloringType, Bins& bins) {
    uint8_t color;
    switch(coloringType) {
        case VppConfig::RANDOM: {
            color = getRandomGrayValue();
            break;
        }

        case VppConfig::MAXDIST: {
            int startX = std::max(0, patch.startX);
            int startY = std::max(0, patch.startY);
            int endX = std::min(static_cast<int>(img.width()), patch.startX + static_cast<int>(patch.width));
            int endY = std::min(static_cast<int>(img.height()), patch.startY + static_cast<int>(patch.height));
            if(endY < 0 || endX < 0) {
                return 0;
            }
            if(endX <= startX || endY <= startY) {
                return 255;
            }
            const auto patchROI = img.roi({startX, startY, endX - startX, endY - startY});

            color = findFarthestColor(patchROI, bins);
            break;
        }

        default: {
            color = 0;
            break;
        }
    }

    return color;
}

bool VppImpl::markOccupied(const imgproc::ImageView& occupancyMask, int startX, int startY, int width, int height, float dispDiff) {
    if(dispDiff > 0.0f) width += 1;

    int endX = std::min(startX + width, occupancyMask.width());
    int endY = std::min(startY + height, occupancyMask.height());
    startX = std::max(startX, 0);
    startY = std::max(startY, 0);

    if(endX <= 0 || endY <= 0 || startX >= occupancyMask.width() || startY >= occupancyMask.height()) return true;

    if(endX <= startX || endY <= startY) return true;
    for(int y = startY; y < endY; ++y) {
        const auto* row = occupancyMask.row<uint8_t>(y);
        if(std::any_of(row + startX, row + endX, [](uint8_t v) { return v != 0; })) return true;
    }

    for(int y = startY; y < endY; ++y) std::fill(occupancyMask.row<uint8_t>(y) + startX, occupancyMask.row<uint8_t>(y) + endX, uint8_t{255});
    return false;
}

uint8_t VppImpl::findFarthestColor(const imgproc::ConstImageView& img, Bins& bins) {
    int best = 0;
    uint16_t bestCount = 0;
    for(int y = 0; y < img.height(); ++y) {
        const auto* row = img.row<uint8_t>(y);
        for(int x = 0; x < img.width(); ++x) {
            const uint16_t count = ++bins[row[x]];
            if(count > bestCount || (count == bestCount && row[x] < best)) {
                bestCount = count;
                best = row[x];
            }
        }
    }
    for(int y = 0; y < img.height(); ++y) {
        const auto* row = img.row<uint8_t>(y);
        for(int x = 0; x < img.width(); ++x) bins[row[x]] = 0;
    }
    return static_cast<uint8_t>(best < 128 ? 255 : 0);
}

imgproc::ConstImageView VppImpl::getDisparityMask(const imgproc::ConstImageView& disparity,
                                                  const imgproc::ConstImageView& img,
                                                  const imgproc::ConstImageView& confidence) {
    if(!parameters.injectionParameters.useInjection) {
        if(allValidMask.width() != disparity.width() || allValidMask.height() != disparity.height()) {
            allValidMask = imgproc::Image(disparity.width(), disparity.height(), imgproc::Elem::U8, 1);
            imgproc::setTo(allValidMask.view(), {255});
        }
        return allValidMask.view();
    }
    const auto energy = getEnergyMap(img);

    imgproc::ensureImage(combinedMask, disparity.width(), disparity.height(), imgproc::Elem::U8, 1);
    const bool withConfidence = !confidence.empty();
    if(withConfidence) imgproc::ensureImage(highTextureMask, disparity.width(), disparity.height(), imgproc::Elem::U8, 1);
    const auto highTexture = withConfidence ? highTextureMask.view() : combinedMask.view();
    if(energy.size() == disparity.size()) {
        imgproc::compare(energy, highTexture, imgproc::CmpOp::Le, parameters.injectionParameters.textureThreshold);
    } else {
        imgproc::ensureImage(textureMask, energy.width(), energy.height(), imgproc::Elem::U8, 1);
        imgproc::compare(energy, textureMask.view(), imgproc::CmpOp::Le, parameters.injectionParameters.textureThreshold);
        imgproc::resize(textureMask.view(), highTexture, imgproc::Interp::Nearest);
    }

    if(withConfidence) {
        imgproc::ensureImage(lowConfidenceMask, confidence.width(), confidence.height(), imgproc::Elem::U8, 1);
        imgproc::compare(confidence, lowConfidenceMask.view(), imgproc::CmpOp::Gt, parameters.injectionParameters.confidenceThreshold);
        imgproc::bitwise(highTexture, lowConfidenceMask.view(), combinedMask.view(), imgproc::BitwiseOp::And);
    } else if(energy.size() != disparity.size()) {
        throw std::runtime_error("VPP node: the disparity needs the size of the image when there is no confidence");
    }

    if(parameters.injectionParameters.useMorphology) {
        imgproc::ensureImage(morphologyMask, disparity.width(), disparity.height(), imgproc::Elem::U8, 1);
        imgproc::morphologyEx(combinedMask.view(),
                              morphologyMask.view(),
                              imgproc::MorphOp::Close,
                              imgproc::MorphShape::Ellipse,
                              parameters.injectionParameters.morphologyIterations);
        imgproc::morphologyEx(morphologyMask.view(),
                              combinedMask.view(),
                              imgproc::MorphOp::Open,
                              imgproc::MorphShape::Ellipse,
                              std::max(1, parameters.injectionParameters.morphologyIterations / 2));
    }

    return combinedMask.view();
}

imgproc::ConstImageView VppImpl::getEnergyMap(const imgproc::ConstImageView& img) {
    imgproc::ensureImage(energyMap, img.width(), img.height(), imgproc::Elem::F32, 1);
    imgproc::sobelMagnitude(img, energyMap.view(), parameters.injectionParameters.kernelSize);
    return energyMap.view();
}

void VppImpl::updateBlendTable() {
    if(!blendTable.empty() && blendTableBlending == parameters.blending) return;
    std::array<uint8_t, 256> ramp{};
    std::iota(ramp.begin(), ramp.end(), 0);
    blendTable.resize(256 * 256);
    const auto values = imgproc::ConstImageView::wrap(ramp.data(), ramp.size(), 256, 1, 256, imgproc::Elem::U8, 1);
    for(int color = 0; color < 256; ++color) {
        const auto row = imgproc::ImageView::wrap(blendTable.data() + color * 256, 256, 256, 1, 256, imgproc::Elem::U8, 1);
        imgproc::convertScale(values, row, 1.0 - parameters.blending, parameters.blending * color);
    }
    blendTableBlending = parameters.blending;
}

void VppImpl::drawPatch(const imgproc::ImageView& img, const UniformPatch& patch) {
    int startXnonzero = std::max(patch.startX, 0);
    int endX = std::min(patch.startX + patch.width, img.width());
    int width = endX - startXnonzero;

    if(width <= 0) return;

    const auto imgROI = img.roi({startXnonzero, patch.startY, width, static_cast<int>(patch.height)});
    const uint8_t* table = blendTable.data() + static_cast<size_t>(patch.color) * 256;
    for(int y = 0; y < imgROI.height(); ++y) {
        auto* row = imgROI.row<uint8_t>(y);
        for(int x = 0; x < imgROI.width(); ++x) row[x] = table[row[x]];
    }
}

void VppImpl::drawPatch(const imgproc::ImageView& img, const UniformPatch& patch, float subpixelShift) {
    if(!(subpixelShift >= 0.f && subpixelShift <= 1.f)) throw std::runtime_error("VppImpl::drawPatch: subpixel shift outside [0, 1]");

    const int imgRows = img.height();
    const int imgCols = img.width();
    const int patchCols = patch.width;
    const float blendWeightA = parameters.blending;
    const float blendWeightB = (1. - parameters.blending);
    const float subpixelWeightA = subpixelShift;
    const float subpixelWeightB = (1. - subpixelShift);

    for(int y = 0; y < patch.height; ++y) {
        const int iy = patch.startY + y;
        if(iy < 0 || iy >= imgRows) continue;

        uint8_t* imgRow = img.row<uint8_t>(iy);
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

void VppImpl::drawPatch(const imgproc::ImageView& img, const NonuniformPatch& patch, float subpixelShift) {
    if(!(subpixelShift >= 0.f && subpixelShift < 1.f)) throw std::runtime_error("VppImpl::drawPatch: subpixel shift outside [0, 1)");

    const int imgRows = img.height();
    const int imgCols = img.width();
    const int patchRows = patch.rows;
    const int patchCols = patch.cols;
    const float blendWeightA = parameters.blending;
    const float blendWeightB = (1. - parameters.blending);
    const float subpixelWeightA = subpixelShift;
    const float subpixelWeightB = (1. - subpixelShift);

    for(int y = 0; y < patchRows; ++y) {
        const int iy = patch.startY + y;
        if(iy < 0 || iy >= imgRows) continue;

        uint8_t* imgRow = img.row<uint8_t>(iy);
        const uint8_t* patchRow = patch.colors + static_cast<size_t>(y) * patchCols;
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

void VppImpl::drawPatch(const imgproc::ImageView& img, const NonuniformPatch& patch) {
    if(patch.rows <= 0 || patch.cols <= 0) throw std::runtime_error("VppImpl::drawPatch: empty patch");

    const int imgRows = img.height();
    const int imgCols = img.width();
    const int patchRows = patch.rows;
    const int patchCols = patch.cols;

    const float blendWeightA = parameters.blending;
    const float blendWeightB = (1.0f - parameters.blending);

    for(int y = 0; y < patchRows; ++y) {
        const int iy = patch.startY + y;
        if(iy < 0 || iy >= imgRows) continue;

        uint8_t* imgRow = img.row<uint8_t>(iy);
        const uint8_t* patchRow = patch.colors + static_cast<size_t>(y) * patchCols;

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

void VppImpl::processSinglePixel(const imgproc::ImageView& imgLeft,
                                 const imgproc::ImageView& imgRight,
                                 const imgproc::ConstImageView& disparity,
                                 const imgproc::ConstImageView& mask) {
    forEachRowRange(disparity.height(), parameters.maxNumThreads, [&](int begin, int end) {
        for(int y = begin; y < end; ++y) {
            auto* leftRow = imgLeft.row<uint8_t>(y);
            auto* rightRow = imgRight.row<uint8_t>(y);
            auto* occupied = usedRight.view().row<uint8_t>(y);
            const auto* dispRow = disparity.row<float>(y);
            const auto* maskRow = mask.row<uint8_t>(y);
            for(int x = 0; x < disparity.width(); ++x) {
                const float disp = dispRow[x];
                if(disp <= 0.0f || maskRow[x] == 0) continue;
                const int rounded = std::ceil(disp);
                const float subpixelShift = static_cast<float>(rounded) - disp;
                const int rightX = x - rounded;
                if(markSinglePixelOccupied(occupied, imgRight.width(), rightX, subpixelShift)) continue;
                drawSinglePixel(leftRow[x], rightRow, imgRight.width(), rightX, subpixelShift, getRandomGrayValue());
            }
        }
    });
}

void VppImpl::process(const imgproc::ImageView& imgLeft,
                      const imgproc::ImageView& imgRight,
                      const imgproc::ConstImageView& disparity,
                      const imgproc::ConstImageView& confidence) {
    if(imgLeft.empty() || imgRight.empty() || disparity.empty()) {
        throw std::runtime_error("VPP node: Error: One or more input matrices are empty.\n");
    }

    const auto isGray = [](const imgproc::ConstImageView& v) { return v.elem() == imgproc::Elem::U8 && v.channels() == 1; };
    const auto isFloat = [](const imgproc::ConstImageView& v) { return v.elem() == imgproc::Elem::F32 && v.channels() == 1; };
    if(!isGray(imgLeft) || !isGray(imgRight) || !isFloat(disparity) || (!confidence.empty() && !isFloat(confidence))) {
        throw std::runtime_error("VPP node: the images must be U8 x 1, the disparity and the confidence F32 x 1");
    }
    const float ratioX = static_cast<float>(imgLeft.width()) / disparity.width();
    const float ratioY = static_cast<float>(imgLeft.height()) / disparity.height();

    const uint8_t patchSizeX = std::min(parameters.maxPatchSize, uint8_t(ratioX));
    const uint8_t patchSizeY = std::min(parameters.maxPatchSize, uint8_t(ratioY));

    const auto mask = getDisparityMask(disparity, imgLeft, confidence);

    imgproc::ensureImage(usedRight, imgRight.width(), imgRight.height(), imgproc::Elem::U8, 1);
    std::memset(usedRight.view().data(), 0, static_cast<size_t>(imgRight.width()) * imgRight.height());
    if(disparity.size() == imgLeft.size() && imgLeft.size() == imgRight.size() && parameters.maxPatchSize > 0 && !parameters.uniformPatch) {
        processSinglePixel(imgLeft, imgRight, disparity, mask);  // Full-res nonuniform priors give 1x1 patches: no ROI, same mask and scan order
        return;
    }
    if(parameters.uniformPatch) updateBlendTable();

    const auto occupancy = usedRight.view();
    forEachRowRange(disparity.height(), parameters.maxNumThreads, [&](int begin, int end) {
        UniformPatch uniformPatch;
        Bins bins{};
        std::vector<uint8_t> colors(static_cast<size_t>(parameters.maxPatchSize) * parameters.maxPatchSize);
        NonuniformPatch patch{colors.data(), 0, 0, 0, 0};
        for(int y = begin; y < end; ++y) {
            const float* dispRow = disparity.row<float>(y);
            const uint8_t* maskRow = mask.row<uint8_t>(y);
            const int startDisparityPixelY = std::ceil(y * ratioY);
            const int endDisparityPixelY = int((y + 1) * ratioY);
            for(int x = 0; x < disparity.width(); ++x) {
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
                if(markOccupied(occupancy, startX - dispRounded, startY, patchWidthX, patchWidthY, dispDiff)) {
                    continue;
                }
                if(parameters.uniformPatch) {
                    uniformPatch.width = patchWidthX;
                    uniformPatch.height = patchWidthY;
                    uniformPatch.startY = startY;
                    uniformPatch.startX = startX;
                    uniformPatch.color = getPatchColor(imgLeft, uniformPatch, parameters.patchColoringType, bins);

                    drawPatch(imgLeft, uniformPatch);

                    uniformPatch.startX = startX - dispRounded;
                    drawPatch(imgRight, uniformPatch, dispDiff);

                } else {
                    patch.rows = patchWidthY;
                    patch.cols = patchWidthX;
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
