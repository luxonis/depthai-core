#ifndef MAIN_H_
#define MAIN_H_

#include <array>
#include <cstdint>
#include <random>
#include <vector>

#include "depthai/pipeline/datatype/VppConfig.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/ImageView.hpp"

namespace dai {
namespace gate {
class VppImplTestable;
class VppImpl {
   public:
    void setConfig(VppConfig& parametersNew) {
        parameters = parametersNew;
    }

    const VppConfig& getConfig() const {
        return parameters;
    }

    VppImpl(const VppConfig& parameters) : parameters(parameters) {}

    void process(const imgproc::ImageView& imgLeft,
                 const imgproc::ImageView& imgRight,
                 const imgproc::ConstImageView& disparity,
                 const imgproc::ConstImageView& confidence);

   private:
    struct UniformPatch {
        uint8_t color;
        uint8_t width;
        uint8_t height;
        int startX;
        int startY;
    };

    struct NonuniformPatch {
        uint8_t* colors;
        int rows;
        int cols;
        int startX;
        int startY;
    };

    using Bins = std::array<uint16_t, 256>;

    static uint8_t findFarthestColor(const imgproc::ConstImageView& img, Bins& bins);

    uint8_t getRandomGrayValue();

    uint8_t getPatchColor(const imgproc::ConstImageView& img, const UniformPatch& patch, VppConfig::PatchColoringType coloringType, Bins& bins);

    void randomColorPatch(NonuniformPatch& patch);

    static bool markOccupied(const imgproc::ImageView& occupancyMask, int startX, int startY, int width, int height, float dispDiff);

    void drawPatch(const imgproc::ImageView& img, const UniformPatch& patch);

    void drawPatch(const imgproc::ImageView& img, const UniformPatch& patch, float subpixelShift);

    void drawPatch(const imgproc::ImageView& img, const NonuniformPatch& patch);

    void drawPatch(const imgproc::ImageView& img, const NonuniformPatch& patch, float subpixelShift);

    static bool markSinglePixelOccupied(uint8_t* occupied, int width, int startX, float subpixelShift);
    void drawSinglePixel(uint8_t& left, uint8_t* right, int width, int startX, float subpixelShift, uint8_t color);
    void processSinglePixel(const imgproc::ImageView& imgLeft,
                            const imgproc::ImageView& imgRight,
                            const imgproc::ConstImageView& disparity,
                            const imgproc::ConstImageView& mask);

    imgproc::ConstImageView getDisparityMask(const imgproc::ConstImageView& disparity,
                                             const imgproc::ConstImageView& img,
                                             const imgproc::ConstImageView& neuralConfidence);

    imgproc::ConstImageView getEnergyMap(const imgproc::ConstImageView& img);

    void updateBlendTable();

    imgproc::Image allValidMask;
    imgproc::Image energyMap, textureMask, highTextureMask, lowConfidenceMask, combinedMask, morphologyMask;
    imgproc::Image usedRight;
    std::vector<uint8_t> blendTable;
    float blendTableBlending = 0.0f;
    VppConfig parameters;

    friend class VppImplTestable;
};
}  // namespace gate
}  // namespace dai

#endif  // MAIN_H_
