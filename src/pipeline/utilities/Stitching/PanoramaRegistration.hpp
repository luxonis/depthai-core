#pragma once

#include <cstdint>
#include <vector>

#include "imgproc/Estimate.hpp"
#include "imgproc/ImageView.hpp"
#include "imgproc/Stitch.hpp"

namespace dai {
namespace utilities {
class PanoramaRegistration {
   public:
    struct Config {
        imgproc::WarpKind warper = imgproc::WarpKind::Spherical;
        imgproc::SeamMethod seam = imgproc::SeamMethod::GraphCutColor;
        int bands = 0;
        double panoConfidenceThreshold = 1.0;
        bool waveCorrection = true;
    };

    explicit PanoramaRegistration(const Config& config);

    imgproc::EstimateStatus estimateTransform(const std::vector<imgproc::ConstImageView>& images, std::uint64_t& rngState);
    imgproc::EstimateStatus setTransform(const std::vector<imgproc::ConstImageView>& images, const std::vector<imgproc::CameraParams>& cameras);
    imgproc::Image composePanorama(const std::vector<imgproc::ConstImageView>& images) const;

    const std::vector<int>& component() const {
        return components;
    }
    const std::vector<imgproc::CameraParams>& cameras() const {
        return cameraParams;
    }
    double workScale() const {
        return scales.workScale;
    }
    double score() const {
        return matchScore;
    }

   private:
    Config config;
    imgproc::EstimateConfig estimateConfig;
    imgproc::RegistrationScales scales;
    std::vector<int> components;
    std::vector<imgproc::CameraParams> cameraParams;
    float warpedImageScale = 1.0f;
    double matchScore = 0.0;
};
}  // namespace utilities
}  // namespace dai
