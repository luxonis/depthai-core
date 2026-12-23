#include "PanoramaRegistration.hpp"

#include <numeric>
#include <utility>

#include "StitchingCompositing.hpp"
#include "imgproc/Features.hpp"
#include "imgproc/Resize.hpp"
#include "imgproc/Runtime.hpp"

namespace dai {
namespace utilities {
namespace {
constexpr double FEATURES_NS_PER_PIXEL = 20.0;
constexpr double MATCH_NS_PER_PAIR = 2e6;
constexpr std::uint64_t RNG_COEFFICIENT = 4164903690u;
}  // namespace

PanoramaRegistration::PanoramaRegistration(const Config& config) : config(config) {
    estimateConfig.registrationResolution = stitching::REGISTRATION_RESOLUTION;
    estimateConfig.seamEstimationResolution = stitching::SEAM_ESTIMATION_RESOLUTION;
    estimateConfig.panoConfidenceThreshold = config.panoConfidenceThreshold;
    estimateConfig.waveCorrectHorizontal = config.waveCorrection;
}

imgproc::EstimateStatus PanoramaRegistration::estimateTransform(const std::vector<imgproc::ConstImageView>& images, std::uint64_t& rngState) {
    components.clear();
    cameraParams.clear();
    matchScore = 0.0;
    if(images.size() < 2) return imgproc::EstimateStatus::NeedMoreImages;
    scales = imgproc::registrationScales(images.front().size(), estimateConfig);

    std::vector<imgproc::ImageFeatures> features(images.size());
    double pixels = 0.0;
    for(const auto& image : images) pixels += static_cast<double>(image.width()) * image.height();
    imgproc::parallelFor(static_cast<int>(images.size()), FEATURES_NS_PER_PIXEL * pixels * scales.workScale * scales.workScale, [&](int i) {
        const auto& image = images[i];
        imgproc::ResizePlan plan;
        plan.prepare(image.size(), scales.workScale, scales.workScale, imgproc::Elem::U8, image.channels(), imgproc::Interp::LinearExact);
        imgproc::Image resized;
        imgproc::ConstImageView work = image;
        if(plan.dstSize() != image.size()) {
            resized = imgproc::Image(plan.dstSize().width, plan.dstSize().height, imgproc::Elem::U8, image.channels());
            imgproc::resize(plan, image, resized.view());
            work = resized.view();
        }
        features[i] = imgproc::orbFeatures(work, stitching::ORB_FEATURE_BUDGET);
    });

    const auto pairs = imgproc::nearPairs(features);
    std::vector<std::vector<imgproc::Match>> matches(pairs.size());
    std::vector<std::uint64_t> states(pairs.size());
    for(std::size_t k = 0; k < pairs.size(); ++k) {
        states[k] = rngState + k;
        if(states[k] == 0) states[k] = 0xffffffffu;
    }
    imgproc::parallelFor(static_cast<int>(pairs.size()), MATCH_NS_PER_PAIR * static_cast<double>(pairs.size()), [&](int k) {
        matches[k] = imgproc::matchFeatures(
            features[static_cast<std::size_t>(pairs[k].first)], features[static_cast<std::size_t>(pairs[k].second)], stitching::MATCH_CONFIDENCE, states[k]);
    });
    if(pairs.size() == 1) rngState = states.back();
    if(pairs.size() > 1) rngState = (rngState & 0xffffffffu) * RNG_COEFFICIENT + (rngState >> 32);

    auto result = imgproc::estimateTransform(features, matches, estimateConfig);
    components = std::move(result.component);
    cameraParams = std::move(result.cameras);
    warpedImageScale = result.warpedImageScale;
    matchScore = result.score;
    return result.status;
}

imgproc::EstimateStatus PanoramaRegistration::setTransform(const std::vector<imgproc::ConstImageView>& images,
                                                           const std::vector<imgproc::CameraParams>& cameras) {
    if(images.size() < 2) return imgproc::EstimateStatus::NeedMoreImages;
    scales = imgproc::registrationScales(images.front().size(), estimateConfig);
    components.resize(images.size());
    std::iota(components.begin(), components.end(), 0);
    cameraParams = cameras;
    warpedImageScale = imgproc::warpedImageScale(cameraParams);
    return imgproc::EstimateStatus::Ok;
}

imgproc::Image PanoramaRegistration::composePanorama(const std::vector<imgproc::ConstImageView>& images) const {
    imgproc::ComposeSettings settings;
    settings.warper = config.warper;
    settings.seam = config.seam;
    settings.bands = config.bands;
    settings.workScale = scales.workScale;
    settings.seamScale = scales.seamScale;
    settings.warpedImageScale = warpedImageScale;
    return imgproc::composePanorama(images, cameraParams, settings);
}
}  // namespace utilities
}  // namespace dai
