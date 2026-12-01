#pragma once

#include <opencv2/core.hpp>
#include <opencv2/stitching/detail/seam_finders.hpp>
#include <vector>

namespace dai {
namespace utilities {

class FixedBlender {
   public:
    struct Source {
        cv::Point tl;
        cv::Mat mask;
        cv::Mat seamMask;
        cv::Scalar gain{1.0, 1.0, 1.0, 1.0};
        cv::Mat map1;
        cv::Mat map2;
    };

    void prepare(const cv::Rect& canvas, const std::vector<Source>& sources, int bandWidth, int borderMode);

    std::vector<cv::Mat> prepareBlended(const cv::Rect& canvas,
                                        std::vector<Source> sources,
                                        const std::vector<cv::Mat>& images,
                                        cv::detail::SeamFinder& finder,
                                        double seamResolution,
                                        int borderMode);

    /// Blends one group. After prepareBlended() the exposure gains keep following the overlaps of the incoming groups.
    cv::Mat blend(const std::vector<cv::Mat>& images);

   private:
    struct Part {
        size_t piece;
        cv::Rect rect;
        cv::Mat weight;
    };
    struct Strip {
        cv::Rect rect;
        cv::Mat mask;
        std::vector<Part> parts;
    };
    struct Piece {
        size_t source;
        cv::Rect used;
        cv::Mat own;
        cv::Mat map1;
        cv::Mat map2;
    };
    /// Pixels two sources both see, as positions in their images, spread over the overlap.
    struct OverlapSamples {
        size_t first;
        size_t second;
        double pixels;
        std::vector<cv::Point> inFirst;
        std::vector<cv::Point> inSecond;
    };

    void updateGains(const std::vector<cv::Mat>& images, double rate);

    cv::Rect canvas;
    size_t sourceCount = 0;
    int borderMode = cv::BORDER_CONSTANT;
    std::vector<Piece> pieces;
    std::vector<Strip> strips;
    std::vector<cv::Scalar> gains;
    std::vector<OverlapSamples> overlapSamples;
};

}  // namespace utilities
}  // namespace dai
