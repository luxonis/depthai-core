#include <algorithm>

#include "StitchingCompositing.hpp"

namespace dai {
namespace utilities {
namespace stitching {

namespace {

class SphericalWarper : public cv::detail::SphericalWarper {  // OpenCV before 5.2 extends the output to the wrong pole of the sphere (opencv/opencv#31605)
   public:
    using cv::detail::SphericalWarper::SphericalWarper;

   protected:
    void detectResultRoi(cv::Size size, cv::Point& topLeft, cv::Point& bottomRight) override {
        detectResultRoiByBorder(size, topLeft, bottomRight);
        const float bottomPole = static_cast<float>(CV_PI) * projector_.scale;
        const int halfTurn = static_cast<int>(bottomPole);
        for(const float pole : {0.0f, bottomPole}) {
            cv::Point2f pixel;
            projector_.mapBackward(0.0f, pole, pixel.x, pixel.y);
            if(!cv::Rect2f(cv::Point2f(), cv::Size2f(size)).contains(pixel)) continue;
            topLeft = {-halfTurn, std::min(topLeft.y, static_cast<int>(pole))};  // All directions meet at the pole
            bottomRight = {halfTurn, std::max(bottomRight.y, static_cast<int>(pole))};
        }
    }
};

class SphericalWarperCreator : public cv::WarperCreator {
   public:
    cv::Ptr<cv::detail::RotationWarper> create(float scale) const override {
        return cv::makePtr<SphericalWarper>(scale);
    }
};

}  // namespace

cv::Ptr<cv::WarperCreator> createSphericalWarper() {
    return cv::makePtr<SphericalWarperCreator>();
}

}  // namespace stitching
}  // namespace utilities
}  // namespace dai
