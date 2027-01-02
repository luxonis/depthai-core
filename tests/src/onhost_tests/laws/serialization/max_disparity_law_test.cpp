#include "../../../helpers/law_test.hpp"

TEST_CASE("the largest disparity is the end of the search range, in steps of a subpixel") {
    using Width = dai::StereoDepthConfig::CostMatching::DisparityWidth;
    struct Row {
        Width width;
        bool companding, extended;
        int shift, end;
    };
    for(const auto& row : {Row{Width::DISPARITY_96, false, false, 0, 95},
                           Row{Width::DISPARITY_96, false, true, 0, 190},
                           Row{Width::DISPARITY_64, false, false, 0, 63},
                           Row{Width::DISPARITY_64, false, true, 0, 126},
                           Row{Width::DISPARITY_96, false, false, 48, 143},
                           Row{Width::DISPARITY_96, true, false, 0, 175}}) {
        dai::StereoDepthConfig c;
        c.costMatching.disparityWidth = row.width;
        c.costMatching.enableCompanding = row.companding;
        c.setMedianFilter(dai::StereoDepthConfig::MedianFilter::MEDIAN_OFF).setExtendedDisparity(row.extended).setDisparityShift(row.shift).setSubpixel(false);
        CAPTURE(row.end);
        CHECK(c.getMaxDisparity() == row.end);
        for(const int bits : {3, 4, 5}) CHECK(c.setSubpixel(true).setSubpixelFractionalBits(bits).getMaxDisparity() == row.end * (1 << bits));
    }
}
