#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <vector>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "pipeline/utilities/Image/SpeckleRuns.hpp"

namespace dai {

class SpeckleFilter {
   public:
    SpeckleFilter();
    ~SpeckleFilter();
    int Init();

    void process(std::shared_ptr<dai::ImgFrame>& disparityFrame, int speckleRange, int maxDiff);

   private:
    SpeckleRuns speckle;  // keeps its work memory between frames
};

}  // namespace dai