#pragma once
#include <cstdint>
#include "depthai/pipeline/datatype/ImgFrame.hpp"

struct SpatialFilterParams {
    float alpha = 0.5f;
    int delta = 20;
    int iterationNr = 2;
    int holesFillingRadius = 0;
};
