#pragma once

#include "depthai/config/config.hpp"

// IWYU pragma: begin_exports

#include "node/ClassificationParser.hpp"
#include "node/ClassificationSequenceParser.hpp"
#include "node/EmbeddingsParser.hpp"
#include "node/FastSAMParser.hpp"
#include "node/HRNetParser.hpp"
#include "node/ImageOutputParser.hpp"
#include "node/ImgDetectionsFilter.hpp"  // deprecated alias, see the header
#include "node/KeypointParser.hpp"
#include "node/LaneDetectionParser.hpp"
#include "node/MLSDParser.hpp"
#include "node/MPPalmDetectionParser.hpp"
#include "node/MapOutputParser.hpp"
#ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
    #include "node/MultiDeviceCalibration.hpp"
#endif
#include "node/PPTextDetectionParser.hpp"
#include "node/RFDETRParser.hpp"
#include "node/RegressionParser.hpp"
#include "node/SCRFDParser.hpp"
#include "node/Stitching.hpp"  // deprecated alias, see the header
#include "node/SuperAnimalParser.hpp"
#include "node/ToFStereoFusion.hpp"
#include "node/XFeatMonoParser.hpp"
#include "node/XFeatStereoParser.hpp"
#include "node/YuNetParser.hpp"

// IWYU pragma: end_exports
