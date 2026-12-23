#include "depthai/pipeline/node/AprilTag.hpp"

#include <math.h>

#include <cstddef>
#include <limits>
#include <stdexcept>

#include "depthai/device/Device.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/datatype/AprilTagConfig.hpp"
#include "properties/AprilTagProperties.hpp"
#include "utility/ImgFrameView.hpp"

#ifdef DEPTHAI_HAS_APRIL_TAG

    #include "depthai/pipeline/datatype/AprilTags.hpp"
    #include "imgproc/Color.hpp"
    #include "imgproc/Image.hpp"
    #include "pipeline/datatype/ImgFrame.hpp"

extern "C" {
    #include "apriltag.h"
    #include "tag16h5.h"
    #include "tag25h9.h"
    #include "tag36h10.h"
    #include "tag36h11.h"
    #include "tagCircle21h7.h"
    #include "tagStandard41h12.h"
}

#endif

namespace dai {
namespace node {

AprilTag::AprilTag(std::unique_ptr<Properties> props)
    : DeviceNodeCRTP<DeviceNode, AprilTag, AprilTagProperties>(std::move(props)),
      initialConfig(std::make_shared<decltype(properties.initialConfig)>(properties.initialConfig)) {}

AprilTag::Properties& AprilTag::getProperties() {
    properties.initialConfig = *initialConfig;
    return properties;
}

void AprilTag::setWaitForConfigInput(bool wait) {
    properties.inputConfigSync = wait;
}

bool AprilTag::getWaitForConfigInput() const {
    return properties.inputConfigSync;
}

void AprilTag::setNumThreads(int numThreads) {
    properties.numThreads = numThreads;
}

int AprilTag::getNumThreads() const {
    return properties.numThreads;
}

void AprilTag::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
}

bool AprilTag::runOnHost() const {
    return runOnHostVar;
}

void AprilTag::buildInternal() {
    if(device) {
        auto platform = device->getPlatform();
        runOnHostVar = platform == Platform::RVC2 || platform == Platform::RVC3;
    } else {
        runOnHostVar = true;
    }
    pimpl->logger->info("AprilTag node running on host: {}", runOnHostVar);
}

#ifdef DEPTHAI_HAS_APRIL_TAG

apriltag_family_t* getAprilTagFamily(dai::AprilTagConfig::Family family) {
    apriltag_family_t* tf = nullptr;
    switch(family) {
        case dai::AprilTagConfig::Family::TAG_36H11:
            tf = tag36h11_create();
            break;
        case dai::AprilTagConfig::Family::TAG_36H10:
            tf = tag36h10_create();
            break;
        case dai::AprilTagConfig::Family::TAG_25H9:
            tf = tag25h9_create();
            break;
        case dai::AprilTagConfig::Family::TAG_16H5:
            tf = tag16h5_create();
            break;
        case dai::AprilTagConfig::Family::TAG_CIR21H7:
            tf = tagCircle21h7_create();
            break;
        case dai::AprilTagConfig::Family::TAG_STAND41H12:
            tf = tagStandard41h12_create();
            break;
        default:
            throw std::runtime_error("Unsupported AprilTag family");
    }
    return tf;
}

void destroyAprilTagFamily(apriltag_family_t* tf, dai::AprilTagConfig::Family family) {
    if(tf == nullptr) {
        return;
    }

    switch(family) {
        case dai::AprilTagConfig::Family::TAG_36H11:
            tag36h11_destroy(tf);
            break;
        case dai::AprilTagConfig::Family::TAG_36H10:
            tag36h10_destroy(tf);
            break;
        case dai::AprilTagConfig::Family::TAG_25H9:
            tag25h9_destroy(tf);
            break;
        case dai::AprilTagConfig::Family::TAG_16H5:
            tag16h5_destroy(tf);
            break;
        case dai::AprilTagConfig::Family::TAG_CIR21H7:
            tagCircle21h7_destroy(tf);
            break;
        case dai::AprilTagConfig::Family::TAG_STAND41H12:
            tagStandard41h12_destroy(tf);
            break;
        default:
            throw std::runtime_error("Unsupported AprilTag family");
    }
}

void handleErrors(int e) {
    if(e == ENOMEM) {  // Hamming distance error
        throw std::runtime_error("AprilTag node: Unable to add family to detector due to insufficient memory to allocate the tag-family decoder.");
    }

    if(e == EINVAL) {
        throw std::runtime_error("AprilTag node: memory error");
    }
}

void setDetectorConfig(apriltag_detector_t* td, apriltag_family_t*& tf, AprilTagConfig::Family& family, const dai::AprilTagConfig& config) {
    apriltag_detector_clear_families(td);

    destroyAprilTagFamily(tf, family);
    tf = nullptr;

    tf = getAprilTagFamily(config.family);
    apriltag_detector_add_family(td, tf);
    family = config.family;

    td->quad_decimate = static_cast<float>(config.quadDecimate);
    td->quad_sigma = config.quadSigma;
    td->refine_edges = config.refineEdges;
    td->decode_sharpening = static_cast<double>(config.decodeSharpening);

    td->qtp.min_cluster_pixels = config.quadThresholds.minClusterPixels;
    td->qtp.critical_rad = static_cast<float>((static_cast<double>(config.quadThresholds.criticalDegree) * (M_PI / 180.0)));  // Convert degrees to radians
    td->qtp.cos_critical_rad = cos(td->qtp.critical_rad);
    td->qtp.max_line_fit_mse = config.quadThresholds.maxLineFitMse;
    td->qtp.deglitch = static_cast<int>(config.quadThresholds.deglitch);

    td->debug = false;
}

void setDetectorProperties(apriltag_detector_t* td, const dai::AprilTagProperties& properties) {
    td->nthreads = properties.numThreads;
}

void AprilTag::run() {
    auto& logger = pimpl->logger;
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");
    dai::AprilTagConfig config = *initialConfig;

    std::shared_ptr<ImgFrame> inFrame = nullptr;
    std::shared_ptr<AprilTagConfig> inConfig = nullptr;
    #ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    std::unique_ptr<cv::Mat> cvimgPtr = nullptr;
    #endif

    apriltag_family_t* tf = nullptr;
    AprilTagConfig::Family tfamily = config.family;
    std::unique_ptr<apriltag_detector_t, void (*)(apriltag_detector_t*)> td(apriltag_detector_create(), apriltag_detector_destroy);
    struct DetectorFamilyCleanup {
        apriltag_detector_t* detector;
        apriltag_family_t*& family;
        AprilTagConfig::Family& familyType;

        ~DetectorFamilyCleanup() {
            apriltag_detector_clear_families(detector);
            destroyAprilTagFamily(family, familyType);
        }
    } detectorFamilyCleanup{td.get(), tf, tfamily};

    setDetectorProperties(td.get(), properties);

    setDetectorConfig(td.get(), tf, tfamily, config);

    handleErrors(errno);

    while(mainLoop()) {
        auto tAbsoluteBeginning = std::chrono::steady_clock::now();
        int32_t width = 0;
        int32_t height = 0;
        int32_t stride = 0;
        uint8_t* imgbuf = nullptr;
        ImgFrame::Type frameType = ImgFrame::Type::NONE;

        {
            auto blockEvent = this->inputBlockEvent();

            if(properties.inputConfigSync) {
                inConfig = inputConfig.get<AprilTagConfig>();
            } else {
                inConfig = inputConfig.tryGet<AprilTagConfig>();
            }

            if(inConfig != nullptr) {
                setDetectorConfig(td.get(), tf, tfamily, *inConfig);
                handleErrors(errno);
            }

            inFrame = inputImage.get<ImgFrame>();

            frameType = inFrame->getType();
        }
        auto tGotInput = std::chrono::steady_clock::now();

        if(frameType == ImgFrame::Type::GRAY8 || frameType == ImgFrame::Type::RAW8 || frameType == ImgFrame::Type::NV12) {
            const auto frameWidth = inFrame->getWidth();
            const auto frameHeight = inFrame->getHeight();
            const auto maxDimension = static_cast<unsigned int>(std::numeric_limits<int32_t>::max());
            if(!inFrame->data || frameWidth == 0 || frameHeight == 0 || frameWidth > maxDimension || frameHeight > maxDimension) {
                throw std::runtime_error("AprilTag node: invalid first-plane dimensions or missing buffer");
            }
            const std::size_t frameStride = inFrame->getStride();
            if(frameStride < frameWidth || frameStride > maxDimension / frameHeight) {
                throw std::runtime_error("AprilTag node: invalid first-plane stride or size");
            }
            const auto pixels = inFrame->getData();
            const std::size_t offset = inFrame->fb.p1Offset;
            if(pixels.data() == nullptr || offset > pixels.size() || frameHeight > (pixels.size() - offset) / frameStride) {  // AprilTag reads height*stride
                throw std::runtime_error("AprilTag node: first plane exceeds frame buffer");
            }
            width = static_cast<int32_t>(frameWidth);
            height = static_cast<int32_t>(frameHeight);
            stride = static_cast<int32_t>(frameStride);
            imgbuf = pixels.data() + offset;
        } else {
    #ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
            const cv::Mat bgr = utility::getCvFrameView(*inFrame);
            cvimgPtr = std::make_unique<cv::Mat>(bgr.rows, bgr.cols, CV_MAKETYPE(bgr.depth(), 1));
            imgproc::Image unaligned;
            imgproc::bgrToGray(imgproc::alignedView(utility::constView(bgr), unaligned), utility::mutableView(*cvimgPtr));
            width = cvimgPtr->cols;
            height = cvimgPtr->rows;
            stride = cvimgPtr->cols;
            imgbuf = cvimgPtr->data;
    #else
            throw std::runtime_error("AprilTag node: Unsupported frame type without opencv support, only GRAY8 and NV12 supported");
    #endif
        }

        image_u8_t aprilImg{width, height, stride, imgbuf};

        std::unique_ptr<zarray_t, void (*)(zarray_t*)> detections(apriltag_detector_detect(td.get(), &aprilImg), apriltag_detections_destroy);

        std::shared_ptr<dai::AprilTags> aprilTags = std::make_shared<dai::AprilTags>();

        if(detections != nullptr) {
            int numDetections = zarray_size(detections.get());
            aprilTags->aprilTags.reserve(numDetections);
            for(int i = 0; i < numDetections; i++) {
                apriltag_detection_t* det = nullptr;
                zarray_get(detections.get(), i, &det);
                if(det == nullptr) {
                    continue;
                }
                dai::AprilTag daiDet;
                daiDet.id = det->id;
                daiDet.hamming = det->hamming;
                daiDet.decisionMargin = det->decision_margin;
                dai::Point2f center;
                center.x = static_cast<float>(det->c[0]);
                center.y = static_cast<float>(det->c[1]);

                dai::Point2f topLeft;
                dai::Point2f topRight;
                dai::Point2f bottomRight;
                dai::Point2f bottomLeft;

                topLeft.x = static_cast<float>(det->p[3][0]);
                topLeft.y = static_cast<float>(det->p[3][1]);
                topRight.x = static_cast<float>(det->p[2][0]);
                topRight.y = static_cast<float>(det->p[2][1]);
                bottomRight.x = static_cast<float>(det->p[1][0]);
                bottomRight.y = static_cast<float>(det->p[1][1]);
                bottomLeft.x = static_cast<float>(det->p[0][0]);
                bottomLeft.y = static_cast<float>(det->p[0][1]);

                daiDet.topLeft = topLeft;
                daiDet.topRight = topRight;
                daiDet.bottomRight = bottomRight;
                daiDet.bottomLeft = bottomLeft;

                aprilTags->aprilTags.push_back(daiDet);
            }
        }

        aprilTags->setBufferMetadataFrom(inFrame);
        aprilTags->setTransformation(inFrame->transformation);

        auto tProcessed = std::chrono::steady_clock::now();
        {
            auto blockEvent = this->outputBlockEvent();

            out.send(aprilTags);
            passthroughInputImage.send(inFrame);
        }
        auto tAbsoluteEnd = std::chrono::steady_clock::now();
        this->logTiming(logger, tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);

        logger->trace("Detected {} april tags", zarray_size(detections.get()));
    }
}

#else

void AprilTag::run() {
    throw std::runtime_error("AprilTag node is not supported on Windows");
}

#endif

}  // namespace node
}  // namespace dai
