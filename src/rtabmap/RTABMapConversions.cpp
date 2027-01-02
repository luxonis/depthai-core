#include "RTABMapConversions.hpp"

#include "common/CameraBoardSocket.hpp"
#include "depthai/pipeline/datatype/Odometry.hpp"
#include "depthai/pipeline/datatype/TransformData.hpp"
#include "imgproc/Calib.hpp"
#include "rtabmap/core/StereoCameraModel.h"
#include "rtabmap/core/Transform.h"
namespace dai {

std::shared_ptr<TransformData> rtabmapToTransformData(rtabmap::Transform transformRTABMap) {
    auto transform = std::make_shared<TransformData>();

    transform->transform.matrix = {{{transformRTABMap.r11(), transformRTABMap.r12(), transformRTABMap.r13(), transformRTABMap.o14()},
                                    {transformRTABMap.r21(), transformRTABMap.r22(), transformRTABMap.r23(), transformRTABMap.o24()},
                                    {transformRTABMap.r31(), transformRTABMap.r32(), transformRTABMap.r33(), transformRTABMap.o34()},
                                    {0.0, 0.0, 0.0, 1.0}}};
    return transform;
}

std::shared_ptr<Odometry> rtabmapToOdometry(rtabmap::Transform transformRTABMap, const Point3d& velocity) {
    auto odometry = std::make_shared<Odometry>();

    odometry->transform.matrix = {{{transformRTABMap.r11(), transformRTABMap.r12(), transformRTABMap.r13(), transformRTABMap.o14()},
                                   {transformRTABMap.r21(), transformRTABMap.r22(), transformRTABMap.r23(), transformRTABMap.o24()},
                                   {transformRTABMap.r31(), transformRTABMap.r32(), transformRTABMap.r33(), transformRTABMap.o34()},
                                   {0.0, 0.0, 0.0, 1.0}}};
    odometry->velocity = velocity;
    return odometry;
}

rtabmap::Transform getRTABMapTransform(const Transform& transform) {
    return rtabmap::Transform(transform.matrix[0][0],
                              transform.matrix[0][1],
                              transform.matrix[0][2],
                              transform.matrix[0][3],
                              transform.matrix[1][0],
                              transform.matrix[1][1],
                              transform.matrix[1][2],
                              transform.matrix[1][3],
                              transform.matrix[2][0],
                              transform.matrix[2][1],
                              transform.matrix[2][2],
                              transform.matrix[2][3]);
}
rtabmap::StereoCameraModel getRTABMapCameraModel(CameraBoardSocket cameraId,
                                                 int width,
                                                 int height,
                                                 const rtabmap::Transform& localTransform,
                                                 float alphaScaling,
                                                 CalibrationHandler calHandler,
                                                 CameraBoardSocket left,
                                                 CameraBoardSocket right) {
    std::vector<std::vector<float> > matrix = calHandler.getCameraIntrinsics(cameraId, width, height);
    const imgproc::Mat3 cameraMatrix(
        {matrix[0][0], matrix[0][1], matrix[0][2], matrix[1][0], matrix[1][1], matrix[1][2], matrix[2][0], matrix[2][1], matrix[2][2]});

    std::vector<float> coeffs = calHandler.getDistortionCoefficients(cameraId);
    std::vector<double> distCoeffs;
    if(calHandler.getDistortionModel(cameraId) == dai::CameraModel::Perspective)
        distCoeffs = {coeffs[0], coeffs[1], coeffs[2], coeffs[3], coeffs[4], coeffs[5], coeffs[6], coeffs[7]};

    imgproc::Mat3 newCameraMatrix = cameraMatrix;
    if(alphaScaling > -1.0f) newCameraMatrix = imgproc::getOptimalNewCameraMatrix(cameraMatrix, distCoeffs, {width, height}, alphaScaling);
    double fx = newCameraMatrix(0, 0);
    double fy = newCameraMatrix(1, 1);
    double cx = newCameraMatrix(0, 2);
    double cy = newCameraMatrix(1, 2);
    double baseline = double(calHandler.getBaselineDistance(right, left)) / 100.0;

    return rtabmap::StereoCameraModel(calHandler.getEepromData().boardName, fx, fy, cx, cy, baseline, localTransform, cv::Size(width, height));
}

}  // namespace dai
