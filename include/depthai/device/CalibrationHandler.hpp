// IWYU pragma: private, include "depthai/depthai.hpp"
#pragma once
#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <tuple>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/DepthUnit.hpp"
#include "depthai/common/EepromData.hpp"
#include "depthai/common/HousingCoordinateSystem.hpp"
#include "depthai/common/Point2f.hpp"
#include "depthai/common/Size2f.hpp"

namespace dai {
/**
 * CalibrationHandler is an interface to read/load/write structured calibration and device data.
 * The following fields are protected and aren't allowed to be overridden by default:
 *  - boardName
 *  - boardRev
 *  - boardConf
 *  - hardwareConf
 *  - batchName
 *  - batchTime
 *  - boardOptions
 *  - productName
 */

namespace node {
class DclUtils;
}  // namespace node
namespace detail {
class StereoPairCalculator;
}  // namespace detail
class DeviceBase;

class CalibrationHandler {
   public:
    CalibrationHandler() = default;

    /**
     * Construct a new Calibration Handler object using the
     * eeprom json file created from calibration procedure.
     *
     * @param eepromDataPath takes the full path to the json file containing the calibration and device info.
     * @param validateCalibration Enable internal check for extrinsics cycling links or dangling references.
     */
    explicit CalibrationHandler(std::filesystem::path eepromDataPath, std::optional<bool> validateCalibration = std::nullopt);

    /**
     * Construct a new Calibration Handler object using the board
     * config json file and .calib binary files created using gen1 calibration.
     *
     * @param calibrationDataPath Full Path to the .calib binary file from the gen1 calibration. (Supports only Version 5)
     * @param boardConfigPath Full Path to the board config json file containing device information.
     * @param validateCalibration Enable internal check for extrinsics cycling links or dangling references.
     */
    CalibrationHandler(std::filesystem::path calibrationDataPath,
                       std::filesystem::path boardConfigPath,
                       std::optional<bool> validateCalibration = std::nullopt);

    /**
     * Construct a new Calibration Handler object from EepromData object.
     *
     * @param eepromData EepromData data structure containing the calibration data.
     * @param validateCalibration Enable internal check for extrinsics cycling links or dangling references.
     */
    explicit CalibrationHandler(const EepromData& eepromData, std::optional<bool> validateCalibration = std::nullopt);

    /**
     * Construct a new Calibration Handler object from JSON EepromData.
     *
     * @param eepromDataJson EepromData as JSON
     * @param validateCalibration Enable internal check for extrinsics cycling links or dangling references.
     */
    static CalibrationHandler fromJson(const nlohmann::json& eepromDataJson, std::optional<bool> validateCalibration = std::nullopt);

    /**
     * Get the Eeprom Data object
     *
     * @return EepromData object which contains the raw calibration data
     */
    dai::EepromData getEepromData() const;

    /**
     * @brief Returns true when calibration payload is supported and contains camera calibration entries.
     *
     * This check is not presence-only: it returns true only when
     * `eepromData.version >= 4` (supported by intrinsics-dependent APIs)
     * and `cameraData` is non-empty.
     */
    bool hasCalibrationData() const;

    /**
     * @brief Returns true when calibration is supported and contains data for a specific camera socket.
     *
     * This is a presence-plus-version-compatibility check. It requires
     * `hasCalibrationData()` to be true (currently `eepromData.version >= 4`)
     * and a matching entry for `cameraId` in `cameraData`.
     */
    bool hasCameraCalibration(CameraBoardSocket cameraId) const;

    /**
     * Get the Camera Intrinsics object
     *
     * @param cameraId Uses the cameraId to identify which camera intrinsics to return
     * @param resizewidth resized width of the image for which intrinsics is requested.  resizewidth = -1 represents width is same as default intrinsics
     * @param resizeHeight resized height of the image for which intrinsics is requested.  resizeHeight = -1 represents height is same as default intrinsics
     * @param topLeftPixelId (x, y) point represents the top left corner coordinates of the cropped image which is used to modify the intrinsics for the
     * respective cropped image
     * @param bottomRightPixelId (x, y) point represents the bottom right corner coordinates of the cropped image which is used to modify the intrinsics for
     * the respective cropped image
     * @param keepAspectRatio Enabling this will scale on width or height depending on which provides the max resolution and crops the remaining part of the
     * other side
     * @return Represents the 3x3 intrinsics matrix of the respective camera at the requested size and crop dimensions.
     *
     * Matrix representation of intrinsic matrix
     * \f[ \text{Intrinsic Matrix} = \left [ \begin{matrix}
     *                                        f_x & 0 & c_x \\
     *                                        0 & f_y & c_y \\
     *                                        0 &  0  & 1
     *                                      \end{matrix} \right ] \f]
     *
     */
    std::vector<std::vector<float>> getCameraIntrinsics(CameraBoardSocket cameraId,
                                                        int resizeWidth = -1,
                                                        int resizeHeight = -1,
                                                        Point2f topLeftPixelId = Point2f(),
                                                        Point2f bottomRightPixelId = Point2f(),
                                                        bool keepAspectRatio = true) const;

    /**
     * Get the Camera Intrinsics object
     *
     * @param cameraId Uses the cameraId to identify which camera intrinsics to return
     * @param destShape resized width and height of the image for which intrinsics is requested.
     * @param topLeftPixelId (x, y) point represents the top left corner coordinates of the cropped image which is used to modify the intrinsics for the
     * respective cropped image
     * @param bottomRightPixelId (x, y) point represents the bottom right corner coordinates of the cropped image which is used to modify the intrinsics for
     * the respective cropped image
     * @param keepAspectRatio Enabling this will scale on width or height depending on which provides the max resolution and crops the remaining part of the
     * other side
     * @return Represents the 3x3 intrinsics matrix of the respective camera at the requested size and crop dimensions.
     *
     * Matrix representation of intrinsic matrix
     * \f[ \text{Intrinsic Matrix} = \left [ \begin{matrix}
     *                                        f_x & 0 & c_x \\
     *                                        0 & f_y & c_y \\
     *                                        0 &  0  & 1
     *                                      \end{matrix} \right ] \f]
     *
     */
    std::vector<std::vector<float>> getCameraIntrinsics(CameraBoardSocket cameraId,
                                                        Size2f destShape,
                                                        Point2f topLeftPixelId = Point2f(),
                                                        Point2f bottomRightPixelId = Point2f(),
                                                        bool keepAspectRatio = true) const;

    /**
     * Get the Camera Intrinsics object
     *
     * @param cameraId Uses the cameraId to identify which camera intrinsics to return
     * @param destShape resized width and height of the image for which intrinsics is requested.
     * @param topLeftPixelId (x, y) point represents the top left corner coordinates of the cropped image which is used to modify the intrinsics for the
     * respective cropped image
     * @param bottomRightPixelId (x, y) point represents the bottom right corner coordinates of the cropped image which is used to modify the intrinsics for
     * the respective cropped image
     * @param keepAspectRatio Enabling this will scale on width or height depending on which provides the max resolution and crops the remaining part of the
     * other side
     * @return Represents the 3x3 intrinsics matrix of the respective camera at the requested size and crop dimensions.
     *
     * Matrix representation of intrinsic matrix
     * \f[ \text{Intrinsic Matrix} = \left [ \begin{matrix}
     *                                        f_x & 0 & c_x \\
     *                                        0 & f_y & c_y \\
     *                                        0 &  0  & 1
     *                                      \end{matrix} \right ] \f]
     *
     */
    std::vector<std::vector<float>> getCameraIntrinsics(CameraBoardSocket cameraId,
                                                        const std::tuple<int, int>& destShape,
                                                        Point2f topLeftPixelId = Point2f(),
                                                        Point2f bottomRightPixelId = Point2f(),
                                                        bool keepAspectRatio = true) const;

    /**
     * Get the Default Intrinsics object
     *
     * @param cameraId Uses the cameraId to identify which camera intrinsics to return
     * @return Represents the 3x3 intrinsics matrix of the respective camera along with width and height at which it was calibrated.
     *
     * Matrix representation of intrinsic matrix
     * \f[ \text{Intrinsic Matrix} = \left [ \begin{matrix}
     *                                        f_x & 0 & c_x \\
     *                                        0 & f_y & c_y \\
     *                                        0 &  0  & 1
     *                                      \end{matrix} \right ] \f]
     *
     */
    std::tuple<std::vector<std::vector<float>>, int, int> getDefaultIntrinsics(CameraBoardSocket cameraId) const;

    /**
     * Get the source height of the camera from the calibration data.
     * @param cameraId Uses the cameraId to identify which camera source height to return
     * @return the source height of the camera from the calibration data.
     */
    uint32_t getSourceHeight(CameraBoardSocket cameraId) const;

    /**
     * Get the source width of the camera from the calibration data.
     * @param cameraId Uses the cameraId to identify which camera source width to return
     * @return the source width of the camera from the calibration data.
     */
    uint32_t getSourceWidth(CameraBoardSocket cameraId) const;

    /**
     * Get the Distortion Coefficients object
     *
     * @param cameraId Uses the cameraId to identify which distortion Coefficients to return.
     * @return the distortion coefficients of the requested camera in this order: [k1,k2,p1,p2,k3,k4,k5,k6,s1,s2,s3,s4,τx,τy] for CameraModel::Perspective
     * or [k1, k2, k3, k4] for CameraModel::Fisheye
     * see https://docs.opencv.org/4.5.4/d9/d0c/group__calib3d.html for Perspective model (Rational Polynomial Model)
     * see https://docs.opencv.org/4.5.4/db/d58/group__calib3d__fisheye.html for Fisheye model
     */
    std::vector<float> getDistortionCoefficients(CameraBoardSocket cameraId) const;

    /**
     *  Get the Fov of the camera
     *
     * @param cameraId of the camera of which we are fetching fov.
     * @param useSpec Disabling this bool will calculate the fov based on intrinsics (focal length, image width), instead of getting it from the camera specs
     * @return field of view of the camera with given cameraId.
     */
    float getFov(CameraBoardSocket cameraId, bool useSpec = true) const;

    /**
     *  Get the lens position of the given camera
     *
     * @param cameraId of the camera with lens position is requested.
     * @return lens position of the camera with given cameraId at which it was calibrated.
     */
    uint8_t getLensPosition(CameraBoardSocket cameraId) const;

    /**
     *  Get the distortion model of the given camera
     *
     * @param cameraId of the camera with lens position is requested.
     * @return lens position of the camera with given cameraId at which it was calibrated.
     */
    CameraModel getDistortionModel(CameraBoardSocket cameraId) const;

    /**
     * Get the Camera Extrinsics object between two cameras from the calibration data if there is a linked connection
     *  between any two cameras then the relative rotation and translation is returned by this function.
     *
     * @param srcCamera Camera Id of the camera which will be considered as origin.
     * @param dstCamera  Camera Id of the destination camera to which we are fetching the rotation and translation from the SrcCamera
     * @param useSpecTranslation Enabling this bool uses the translation information from the board design data
     * @param unit Units of the returned translation (default: centimeters)
     * @return a transformationMatrix which is 4x4 in homogeneous coordinate system
     *
     * Matrix representation of transformation matrix
     * \f[ \text{Transformation Matrix} = \left [ \begin{matrix}
     *                                             r_{00} & r_{01} & r_{02} & T_x \\
     *                                             r_{10} & r_{11} & r_{12} & T_y \\
     *                                             r_{20} & r_{21} & r_{22} & T_z \\
     *                                               0    &   0    &   0    & 1
     *                                            \end{matrix} \right ] \f]
     *
     */
    std::vector<std::vector<float>> getCameraExtrinsics(CameraBoardSocket srcCamera,
                                                        CameraBoardSocket dstCamera,
                                                        bool useSpecTranslation = false,
                                                        LengthUnit unit = LengthUnit::CENTIMETER) const;

    /**
     * Get the transformation matrix between a camera and a chosen housing
     * coordinate system. The returned 4x4 homogeneous transformation matrix maps
     * points from the camera's coordinate system into the specified housing
     * coordinate system.
     *
     * The transformation consists of a rotation matrix and translation vector
     * extracted either from the calibration data or from the board design
     * (specification) data, depending on the `useSpecTranslation` flag.
     *
     * @param srcCamera         Camera whose coordinate frame will be treated as the origin.
     * @param housingCS         The housing coordinate system to which the camera
     *                          transformation is requested (e.g. VESA_RIGHT, FRONT_COVER_LEFT, etc.).
     * @param useSpecTranslation If true, uses board-design (spec) translation values.
     *                           If false, uses calibrated translation values.
     * @param unit Units of the returned translation (default: centimeters)
     *
     * @return A 4x4 homogeneous transformation matrix.
     *
     * Matrix representation of the transformation:
     * \f[
     * \text{Transformation Matrix} =
     * \left[
     * \begin{matrix}
     *     r_{00} & r_{01} & r_{02} & T_x \\
     *     r_{10} & r_{11} & r_{12} & T_y \\
     *     r_{20} & r_{21} & r_{22} & T_z \\
     *       0    &   0    &   0    & 1
     * \end{matrix}
     * \right]
     * \f]
     */
    std::vector<std::vector<float>> getHousingCalibration(CameraBoardSocket srcCamera,
                                                          const HousingCoordinateSystem housingCS,
                                                          bool useSpecTranslation = false,
                                                          LengthUnit unit = LengthUnit::CENTIMETER) const;

    /**
     * Get the Camera translation vector between two cameras from the calibration data.
     *
     * @param srcCamera Camera Id of the camera which will be considered as origin.
     * @param dstCamera  Camera Id of the destination camera to which we are fetching the translation vector from the SrcCamera
     * @param useSpecTranslation Disabling this bool uses the translation information from the calibration data (not the board design data)
     * @param unit Units of the returned translation (default: centimeters)
     * @return a translation vector like [x, y, z]
     */
    std::vector<float> getCameraTranslationVector(CameraBoardSocket srcCamera,
                                                  CameraBoardSocket dstCamera,
                                                  bool useSpecTranslation = true,
                                                  LengthUnit unit = LengthUnit::CENTIMETER) const;

    /**
     * Get the Camera rotation matrix between two cameras from the calibration data.
     *
     * @param srcCamera Camera Id of the camera which will be considered as origin.
     * @param dstCamera  Camera Id of the destination camera to which we are fetching the rotation vector from the SrcCamera
     * @return a 3x3 rotation matrix
     * Matrix representation of rotation matrix
     * \f[ \text{Rotation Matrix} = \left [ \begin{matrix}
     *                                             r_{00} & r_{01} & r_{02}\\
     *                                             r_{10} & r_{11} & r_{12}\\
     *                                             r_{20} & r_{21} & r_{22}\\
     *                                            \end{matrix} \right ] \f]
     */
    std::vector<std::vector<float>> getCameraRotationMatrix(CameraBoardSocket srcCamera, CameraBoardSocket dstCamera) const;

    /**
     * Get the baseline distance between two specified cameras. By default it will get the baseline between CameraBoardSocket.RIGHT
     * and CameraBoardSocket.LEFT.
     *
     * @param cam1 First camera
     * @param cam2 Second camera
     * @param useSpecTranslation Enabling this bool uses the translation information from the board design data (not the calibration data)
     * @param unit Units of the returned baseline distance (default: centimeters)
     * @return baseline distance
     */
    float getBaselineDistance(CameraBoardSocket cam1 = CameraBoardSocket::CAM_C,
                              CameraBoardSocket cam2 = CameraBoardSocket::CAM_B,
                              bool useSpecTranslation = true,
                              LengthUnit unit = LengthUnit::CENTIMETER) const;

    /**
     * Get the Camera To Imu Extrinsics object
     * From the data loaded if there is a linked connection between IMU and the given camera then there relative rotation and translation from the camera to IMU
     * is returned.
     *
     * @param cameraId Camera Id of the camera which will be considered as origin. from which Transformation matrix to the IMU will be found
     * @param useSpecTranslation Enabling this bool uses the translation information from the board design data
     * @param unit Units of the returned translation (default: centimeters)
     * @return Returns a transformationMatrix which is 4x4 in homogeneous coordinate system
     *
     * Matrix representation of transformation matrix
     * \f[ \text{Transformation Matrix} = \left [ \begin{matrix}
     *                                             r_{00} & r_{01} & r_{02} & T_x \\
     *                                             r_{10} & r_{11} & r_{12} & T_y \\
     *                                             r_{20} & r_{21} & r_{22} & T_z \\
     *                                               0    &   0    &   0    & 1
     *                                            \end{matrix} \right ] \f]
     *
     */
    std::vector<std::vector<float>> getCameraToImuExtrinsics(CameraBoardSocket cameraId,
                                                             bool useSpecTranslation = false,
                                                             LengthUnit unit = LengthUnit::CENTIMETER) const;

    /**
     * Get the Imu To Camera Extrinsics object from the data loaded if there is a linked connection
     * between IMU and the given camera then there relative rotation and translation from the IMU to Camera
     * is returned.
     *
     * @param cameraId Camera Id of the camera which will be considered as destination. To which Transformation matrix from the IMU will be found.
     * @param useSpecTranslation Enabling this bool uses the translation information from the board design data
     * @param unit Units of the returned translation (default: centimeters)
     * @return Returns a transformationMatrix which is 4x4 in homogeneous coordinate system
     *
     * Matrix representation of transformation matrix
     * \f[ \text{Transformation Matrix} = \left [ \begin{matrix}
     *                                             r_{00} & r_{01} & r_{02} & T_x \\
     *                                             r_{10} & r_{11} & r_{12} & T_y \\
     *                                             r_{20} & r_{21} & r_{22} & T_z \\
     *                                               0    &   0    &   0    & 1
     *                                            \end{matrix} \right ] \f]
     *
     */
    std::vector<std::vector<float>> getImuToCameraExtrinsics(CameraBoardSocket cameraId,
                                                             bool useSpecTranslation = false,
                                                             LengthUnit unit = LengthUnit::CENTIMETER) const;

    /**
     *
     * Get the Stereo Right Rectification Rotation object
     *
     * @return returns a 3x3 rectification rotation matrix
     */
    std::vector<std::vector<float>> getStereoRightRectificationRotation() const;

    /**
     * Get the Stereo Left Rectification Rotation object
     *
     * @return returns a 3x3 rectification rotation matrix
     */
    std::vector<std::vector<float>> getStereoLeftRectificationRotation() const;

    /**
     * Get the camera id of the camera which is used as left camera of the stereo setup
     *
     * @return cameraID of the camera used as left camera
     */
    dai::CameraBoardSocket getStereoLeftCameraId() const;

    /**
     * Get the camera id of the camera which is used as right camera of the stereo setup
     *
     * @return cameraID of the camera used as right camera
     */
    dai::CameraBoardSocket getStereoRightCameraId() const;

    /**
     * Get canonical accelerometer calibration matrix [Q|b].
     *
     * The linear transform Q is dimensionless. The bias column b is stored in SI
     * units of [m/s^2].
     *
     * @return returns 3x4 matrix in the form [[q00, q01, q02, b0], [q10, q11, q12, b1], [q20, q21, q22, b2]]
     */
    std::vector<std::vector<float>> getAccelerometerCalibration() const;

    /**
     * Get canonical gyroscope calibration matrix [Q|b].
     *
     * The linear transform Q is dimensionless. The bias column b is stored in SI
     * units of [rad/s].
     *
     * @return returns 3x4 matrix in the form [[q00, q01, q02, b0], [q10, q11, q12, b1], [q20, q21, q22, b2]]
     */
    std::vector<std::vector<float>> getGyroscopeCalibration() const;

    /**
     * Get complete IMU noise parameters.
     *
     * Accelerometer noise terms are stored in [m/s^2]-based units. Gyroscope
     * noise terms are stored in [rad/s]-based units.
     *
     * @return returns IMU noise parameters
     */
    dai::ImuNoiseParameters getImuNoiseParameters() const;

    /**
     * Get full IMU parameter payload.
     *
     * Accelerometer calibration bias terms are stored in [m/s^2]. Gyroscope
     * calibration bias terms are stored in [rad/s].
     *
     * @return returns IMU parameters containing noise + calibration matrices
     */
    dai::ImuCalibrationParams getImuParameters() const;

    /**
     * Set the B-spline lens model of a camera (experimental). Where B-spline rectification is selected, it maps rectified
     * rays to raw pixels instead of the OpenCV distortion model; the intrinsic matrix, distortion and extrinsics of the
     * camera still define the rectified camera. flashCalibration stores lens models on RVC4 only (next to the EEPROM
     * data); on RVC2 pass them with Pipeline::setCalibrationData.
     *
     * @param cameraId Camera the lens model belongs to
     * @param calibration Validated before it is set
     */
    void setBsplineCameraCalibration(CameraBoardSocket cameraId, const BsplineCameraCalibration& calibration);

    /**
     * Set the B-spline lens model of a camera from its parameters (see BsplineCameraCalibration).
     *
     * @param cameraId Camera the lens model belongs to
     * @param intrinsics fx, fy, cx, cy of the stereographic core, in pixels
     * @param controlPoints (x, y) correction of each of the nx * ny control points, x varying fastest
     * @param nx Control point grid width
     * @param ny Control point grid height
     * @param fovXDegrees Horizontal field of view the control point grid spans
     * @param width Width of the image the model was fitted at
     * @param height Height of the image the model was fitted at
     */
    void setBsplineCameraCalibration(CameraBoardSocket cameraId,
                                     const std::array<double, 4>& intrinsics,
                                     const std::vector<double>& controlPoints,
                                     int nx,
                                     int ny,
                                     double fovXDegrees,
                                     int width,
                                     int height);

    /**
     * Get the B-spline lens model of a camera at the resolution it was fitted at.
     *
     * @param cameraId Camera to look up
     * @return The B-spline lens model of the camera, if one is set
     */
    std::optional<BsplineCameraCalibration> getBsplineCameraCalibration(CameraBoardSocket cameraId) const;

    /**
     * Get the B-spline lens model of a camera for a resized and cropped image, as getCameraIntrinsics does for the intrinsic
     * matrix: only fx, fy, cx, cy and the resolution change. Needs the camera's intrinsic matrix; throws if it is missing.
     *
     * @param cameraId Camera to look up
     * @param resizeWidth Width of the resized image
     * @param resizeHeight Height of the resized image
     * @param topLeftPixelId (x, y) top left corner of the crop in the resized image
     * @param bottomRightPixelId (x, y) bottom right corner of the crop in the resized image; a coordinate of 0 means the edge of the resized image
     * @param keepAspectRatio As in getCameraIntrinsics
     * @return The B-spline lens model of the camera in the resized and cropped image, if one is set
     */
    std::optional<BsplineCameraCalibration> getBsplineCameraCalibration(CameraBoardSocket cameraId,
                                                                        int resizeWidth,
                                                                        int resizeHeight,
                                                                        Point2f topLeftPixelId = Point2f(),
                                                                        Point2f bottomRightPixelId = Point2f(),
                                                                        bool keepAspectRatio = true) const;

    /**
     * Get the B-spline lens model of a camera for an image whose intrinsic matrix is intrinsics, for example
     * ImgTransformation::getIntrinsicMatrix of a frame: the image is a scaled and cropped image of the camera. Needs the
     * camera's intrinsic matrix in the calibration; throws if it is missing.
     *
     * @param cameraId Camera to look up
     * @param intrinsics 3x3 intrinsic matrix of the image
     * @param width Width of the image
     * @param height Height of the image
     * @return The B-spline lens model of the camera in the image, if one is set
     */
    std::optional<BsplineCameraCalibration> getBsplineCameraCalibration(CameraBoardSocket cameraId,
                                                                        const std::array<std::array<float, 3>, 3>& intrinsics,
                                                                        int width,
                                                                        int height) const;

    /**
     * Remove the B-spline lens model of a camera. The other calibration data is unchanged.
     *
     * @param cameraId Camera whose lens model is removed
     */
    void clearBsplineCameraCalibration(CameraBoardSocket cameraId);

    /**
     * Write raw calibration/board data to json file.
     *
     * @param destPath  Full path to the json file in which raw calibration data will be stored
     * @return True on success, false otherwise
     */
    bool eepromToJsonFile(std::filesystem::path destPath) const;

    /**
     * Get JSON representation of calibration data
     *
     * @return JSON structure
     */
    nlohmann::json eepromToJson() const;

    /**
     * Set the Board Info object
     *
     * @param version Sets the version of the Calibration data(Current version is 6)
     * @param boardName Sets your board name.
     * @param boardRev set your board revision id.
     */
    void setBoardInfo(const std::string& boardName, const std::string& boardRev);

    /**
     * Set the Board Info object. Creates version 7 EEPROM data
     *
     * @param productName Sets product name (alias).
     * @param boardName Sets board name.
     * @param boardRev Sets board revision id.
     * @param boardConf Sets board configuration id.
     * @param hardwareConf Sets hardware configuration id.
     * @param batchName Deprecated and ignored. Pass an empty string; a nonempty value logs a warning.
     * @param batchTime Sets batch time (unix timestamp).
     * @param boardCustom Sets a custom board (Default empty string).
     */
    void setBoardInfo(const std::string& productName,
                      const std::string& boardName,
                      const std::string& boardRev,
                      const std::string& boardConf,
                      const std::string& hardwareConf,
                      const std::string& batchName,
                      uint64_t batchTime,
                      uint32_t boardOptions,
                      const std::string& boardCustom = "");

    /**
     * Set the Board Info object. Creates version 7 EEPROM data
     *
     * @param deviceName Sets device name.
     * @param productName Sets product name (alias).
     * @param boardName Sets board name.
     * @param boardRev Sets board revision id.
     * @param boardConf Sets board configuration id.
     * @param hardwareConf Sets hardware configuration id.
     * @param batchName Deprecated and ignored. Pass an empty string; a nonempty value logs a warning.
     * @param batchTime Sets batch time (unix timestamp).
     * @param boardCustom Sets a custom board (Default empty string).
     */
    void setBoardInfo(const std::string& deviceName,
                      const std::string& productName,
                      const std::string& boardName,
                      const std::string& boardRev,
                      const std::string& boardConf,
                      const std::string& hardwareConf,
                      const std::string& batchName,
                      uint64_t batchTime,
                      uint32_t boardOptions,
                      const std::string& boardCustom = "");

    /**
     * Set the deviceName which responses to getDeviceName of Device
     *
     * @param deviceName Sets device name.
     */
    void setDeviceName(const std::string& deviceName);

    /**
     * Set the productName which acts as alisas for users to identify the device
     *
     * @param productName Sets product name (alias).
     */

    void setProductName(const std::string& productName);

    /**
     * Set the Camera Intrinsics object
     *
     * @param cameraId CameraId of the camera for which Camera intrinsics are being loaded
     * @param intrinsics 3x3 intrinsics matrix
     * @param frameSize Represents the width and height of the image at which intrinsics are calculated.
     *
     * Matrix representation of intrinsic matrix
     * \f[ \text{Intrinsic Matrix} = \left [ \begin{matrix}
     *                                        f_x & 0 & c_x \\
     *                                        0 & f_y & c_y \\
     *                                        0 &  0  & 1
     *                                      \end{matrix} \right ] \f]
     *
     */
    void setCameraIntrinsics(CameraBoardSocket cameraId, const std::vector<std::vector<float>>& intrinsics, Size2f frameSize);

    /**
     * Set the Camera Intrinsics object
     *
     * @param cameraId CameraId of the camera for which Camera intrinsics are being loaded
     * @param intrinsics 3x3 intrinsics matrix
     * @param width Represents the width of the image at which intrinsics are calculated.
     * @param height Represents the height of the image at which intrinsics are calculated.
     *
     * Matrix representation of intrinsic matrix
     * \f[ \text{Intrinsic Matrix} = \left [ \begin{matrix}
     *                                        f_x & 0 & c_x \\
     *                                        0 & f_y & c_y \\
     *                                        0 &  0  & 1
     *                                      \end{matrix} \right ] \f]
     *
     */
    void setCameraIntrinsics(CameraBoardSocket cameraId, const std::vector<std::vector<float>>& intrinsics, int width, int height);

    /**
     * Set the Camera Intrinsics object
     *
     * @param cameraId CameraId of the camera for which Camera intrinsics are being loaded
     * @param intrinsics 3x3 intrinsics matrix
     * @param frameSize Represents the width and height of the image at which intrinsics are calculated.
     *
     * Matrix representation of intrinsic matrix
     * \f[ \text{Intrinsic Matrix} = \left [ \begin{matrix}
     *                                        f_x & 0 & c_x \\
     *                                        0 & f_y & c_y \\
     *                                        0 &  0  & 1
     *                                      \end{matrix} \right ] \f]
     *
     */
    void setCameraIntrinsics(CameraBoardSocket cameraId, const std::vector<std::vector<float>>& intrinsics, const std::tuple<int, int>& frameSize);

    /**
     * Sets the distortion Coefficients obtained from camera calibration
     *
     * @param cameraId Camera Id of the camera for which distortion coefficients are computed
     * @param distortionCoefficients Distortion Coefficients of the respective Camera.
     */
    void setDistortionCoefficients(CameraBoardSocket cameraId, std::vector<float> distortionCoefficients);

    /**
     * Set the Fov of the Camera
     *
     * @param cameraId Camera Id of the camera
     * @param hfov Horizontal fov of the camera from Camera Datasheet
     */
    void setFov(CameraBoardSocket cameraId, float hfov);

    /**
     * Sets the distortion Coefficients obtained from camera calibration
     *
     * @param cameraId Camera Id of the camera
     * @param lensPosition lens posiotion value of the camera at the time of calibration
     */
    void setLensPosition(CameraBoardSocket cameraId, uint8_t lensPosition);

    /**
     * Set the Camera Type object
     *
     * @param cameraId CameraId of the camera for which cameraModel Type is being updated.
     * @param cameraModel Type of the model the camera represents
     */
    void setCameraType(CameraBoardSocket cameraId, CameraModel cameraModel);

    /**
     * Set the Camera Extrinsics object
     *
     * Translation values are stored in the default CalibrationHandler length unit: centimeters (cm).
     *
     * @param srcCameraId Camera Id of the camera which will be considered as relative origin.
     * @param destCameraId Camera Id of the camera which will be considered as destination from srcCameraId.
     * @param rotationMatrix Rotation between srcCameraId and destCameraId origins.
     * @param translation Translation between srcCameraId and destCameraId origins, in centimeters (cm).
     * @param specTranslation Translation between srcCameraId and destCameraId origins from the design, in centimeters (cm).
     */
    void setCameraExtrinsics(CameraBoardSocket srcCameraId,
                             CameraBoardSocket destCameraId,
                             const std::vector<std::vector<float>>& rotationMatrix,
                             const std::vector<float>& translation,
                             const std::vector<float>& specTranslation = {0, 0, 0});

    /**
     * Overwrite the Camera Extrinsics object where the link already exists
     *
     * Translation values are stored in the default CalibrationHandler length unit: centimeters (cm).
     *
     * @param srcCameraId Camera Id of the camera which will be considered as relative origin.
     * @param destCameraId Camera Id of the camera which will be considered as destination from srcCameraId.
     * @param rotationMatrix Rotation between srcCameraId and destCameraId origins.
     * @param translation Translation between srcCameraId and destCameraId origins, in centimeters (cm).
     */
    void updateCameraExtrinsics(CameraBoardSocket srcCameraId,
                                CameraBoardSocket destCameraId,
                                const std::vector<std::vector<float>>& rotationMatrix,
                                const std::vector<float>& translation);
    /**
     * Set the Imu to Camera Extrinsics object
     *
     * Translation values are stored in the default CalibrationHandler length unit: centimeters (cm).
     *
     * @param destCameraId Camera Id of the camera which will be considered as destination from IMU.
     * @param rotationMatrix Rotation between srcCameraId and destCameraId origins.
     * @param translation Translation between IMU and destCameraId origins, in centimeters (cm).
     * @param specTranslation Translation between IMU and destCameraId origins from the design, in centimeters (cm).
     */

    void setImuExtrinsics(CameraBoardSocket destCameraId,
                          const std::vector<std::vector<float>>& rotationMatrix,
                          const std::vector<float>& translation,
                          const std::vector<float>& specTranslation = {0, 0, 0});

    /**
     * Set the Stereo Left Rectification object
     *
     * @param cameraId CameraId of the camera which will be used as left Camera of stereo Setup
     * @param rectifiedRotation Rectification rotation of the left camera required for feature matching
     *
     * Homography of the Left Rectification = Intrinsics_right * rectifiedRotation * inv(Intrinsics_left)
     */
    void setStereoLeft(CameraBoardSocket cameraId, const std::vector<std::vector<float>>& rectifiedRotation);

    /**
     * Set the Stereo Right Rectification object
     *
     * @param cameraId CameraId of the camera which will be used as left Camera of stereo Setup
     * @param rectifiedRotation Rectification rotation of the left camera required for feature matching
     *
     * Homography of the Right Rectification = Intrinsics_right * rectifiedRotation * inv(Intrinsics_right)
     */
    void setStereoRight(CameraBoardSocket cameraId, const std::vector<std::vector<float>>& rectifiedRotation);

    /**
     * Using left camera as the head it iterates over the camera extrinsics connection
     * to check if all the camera extrinsics are connected and no loop exists.
     *
     * @return true on proper connection with no loops.
     */
    bool validateCameraArray() const;

    /**
     * Set canonical accelerometer calibration [Q|b].
     *
     * @param calibration 3x4 matrix in the form [[q00, q01, q02, b0], [q10, q11, q12, b1], [q20, q21, q22, b2]]
     */
    void setAccelerometerCalibration(const std::vector<std::vector<float>>& calibration);

    /**
     * Set canonical gyroscope calibration [Q|b].
     *
     * @param calibration 3x4 matrix in the form [[q00, q01, q02, b0], [q10, q11, q12, b1], [q20, q21, q22, b2]]
     */
    void setGyroscopeCalibration(const std::vector<std::vector<float>>& calibration);

    /**
     * Set full IMU parameter payload.
     *
     * @param params noise + accelerometer + gyroscope calibration parameters
     */
    void setImuParameters(const ImuCalibrationParams& params);

    /**
     * Validate Calibration handler properties and how they are set, so there is no:
     *  - Cycling links
     *  - Missing links
     *  - Dangling connections
     *
     * @param throwOnError Throw runtime error on failture.
     *
     */
    void validateCalibrationHandler(bool throwOnError = true) const;

    /**
     * Get the lowest camera socket
     * @return the lowest camera socket
     */
    dai::CameraBoardSocket getCameraWithLowestId() const;

    /**
     * Get the Transformation matrix from the given camera to the coordinate system origin (one without extrinsics
     * and linked to CameraBoardSocket.AUTO).
     *
     * @param cameraId Camera Id of the camera for which the origin matrix is being calculated.
     * @param useSpecTranslation Enabling this bool uses the translation information from the board design data.
     * @param originSocket Output socket of the local calibration origin.
     * @return A transformation matrix which is 4x4 in homogeneous coordinate system.
     */
    std::vector<std::vector<float>> getExtrinsicsToOrigin(CameraBoardSocket cameraId, bool useSpecTranslation, CameraBoardSocket& originSocket) const;

   private:
    dai::EepromData eepromData;
    std::vector<std::vector<float>> computeExtrinsicMatrix(CameraBoardSocket srcCamera, CameraBoardSocket dstCamera, bool useSpecTranslation = false) const;
    bool checkExtrinsicsLink(CameraBoardSocket srcCamera, CameraBoardSocket dstCamera) const;
    bool checkSrcLinks(CameraBoardSocket headSocket) const;
    enum class ExtrinsicGraphError { None, CycleDetected, DanglingReference, DisconnectedGraph };
    struct ExtrinsicGraphValidationResult {
        ExtrinsicGraphError error = ExtrinsicGraphError::None;
        CameraBoardSocket at = CameraBoardSocket::AUTO;
        CameraBoardSocket to = CameraBoardSocket::AUTO;
    };
    ExtrinsicGraphValidationResult validateExtrinsicGraph() const;

    std::vector<std::vector<float>> getHousingToHousingOriginExtrinsics(const HousingCoordinateSystem housingCS,
                                                                        bool useSpecTranslation,
                                                                        CameraBoardSocket& originSocket,
                                                                        LengthUnit unit = LengthUnit::CENTIMETER) const;

    void setHousingToHousingOriginExtrinsics(std::vector<std::vector<float>> rotationMatrix,
                                             std::vector<float> translation,
                                             LengthUnit unit = LengthUnit::CENTIMETER);

    DEPTHAI_SERIALIZE_DECL(CalibrationHandler, eepromData);
    void scaleTranslationInPlace(std::vector<std::vector<float>>& mat, LengthUnit unit) const;
    void validateIntrinsicsMatrix(CameraBoardSocket cameraId) const;
    friend dai::node::DclUtils;

   protected:
    static constexpr LengthUnit eepromTranslationUnits = LengthUnit::CENTIMETER;
    LengthUnit getEepromTranslationUnits() const;
    friend DeviceBase;
    friend detail::StereoPairCalculator;

    /**
     * Get the angle in radians between the optical z-axes of two cameras.
     *
     * The angle is computed from the relative camera rotation matrix and
     * returned in the range [0, pi].
     *
     * @param cameraId1 first camera socket
     * @param cameraId2 second camera socket
     * @return angle in radians between the two camera z-axes
     */
    float getCameraZAxisAngle(CameraBoardSocket cameraId1, CameraBoardSocket cameraId2) const;
};

/**
 * CBACalibrationHandler is a single-camera calibration interface for
 * calibration data read from a CBA EEPROM.
 *
 * It preserves the underlying EepromData layout, including the cameraData map,
 * but camera-specific APIs use CameraBoardSocket::CBA as the logical
 * single-camera data key without requiring the caller to pass it again.
 *
 * @warning Experimental feature. This API might change or be removed in a future release.
 */
class CBACalibrationHandler : private CalibrationHandler {
   public:
    CBACalibrationHandler();
    explicit CBACalibrationHandler(const EepromData& eepromData, std::optional<bool> validateCalibration = std::nullopt);

    static CBACalibrationHandler fromJson(const nlohmann::json& eepromDataJson, std::optional<bool> validateCalibration = std::nullopt);

    using CalibrationHandler::eepromToJson;
    using CalibrationHandler::eepromToJsonFile;
    using CalibrationHandler::getEepromData;
    using CalibrationHandler::hasCalibrationData;
    using CalibrationHandler::validateCalibrationHandler;

    bool hasCameraCalibration() const;

    std::vector<std::vector<float>> getCameraIntrinsics(int resizeWidth = -1,
                                                        int resizeHeight = -1,
                                                        Point2f topLeftPixelId = Point2f(),
                                                        Point2f bottomRightPixelId = Point2f(),
                                                        bool keepAspectRatio = true) const;
    std::vector<std::vector<float>> getCameraIntrinsics(Size2f destShape,
                                                        Point2f topLeftPixelId = Point2f(),
                                                        Point2f bottomRightPixelId = Point2f(),
                                                        bool keepAspectRatio = true) const;
    std::vector<std::vector<float>> getCameraIntrinsics(const std::tuple<int, int>& destShape,
                                                        Point2f topLeftPixelId = Point2f(),
                                                        Point2f bottomRightPixelId = Point2f(),
                                                        bool keepAspectRatio = true) const;
    std::tuple<std::vector<std::vector<float>>, int, int> getDefaultIntrinsics() const;
    uint32_t getSourceHeight() const;
    uint32_t getSourceWidth() const;
    std::vector<float> getDistortionCoefficients() const;
    float getFov(bool useSpec = true) const;
    uint8_t getLensPosition() const;
    CameraModel getDistortionModel() const;

    void setCameraIntrinsics(const std::vector<std::vector<float>>& intrinsics, Size2f frameSize);
    void setCameraIntrinsics(const std::vector<std::vector<float>>& intrinsics, int width, int height);
    void setCameraIntrinsics(const std::vector<std::vector<float>>& intrinsics, const std::tuple<int, int>& frameSize);
    void setDistortionCoefficients(const std::vector<float>& distortionCoefficients);
    void setFov(float hfov);
    void setLensPosition(uint8_t lensPosition);
    void setCameraType(CameraModel cameraModel);

   private:
    static constexpr CameraBoardSocket cameraDataSocket = CameraBoardSocket::CBA;
};

}  // namespace dai
