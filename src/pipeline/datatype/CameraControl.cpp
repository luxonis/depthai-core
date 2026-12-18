#include "depthai/pipeline/datatype/CameraControl.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "depthai/common/RotatedRect.hpp"

namespace dai {

namespace {
CameraControl::RegionParams sourceRegion(const Rect& rect, const ImgTransformation& transformation) {
    if(rect.empty()) {
        throw std::invalid_argument("Cannot map an empty region");
    }
    const auto [width, height] = transformation.getSize();
    const auto [sourceWidth, sourceHeight] = transformation.getSourceSize();
    if(width == 0 || height == 0 || sourceWidth == 0 || sourceHeight == 0) {
        throw std::invalid_argument("Cannot map a region through a transformation without a frame and source size");
    }
    const RotatedRect inFrame = RotatedRect(rect).denormalize(static_cast<unsigned int>(width), static_cast<unsigned int>(height));
    const auto [minX, minY, maxX, maxY] = transformation.invTransformRect(inFrame).getOuterRect();
    constexpr float slack = 1e-3f;  // Mapped corners land a rounding error off whole pixels; do not widen the region for it
    const auto clampTo = [](float value, size_t size) {
        return std::clamp(value, 0.0f, static_cast<float>(std::min<size_t>(size, std::numeric_limits<uint16_t>::max())));
    };
    const float x0 = clampTo(std::floor(minX + slack), sourceWidth);
    const float y0 = clampTo(std::floor(minY + slack), sourceHeight);
    const float x1 = clampTo(std::ceil(maxX - slack), sourceWidth);
    const float y1 = clampTo(std::ceil(maxY - slack), sourceHeight);
    if(x1 <= x0 || y1 <= y0) {
        throw std::invalid_argument("Region lies outside the source frame of its transformation");
    }
    CameraControl::RegionParams region{};
    region.x = static_cast<uint16_t>(x0);
    region.y = static_cast<uint16_t>(y0);
    region.width = static_cast<uint16_t>(x1 - x0);
    region.height = static_cast<uint16_t>(y1 - y0);
    return region;
}
}  // namespace

CameraControl& CameraControl::setCaptureStill(bool capture) {
    setCommand(Command::STILL_CAPTURE, capture);
    return *this;
}

CameraControl& CameraControl::setStartStreaming() {
    setCommand(Command::START_STREAM);
    return *this;
}
CameraControl& CameraControl::setStopStreaming() {
    setCommand(Command::STOP_STREAM);
    return *this;
}
CameraControl& CameraControl::setExternalTrigger(int numFramesBurst, int numFramesDiscard) {
    setCommand(Command::EXTERNAL_TRIGGER);
    lowPowerNumFramesBurst = numFramesBurst;
    lowPowerNumFramesDiscard = numFramesDiscard;
    return *this;
}

CameraControl& CameraControl::setFrameSyncMode(FrameSyncMode mode) {
    setCommand(Command::FRAME_SYNC);
    frameSyncMode = mode;
    return *this;
}

CameraControl& CameraControl::setStrobeSensor(int activeLevel) {
    setCommand(Command::STROBE_CONFIG);
    strobeConfig.enable = true;
    strobeConfig.activeLevel = activeLevel;
    strobeConfig.gpioNumber = -1;
    return *this;
}

CameraControl& CameraControl::setStrobeExternal(int gpioNumber, int activeLevel) {
    setCommand(Command::STROBE_CONFIG);
    strobeConfig.enable = true;
    strobeConfig.activeLevel = activeLevel;
    strobeConfig.gpioNumber = gpioNumber;
    return *this;
}

CameraControl& CameraControl::setStrobeDisable() {
    setCommand(Command::STROBE_CONFIG);
    strobeConfig.enable = false;
    return *this;
}

CameraControl& CameraControl::setAutoFocusMode(AutoFocusMode mode) {
    setCommand(Command::AF_MODE);
    autoFocusMode = mode;
    return *this;
}
CameraControl& CameraControl::setAutoFocusTrigger() {
    setCommand(Command::AF_TRIGGER);
    return *this;
}
CameraControl& CameraControl::setAutoFocusLensRange(int infinityPosition, int macroPosition) {
    setCommand(Command::AF_LENS_RANGE);
    lensPosAutoInfinity = infinityPosition;
    lensPosAutoMacro = macroPosition;
    return *this;
}
CameraControl& CameraControl::setAutoFocusMethod(AutoFocusMethod method) {
    setCommand(Command::AF_METHOD);
    autoFocusMethod = method;
    return *this;
}
CameraControl& CameraControl::setAutoFocusResponsiveRefocus(float responsiveness) {
    setCommand(Command::AF_RESPONSIVE_REFOCUS);
    autoFocusResponsiveRefocus = responsiveness;
    return *this;
}
CameraControl& CameraControl::setAutoFocusContrastRefocus(float responsiveness) {
    setCommand(Command::AF_CONTRAST_REFOCUS);
    autoFocusContrastRefocus = responsiveness;
    return *this;
}
CameraControl& CameraControl::setAutoFocusImu(bool enable) {
    setCommand(Command::AF_IMU);
    autoFocusImu = enable;
    return *this;
}
CameraControl& CameraControl::setAutoFocusPdafOffsetLearning(bool enable) {
    setCommand(Command::AF_PDAF_OFFSET_LEARNING);
    autoFocusPdafOffsetLearning = enable;
    return *this;
}
CameraControl& CameraControl::setAutoFocusRegion(uint16_t startX, uint16_t startY, uint16_t width, uint16_t height) {
    setCommand(Command::AF_REGION);
    afRegion.x = startX;
    afRegion.y = startY;
    afRegion.width = width;
    afRegion.height = height;
    afRegion.priority = 1;  // TODO
    return *this;
}
CameraControl& CameraControl::setAutoFocusRegion(const Rect& rect, const ImgTransformation& transformation) {
    const auto region = sourceRegion(rect, transformation);
    return setAutoFocusRegion(region.x, region.y, region.width, region.height);
}

CameraControl& CameraControl::setManualFocus(uint8_t lensPosition) {
    setCommand(Command::MOVE_LENS);
    this->lensPosition = lensPosition;
    return *this;
}

CameraControl& CameraControl::setManualFocusRaw(float lensPositionRaw) {
    setCommand(Command::MOVE_LENS_RAW);
    this->lensPositionRaw = lensPositionRaw;
    return *this;
}

CameraControl& CameraControl::setAutoExposureEnable() {
    setCommand(Command::AE_AUTO);
    return *this;
}
CameraControl& CameraControl::setAutoExposureLock(bool lock) {
    setCommand(Command::AE_LOCK);
    aeLockMode = lock;
    return *this;
}
CameraControl& CameraControl::setAutoExposureRegion(uint16_t startX, uint16_t startY, uint16_t width, uint16_t height) {
    setCommand(Command::AE_REGION);
    aeRegion.x = startX;
    aeRegion.y = startY;
    aeRegion.width = width;
    aeRegion.height = height;
    aeRegion.priority = 1;  // TODO
    return *this;
}
CameraControl& CameraControl::setAutoExposureRegion(const Rect& rect, const ImgTransformation& transformation) {
    const auto region = sourceRegion(rect, transformation);
    return setAutoExposureRegion(region.x, region.y, region.width, region.height);
}
CameraControl& CameraControl::setAutoExposureCompensation(int compensation) {
    setCommand(Command::EXPOSURE_COMPENSATION);
    expCompensation = compensation;
    return *this;
}
CameraControl& CameraControl::setAutoExposureLimit(uint32_t maxExposureTimeUs) {
    setCommand(CameraControl::Command::AE_TARGET_FPS_RANGE);
    this->aeMaxExposureTimeUs = maxExposureTimeUs;
    return *this;
}
CameraControl& CameraControl::setAutoExposureLimit(std::chrono::microseconds maxExposureTime) {
    return setAutoExposureLimit(maxExposureTime.count());
}
CameraControl& CameraControl::setAutoExposureMaxISO(uint32_t aeMaxISO) {
    setCommand(CameraControl::Command::AE_MAX_ISO);
    this->aeMaxISO = aeMaxISO;
    return *this;
}
CameraControl& CameraControl::setAntiBandingMode(AntiBandingMode mode) {
    setCommand(Command::ANTIBANDING_MODE);
    antiBandingMode = mode;
    return *this;
}
CameraControl& CameraControl::setManualExposure(uint32_t exposureTimeUs, uint32_t sensitivityIso) {
    setCommand(Command::AE_MANUAL);
    expManual.exposureTimeUs = exposureTimeUs;
    expManual.sensitivityIso = sensitivityIso;
    expManual.frameDurationUs = 0;  // TODO
    return *this;
}

CameraControl& CameraControl::setManualExposure(std::chrono::microseconds exposureTime, uint32_t sensitivityIso) {
    return setManualExposure(exposureTime.count(), sensitivityIso);
}

CameraControl& CameraControl::setAutoWhiteBalanceMode(AutoWhiteBalanceMode mode) {
    setCommand(Command::AWB_MODE);
    awbMode = mode;
    return *this;
}
CameraControl& CameraControl::setAutoWhiteBalanceLock(bool lock) {
    setCommand(Command::AWB_LOCK);
    awbLockMode = lock;
    return *this;
}
CameraControl& CameraControl::setManualWhiteBalance(int colorTemperatureK) {
    setCommand(Command::WB_COLOR_TEMP);
    wbColorTemp = colorTemperatureK;
    return *this;
}

CameraControl& CameraControl::setBrightness(int value) {
    setCommand(Command::BRIGHTNESS);
    brightness = value;
    return *this;
}
CameraControl& CameraControl::setContrast(int value) {
    setCommand(Command::CONTRAST);
    contrast = value;
    return *this;
}
CameraControl& CameraControl::setSaturation(int value) {
    setCommand(Command::SATURATION);
    saturation = value;
    return *this;
}
CameraControl& CameraControl::setSharpness(int value) {
    setCommand(Command::SHARPNESS);
    sharpness = value;
    return *this;
}
CameraControl& CameraControl::setLumaDenoise(int value) {
    setCommand(Command::LUMA_DENOISE);
    lumaDenoise = value;
    return *this;
}
CameraControl& CameraControl::setChromaDenoise(int value) {
    setCommand(Command::CHROMA_DENOISE);
    chromaDenoise = value;
    return *this;
}
CameraControl& CameraControl::setSceneMode(SceneMode mode) {
    setCommand(Command::SCENE_MODE);
    sceneMode = mode;
    return *this;
}
CameraControl& CameraControl::setEffectMode(EffectMode mode) {
    setCommand(Command::EFFECT_MODE);
    effectMode = mode;
    return *this;
}
CameraControl& CameraControl::setControlMode(ControlMode mode) {
    setCommand(CameraControl::Command::CONTROL_MODE);
    controlMode = mode;
    return *this;
}
CameraControl& CameraControl::setHdr(bool enable) {
    setCommand(CameraControl::Command::HDR);
    enableHdr = enable;
    return *this;
}
CameraControl& CameraControl::setCaptureIntent(CaptureIntent mode) {
    setCommand(CameraControl::Command::CAPTURE_INTENT);
    captureIntent = mode;
    return *this;
}

CameraControl& CameraControl::setMisc(std::string control, std::string value) {
    miscControls.push_back(std::make_pair(control, value));
    return *this;
}
CameraControl& CameraControl::setMisc(const std::string& control, int value) {
    return setMisc(control, std::to_string(value));
}
CameraControl& CameraControl::setMisc(const std::string& control, float value) {
    return setMisc(control, std::to_string(value));
}
void CameraControl::clearMiscControls() {
    miscControls.clear();
}
std::vector<std::pair<std::string, std::string>> CameraControl::getMiscControls() const {
    return miscControls;
}

bool CameraControl::getCaptureStill() const {
    return getCommand(Command::STILL_CAPTURE);
}

bool CameraControl::getHdr() const {
    return enableHdr;
}

std::chrono::microseconds CameraControl::getExposureTime() const {
    return std::chrono::microseconds(expManual.exposureTimeUs);
}

int CameraControl::getSensitivity() const {
    return expManual.sensitivityIso;
}

int CameraControl::getLensPosition() const {
    return lensPosition;
}

CameraControl::~CameraControl() = default;

void CameraControl::serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const {
    metadata = utility::serialize(*this);
    datatype = DatatypeEnum::CameraControl;
};

float CameraControl::getLensPositionRaw() const {
    return lensPositionRaw;
}

}  // namespace dai
