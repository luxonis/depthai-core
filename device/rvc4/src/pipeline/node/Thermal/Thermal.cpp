#include "Thermal.hpp"

#include <spdlog/fmt/fmt.h>

#include <algorithm>
#include <chrono>
#include <optional>
#include <stdexcept>
#include <utility>

#include "Timesync.hpp"
#include "camera/SeekEagle.hpp"
#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "pipeline/MultiDeviceCalibrationStore.hpp"
#include "pipeline/node/ImgTransformationUtils.hpp"
#include "utilities/CameraDiscovery.hpp"
#include "utilities/ClockOffset.hpp"
#include "utilities/OSUtils.hpp"

extern std::string getSerialNumber();

namespace dai {
namespace gate {

void Thermal::buildStage2() {
    socket = properties.boardSocket;
    if(socket == CameraBoardSocket::AUTO) {
        for(const auto& features : CameraDiscovery::getInstance().getConnectedCameraFeatures()) {
            if(isThermalSensor(features)) {
                socket = features.socket;
                break;
            }
        }
        if(socket == CameraBoardSocket::AUTO) throw std::invalid_argument("No thermal camera connected");
    }
    const auto cam = CameraDiscovery::getInstance().getCameraDescription("", socket);
    const auto features = CameraDiscovery::getInstance().getCameraFeatures("", socket);
    if(cam.id == -1 || !isThermalSensor(features) || features.configs.empty()) {
        throw std::invalid_argument(fmt::format("No thermal camera on socket {}", dai::toString(socket)));
    }
    const bool temperatureOut = !temperature.getConnections().empty();
    const bool colorOut = !color.getConnections().empty();
    const bool rawOut = !raw.getConnections().empty();
    if(!temperatureOut && !colorOut && !rawOut) {
        logger->warn("Thermal node on socket {} has no output linked, the camera is not started", dai::toString(socket));
        return;
    }
    const auto& mode = features.configs[0];
    logger->info("Thermal node on socket {}: {}, {}x{} wire frames", dai::toString(socket), features.sensorName, mode.width, mode.height);
    if(properties.fps != ThermalProperties{}.fps) {
        logger->warn("Thermal node on socket {}: fps {} is not used, the Seek Eagle runs at its own frame rate", dai::toString(socket), properties.fps);
    }
    dai::CameraProperties cameraProperties;
    cameraProperties.boardSocket = socket;
    cameraSensor = std::make_unique<CameraSensor>(
        cam,
        0,
        mode.maxFps,
        LUX_SC_CAMERA_FSYNC_NONE,
        CameraImageOrientation::AUTO,
        cameraProperties,
        getParentPipeline().getEepromData(),
        [this](CameraSensor::FrameCallbackArgs args) { sendFrame(std::move(args)); },
        logger);
    cameraSensor->setupRawOutput();
    seek_eagle::setup(socket, temperatureOut, colorOut, rawOut, properties.initialConfig);
}

void Thermal::buildStage3() {
    if(cameraSensor) cameraSensor->build(dai::CameraSensorType::THERMAL);
}

void Thermal::sendFrame(CameraSensor::FrameCallbackArgs args) {
    using namespace std::chrono;
    auto pipeline = getParentPipeline();
    auto& multiDevice = MultiDeviceCalibrationStore::getInstance();
    const auto eepromId = pipeline.getEepromId();
    if(transformationSize != std::make_pair(args.width, args.height) || eepromId != transformationEepromId
       || multiDevice.getGeneration() != multiDeviceGeneration) {
        const auto snapshot = multiDevice.get();
        ImgTransformation local(args.width, args.height);
        if(pipeline.isCalibrationDataAvailable()) {
            const auto calib = pipeline.getCalibrationData();
            if(calib.getEepromData().cameraData.count(socket) > 0) {
                try {
                    local = getCalibratedTransformation(calib, socket, args.width, args.height, logger);
                } catch(const std::exception& e) {
                    logger->warn("Thermal node on socket {}: invalid calibration data, so Align can't align its frames: {}", dai::toString(socket), e.what());
                }
            } else if(!std::exchange(warnedForNoCalibration, true)) {
                logger->warn("Thermal node on socket {}: the device calibration has no data for this socket, so Align can't align its frames",
                             dai::toString(socket));
            }
        }
        warnedForMultiDeviceMismatch = false;
        transformation = prepareMultiDeviceTransformation(std::move(local), deviceId, snapshot.handler.get(), warnedForMultiDeviceMismatch, logger);
        transformationSize = {args.width, args.height};
        transformationEepromId = eepromId;
        multiDeviceGeneration = snapshot.generation;
    }

    if(args.sequenceNumber != timestamps.seq) {
        const nanoseconds qtimer = seconds(args.ts.sec) + nanoseconds(args.ts.nsec);
        timestamps.seq = args.sequenceNumber;
        timestamps.system.reset();
        if(getOSVersion() >= dai::Version(1, 21, 0)) {
            timestamps.device = qtimer + SteadyToQTimerOffset::instance().offset();
            timestamps.system = qtimer + SystemToQTimerOffset::instance().offset();
        } else {
            timestamps.device = qtimer + SteadyToRawOffset::instance().offset();
        }
        const auto offset = Timesync::getDefaultSynchronizedOffset();
        timestamps.host = timestamps.device + seconds(offset.tv_sec) + nanoseconds(offset.tv_nsec);
    }

    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(args.format == "GRAYF16" ? dai::ImgFrame::Type::GRAYF16
                   : args.format == "RAW16" ? dai::ImgFrame::Type::RAW16
                   : args.format == "NV12"  ? dai::ImgFrame::Type::NV12
                                            : dai::ImgFrame::Type::YUV422i);
    frame->setWidth(args.width);
    frame->setHeight(args.height);
    frame->setSourceSize(args.width, args.height);
    frame->setInstanceNum(static_cast<unsigned int>(socket));
    frame->cam = args.cam;
    frame->fb.stride = args.wstride;
    if(args.format == "NV12") frame->fb.p2Offset = frame->fb.p3Offset = static_cast<unsigned int>(args.wstride * args.height);
    frame->setSequenceNum(args.sequenceNumber);
    frame->setTimestampDevice(time_point<steady_clock, steady_clock::duration>{duration_cast<steady_clock::duration>(timestamps.device)});
    frame->setTimestamp(time_point<steady_clock, steady_clock::duration>{duration_cast<steady_clock::duration>(timestamps.host)});
    if(timestamps.system) {
        frame->setTimestampSystem(time_point<system_clock, system_clock::duration>{duration_cast<system_clock::duration>(*timestamps.system)});
    }
    frame->transformation = transformation;
    if(args.flipHorizontal) frame->transformation.addFlipHorizontal();
    if(args.flipVertical) frame->transformation.addFlipVertical();
    frame->data = args.data;

    auto& out = args.output == "temperature" ? temperature : args.output == "raw" ? raw : color;
    if(!out.trySend(frame)) logger->trace("Thermal: {} output full, frame {} dropped", args.output, args.sequenceNumber);
}

void Thermal::run() {
    const auto serialNumber = getSerialNumber();
    if(!serialNumber.empty() && serialNumber != "xlink-server") deviceId = serialNumber;
    if(cameraSensor) cameraSensor->run();
    while(isRunning()) {
        bool timedOut = false;
        auto config = inputConfig.get<ThermalConfig>(std::chrono::milliseconds(200), timedOut);
        if(!timedOut && config && cameraSensor) seek_eagle::configure(socket, *config);
    }
}

void Thermal::stop() {
    ThreadedNode::stop();
    if(cameraSensor) cameraSensor->stop();
}

}  // namespace gate
}  // namespace dai
