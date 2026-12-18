#!/usr/bin/env python3
"""Stability test: one device runs a heavy pipeline for hours or days.

scripts/hil/run_hil_stability.sh runs it on a HIL testbed; DEPTHAI_PLATFORM and
DEPTHAI_PROTOCOL select the device. The run has two phases:

- Boot-cycle phase (RVC2 by default, see BOOT_CYCLE_HOURS_DEFAULT): the device is
  opened, a camera + IMU pipeline is started, and the device is closed again, over
  and over. Every boot must stream IMU data and camera frames within a few seconds,
  with the same IMU detected and no IMU error logged. This is where the RVC2 IMU
  startup races showed up ("IMU driver failed with error code 1", no IMU data).
- Soak phase: the full pipeline (cameras, stereo, detection network, encoders,
  feature and object trackers, IMU) streams until the timeout. Every stream must
  keep its rate, the IMU must keep its report rate with monotonic timestamps, no
  node may die, and the device memory must not grow after the warm-up.

The run passes when it reaches the timeout; it fails at the first check that
fails. The last line of the log says which.
"""
import argparse
import datetime
import math
import sys
import threading
import time
import traceback
from typing import Dict, List, Optional, Tuple

import depthai as dai

LOG_INTERVAL_SECONDS = 60
MEMORY_LEAK_WARMUP_SECONDS = 60 * 60
MEMORY_LEAK_DETECTION_THRESHOLD = 1.05
REPORT_TIMEOUT = datetime.timedelta(minutes=1)
# A stream with no benchmark report for this many timeouts in a row fails the run: its node died. The streams are
# waited on in turn, so this also fails the run after this many timeouts in a row across streams: the pipeline stalled
MAX_CONSECUTIVE_REPORT_TIMEOUTS = 3
# RVC2: this many memory samples in a row without a new SystemInformation message fail the run
MAX_CONSECUTIVE_EMPTY_MEMORY_SAMPLES = 3

# Hours of boot cycles before the soak; platforms that are not listed go straight to the soak
BOOT_CYCLE_HOURS_DEFAULT = {dai.Platform.RVC2: 2.0}
BOOT_FIRST_MESSAGE_TIMEOUT = datetime.timedelta(seconds=5)
DEVICE_REOPEN_TIMEOUT_SECONDS = 60.0
BOOT_IMU_RATE_HZ = 200

# IMU checks of the soak (RVC2: the IMU is checked on the host; RVC4 keeps its BenchmarkIn report).
# The accelerometer + gyroscope rate by IMU name. The BMI270 driver of the RVC2 firmware reads one sample per
# data-ready interrupt and drops the interrupts that queue up behind a read, so at 400 Hz it delivers about 250 Hz
SOAK_IMU_RATE_HZ = {"BNO086": 400, "BMI270": 200}
SOAK_IMU_RATE_HZ_DEFAULT = 400
# RVC2: samples per IMU message. One message per sample (400/s) saturates LeonCSS on a PoE device next to the pipeline
SOAK_IMU_BATCH_REPORTS = 10
# A loaded PoE device delivers about 97 % of the rate (XLink and LeonCSS are saturated); half the rate is the known failure mode
IMU_MIN_RATE_FRACTION = 0.85
IMU_MAX_GAP_SECONDS = 0.25
IMU_MAX_BACKWARDS_STEPS_PER_MINUTE = 1.0
# Device timestamp to host arrival, averaged over a log interval: about 17 ms over USB and 35 ms on a loaded PoE device.
# A backlog on XLink or on the host shows as a multiple of that
IMU_MAX_AVERAGE_LATENCY_SECONDS = 0.25

BOOT_SCRIPT = """
while True:
    frame = node.inputs['in'].get()
    node.outputs['out'].send(frame)
"""


class StabilityFailure(RuntimeError):
    pass


def device_lost_failure(context: str, errors: List[str]) -> StabilityFailure:
    # scripts/hil/run_hil_stability.sh disables the reconnection (DEPTHAI_RECONNECT_TIMEOUT=0), so a lost device ends the run
    return StabilityFailure(
        f"The device connection was lost {context}. A firmware crash logs 'FW crashed' and the path of its crash dump above. "
        f"Device errors: {errors}"
    )


def calculate_latency_jitter(latencies: List[float]) -> float:
    """
    Returns jitter in seconds, defined as stddev of per-message latency.
    """
    if len(latencies) < 2:
        return 0.0

    mean_latency = sum(latencies) / len(latencies)
    variance = sum((latency - mean_latency) ** 2 for latency in latencies) / len(latencies)
    return math.sqrt(variance)


def now_string() -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())


class DeviceLogs:
    """Collects the device's error logs. The callback runs on the device's log thread."""

    def __init__(self, device: dai.Device):
        self._lock = threading.Lock()
        self._errors: List[str] = []
        device.setLogLevel(dai.LogLevel.WARN)
        device.addLogCallback(self._onLog)

    def _onLog(self, message: dai.LogMessage):
        if message.level in (dai.LogLevel.ERR, dai.LogLevel.CRITICAL):
            with self._lock:
                self._errors.append(f"[{message.nodeIdName}] {message.payload}")

    def take(self) -> List[str]:
        with self._lock:
            errors, self._errors = self._errors, []
        return errors


def check_device_errors(errors: List[str], context: str):
    """An IMU error or a node that died fails the run; other errors are printed."""
    for error in errors:
        if "IMU" in error.split("]")[0]:
            raise StabilityFailure(f"{context}: IMU error logged by the device: {error}")
        if "threw exception" in error:
            raise StabilityFailure(f"{context}: a node died: {error}")
        print(f"Device error log ({context}): {error}", flush=True)


class ImuStats:
    """Counts IMU reports and checks their device timestamps. The callback runs on the queue's thread."""

    SENSORS = ("accelerometer", "gyroscope")

    def __init__(self):
        self._lock = threading.Lock()
        self._lastDeviceTimestamp: Dict[str, datetime.timedelta] = {}
        self._resetInterval()

    def _resetInterval(self):
        self.reports = {sensor: 0 for sensor in self.SENSORS}
        self.maxGap = {sensor: 0.0 for sensor in self.SENSORS}
        self.backwards = {sensor: 0 for sensor in self.SENSORS}
        self.latencySum = 0.0
        self.latencyMax = 0.0
        self.latencyCount = 0
        self.intervalStart = time.monotonic()

    def onMessage(self, imuData: dai.ADatatype):
        if not isinstance(imuData, dai.IMUData):
            return
        now = dai.Clock.now()
        with self._lock:
            for packet in imuData.packets:
                for sensor, report in (("accelerometer", packet.acceleroMeter), ("gyroscope", packet.gyroscope)):
                    timestamp = report.getTimestampDevice()
                    last = self._lastDeviceTimestamp.get(sensor)
                    if last is not None:
                        gap = (timestamp - last).total_seconds()
                        if gap < 0:
                            self.backwards[sensor] += 1
                        elif gap > self.maxGap[sensor]:
                            self.maxGap[sensor] = gap
                    self._lastDeviceTimestamp[sensor] = timestamp
                    self.reports[sensor] += 1
                latency = (now - packet.acceleroMeter.getTimestamp()).total_seconds()
                self.latencySum += latency
                self.latencyMax = max(self.latencyMax, latency)
                self.latencyCount += 1

    def reset(self):
        with self._lock:
            self._resetInterval()

    def intervalSeconds(self) -> float:
        return time.monotonic() - self.intervalStart

    def evaluate(self, configuredRateHz: int) -> str:
        """Returns the summary of the interval and resets it; raises when a check fails."""
        with self._lock:
            elapsed = max(time.monotonic() - self.intervalStart, 1e-3)
            rates = {sensor: self.reports[sensor] / elapsed for sensor in self.SENSORS}
            maxGap = dict(self.maxGap)
            backwards = dict(self.backwards)
            averageLatency = self.latencySum / self.latencyCount if self.latencyCount else float("nan")
            maxLatency = self.latencyMax
            self._resetInterval()

        summary = (
            f"IMU rate(accel/gyro): {rates['accelerometer']:.1f}/{rates['gyroscope']:.1f} Hz of {configuredRateHz} Hz, "
            f"latency(avg/max): {averageLatency * 1000.0:.2f}/{maxLatency * 1000.0:.2f} ms, "
            f"max timestamp gap(accel/gyro): {maxGap['accelerometer'] * 1000.0:.1f}/{maxGap['gyroscope'] * 1000.0:.1f} ms, "
            f"backwards timestamps(accel/gyro): {backwards['accelerometer']}/{backwards['gyroscope']} in {elapsed:.0f} s"
        )
        for sensor in self.SENSORS:
            if rates[sensor] < IMU_MIN_RATE_FRACTION * configuredRateHz:
                raise StabilityFailure(f"IMU {sensor} rate dropped to {rates[sensor]:.1f} Hz ({configuredRateHz} Hz configured). {summary}")
            if maxGap[sensor] > IMU_MAX_GAP_SECONDS:
                raise StabilityFailure(f"IMU {sensor} timestamps have a gap of {maxGap[sensor] * 1000.0:.0f} ms. {summary}")
            if backwards[sensor] > IMU_MAX_BACKWARDS_STEPS_PER_MINUTE * elapsed / 60.0:
                raise StabilityFailure(f"IMU {sensor} timestamps went backwards {backwards[sensor]} times in {elapsed:.0f} s. {summary}")
        if averageLatency > IMU_MAX_AVERAGE_LATENCY_SECONDS:
            raise StabilityFailure(f"IMU average latency rose to {averageLatency * 1000.0:.0f} ms. {summary}")
        return summary


def evaluate_imu_interval(imuStats: Optional[ImuStats], imuRateHz: int):
    """Checks the IMU over the interval since the last check, once the interval is long enough for a rate"""
    if imuStats is not None and imuStats.intervalSeconds() >= LOG_INTERVAL_SECONDS / 2:
        print(f"{imuStats.evaluate(imuRateHz)}. Current time: {now_string()}", flush=True)


class MemorySampler:
    """RVC4: the depthai-device process memory. RVC2: the device's memory through a SystemLogger node."""

    def __init__(self, pipeline: dai.Pipeline, device: dai.Device, platform: dai.Platform):
        self._device = device
        self._platform = platform
        self._queue = None
        self._latest: Optional[dai.SystemInformation] = None
        self._emptySamples = 0
        if platform == dai.Platform.RVC2:
            systemLogger = pipeline.create(dai.node.SystemLogger)
            systemLogger.setRate(1)
            self._queue = systemLogger.out.createOutputQueue(maxSize=4, blocking=False)

    def sample(self) -> Tuple[Dict[str, int], str]:
        """Returns the watched values in kB, and a line to print."""
        if self._platform != dai.Platform.RVC2:
            usage = self._device.getProcessMemoryUsage()
            return {"depthai-device process": usage}, f"Memory used by depthai-device process: {usage} kB"
        messages = [message for message in self._queue.tryGetAll() if isinstance(message, dai.SystemInformation)]
        if messages:
            self._latest = messages[-1]
            self._emptySamples = 0
        else:
            self._emptySamples += 1
            if self._emptySamples >= MAX_CONSECUTIVE_EMPTY_MEMORY_SAMPLES:
                raise StabilityFailure(f"No SystemInformation message from the device for {self._emptySamples} samples: the SystemLogger node stopped")
        info = self._latest
        if info is None:
            raise StabilityFailure("No SystemInformation message from the device")
        values = {
            "DDR": info.ddrMemoryUsage.used // 1024,
            "CMX": info.cmxMemoryUsage.used // 1024,
            "LeonCSS heap": info.leonCssMemoryUsage.used // 1024,
            "LeonMSS heap": info.leonMssMemoryUsage.used // 1024,
        }
        line = (
            f"Memory used: DDR {values['DDR']}/{info.ddrMemoryUsage.total // 1024} kB, CMX {values['CMX']}/{info.cmxMemoryUsage.total // 1024} kB, "
            f"LeonCSS heap {values['LeonCSS heap']}/{info.leonCssMemoryUsage.total // 1024} kB, "
            f"LeonMSS heap {values['LeonMSS heap']}/{info.leonMssMemoryUsage.total // 1024} kB, "
            f"CPU(CSS/MSS): {info.leonCssCpuUsage.average * 100.0:.0f}/{info.leonMssCpuUsage.average * 100.0:.0f} %, "
            f"chip temperature: {info.chipTemperature.average:.1f} C"
        )
        return values, line


def soak_imu_rate(imuName: str) -> int:
    return SOAK_IMU_RATE_HZ.get(imuName, SOAK_IMU_RATE_HZ_DEFAULT)


def open_device(deviceId: str) -> dai.Device:
    """Opens the device again after it was closed. A PoE device is in use for a few seconds while it reboots."""
    deadline = time.monotonic() + DEVICE_REOPEN_TIMEOUT_SECONDS
    lastError = "device not found"
    while True:
        for info in dai.Device.getAllAvailableDevices():
            if info.deviceId == deviceId and info.status == dai.XLinkError_t.X_LINK_SUCCESS:
                try:
                    return dai.Device(info)
                except RuntimeError as e:
                    lastError = str(e)
        if time.monotonic() > deadline:
            raise StabilityFailure(f"Device {deviceId} was not available again within {DEVICE_REOPEN_TIMEOUT_SECONDS:.0f} s ({lastError})")
        time.sleep(0.5)


# BenchmarkIn node id -> the output it measures, so a device log line such as "[XLinkOut(37)] ..." can be attributed to a stream
BENCHMARK_SOURCES: Dict[int, str] = {}


def add_benchmark(pipeline: dai.Pipeline, output: dai.Node.Output, reportEveryNMessages: int, attachLatencies: bool = True) -> dai.MessageQueue:
    benchmark = pipeline.create(dai.node.BenchmarkIn)
    source = output.getParent()
    BENCHMARK_SOURCES[benchmark.id] = f"{source.getName()}({source.id}).{output.getName()}"
    benchmark.logReportsAsWarnings(False)
    benchmark.measureIndividualLatencies(attachLatencies)
    benchmark.sendReportEveryNMessages(reportEveryNMessages)
    output.link(benchmark.input)
    return benchmark.report.createOutputQueue(blocking=False)


def benchmark_stream_map(p: dai.Pipeline) -> str:
    """The BenchmarkIn node, its source and its XLinkOut node of every benchmark report stream of the built pipeline, in creation order"""
    xlinkOutOfReport = {c.outputId: c.inputId for c in p.getConnections() if c.outputName == "report" and c.outputId in BENCHMARK_SOURCES}
    return ", ".join(f"BenchmarkIn({nodeId}) <- {source} -> XLinkOut({xlinkOutOfReport.get(nodeId, '?')})" for nodeId, source in BENCHMARK_SOURCES.items())


def configure_feature_tracker(featureTracker):
    featureTracker.initialConfig.setMotionEstimator(True)
    cornerDetector = dai.FeatureTrackerConfig.CornerDetector()
    cornerDetector.numMaxFeatures = 256
    cornerDetector.numTargetFeatures = cornerDetector.numMaxFeatures
    thresholds = dai.FeatureTrackerConfig.CornerDetector.Thresholds()
    thresholds.initialValue = 20000
    cornerDetector.thresholds = thresholds
    featureTracker.initialConfig.setCornerDetector(cornerDetector)


def configure_trackers(spatialDetectionNetwork, featureTracker, objectTracker):
    configure_feature_tracker(featureTracker)

    # Spatial Detection Network Settings
    spatialDetectionNetwork.setConfidenceThreshold(0.6)
    spatialDetectionNetwork.input.setBlocking(False)
    spatialDetectionNetwork.setBoundingBoxScaleFactor(0.5)
    spatialDetectionNetwork.setDepthLowerThreshold(100)
    spatialDetectionNetwork.setDepthUpperThreshold(5000)

    spatialDetectionNetwork.passthrough.link(objectTracker.inputTrackerFrame)
    spatialDetectionNetwork.passthrough.link(objectTracker.inputDetectionFrame)
    spatialDetectionNetwork.out.link(objectTracker.inputDetections)


def build_soak_pipeline_rvc4(p: dai.Pipeline, fps: int) -> Dict[str, dai.MessageQueue]:
    """The RVC4 pipeline: neural-assisted stereo, full-resolution encoders, trackers and the IMU."""
    # Define sources and outputs
    camRgb = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
    monoLeft = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
    monoRight = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
    neuralAssistedStereo = p.create(dai.node.NeuralAssistedStereo)
    manip = p.create(dai.node.ImageManip)
    manip.initialConfig.setFrameType(dai.ImgFrame.Type.GRAY8)
    manip.initialConfig.setOutputSize(640, 640)
    featureTracker = p.create(dai.node.FeatureTracker)
    objectTracker = p.create(dai.node.ObjectTracker)
    spatialDetectionNetwork = p.create(dai.node.SpatialDetectionNetwork).build(camRgb, neuralAssistedStereo.stereoDepth, "yolov6-nano", fps=fps)
    encoderMjpeg = p.create(dai.node.VideoEncoder)
    fullResCameraOutput = camRgb.requestFullResolutionOutput()
    encoderMjpeg.build(fullResCameraOutput, profile=dai.VideoEncoderProperties.Profile.MJPEG)

    encoderH264 = p.create(dai.node.VideoEncoder)
    encoderH264.build(fullResCameraOutput, profile=dai.VideoEncoderProperties.Profile.H264_MAIN)

    # Stereo settings
    neuralAssistedStereo.stereoDepth.setExtendedDisparity(True)
    neuralAssistedStereo.stereoDepth.setLeftRightCheck(True)

    configure_trackers(spatialDetectionNetwork, featureTracker, objectTracker)

    # Linking
    fullResCameraOutput.link(manip.inputImage)
    manip.out.link(featureTracker.inputImage)

    monoLeftOut = monoLeft.requestFullResolutionOutput(fps=fps)
    monoRightOut = monoRight.requestFullResolutionOutput(fps=fps)

    # Benchmark nodes
    benchmarkReportQueues: Dict[str, dai.MessageQueue] = {}
    benchmarkReportQueues["spatial"] = add_benchmark(p, spatialDetectionNetwork.passthroughDepth, fps * 5)
    benchmarkReportQueues["H264"] = add_benchmark(p, encoderH264.out, fps * 5)
    benchmarkReportQueues["MJPEG"] = add_benchmark(p, encoderMjpeg.out, fps * 5)

    # Neural assisted stereo
    neuralAssistedStereo.build(monoLeftOut, monoRightOut, neuralModel=dai.DeviceModelZoo.NEURAL_DEPTH_NANO)
    benchmarkReportQueues["N.A.Stereo"] = add_benchmark(p, neuralAssistedStereo.depth, fps * 5)
    benchmarkReportQueues["Feat.Tracker"] = add_benchmark(p, featureTracker.outputFeatures, fps * 5)
    benchmarkReportQueues["Obj.Tracker"] = add_benchmark(p, objectTracker.out, fps * 5)

    # IMU
    imu = p.create(dai.node.IMU)
    imu.enableIMUSensor(dai.IMUSensor.ACCELEROMETER_RAW, 480)
    imu.enableIMUSensor(dai.IMUSensor.GYROSCOPE_RAW, 400)
    imu.setBatchReportThreshold(1)
    imu.setMaxBatchReports(10)
    benchmarkReportQueues["IMU"] = add_benchmark(p, imu.out, 30)
    return benchmarkReportQueues


def build_soak_pipeline_rvc2(p: dai.Pipeline, device: dai.Device, fps: int, imuStats: ImuStats, imuRateHz: int) -> Dict[str, dai.MessageQueue]:
    """The RVC2 pipeline: stereo depth, yolov6-nano as a spatial detection network, 1080p encoders, both trackers,
    and the IMU checked on the host.

    A network next to the colour camera needs the firmware with the CMX DMA wait recovery (depthai-rvc2 e8bb62894):
    before it, one SHAVE of a network stage spun forever on a lost DMA completion after minutes to hours, the network
    never returned and the whole colour path went silent without a device log.
    """
    # The implicit AutoCalibration (ON_START by default) keeps a Sync and a Gate on the mono ISP outputs on the
    # device for the whole run. That extra hold on the mono frame pools starves StereoDepth under this load.
    # Keep it off until that is fixed, so the run measures the pipeline itself.
    p.setAutoCalibrationMode(dai.Pipeline.AutoCalibrationMode.OFF)
    camRgb = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
    monoLeft = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
    monoRight = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
    # Bound the color stream to 1080p, aligned for H.264 (a 1 MP wide color sensor gives 1280x800)
    rgbSize = (min(1920, camRgb.getMaxWidth()) // 32 * 32, min(1080, camRgb.getMaxHeight()) // 2 * 2)
    rgbOutput = camRgb.requestOutput(rgbSize, dai.ImgFrame.Type.NV12, dai.ImgResizeMode.CROP, fps)
    monoLeftOut = monoLeft.requestOutput((640, 400), dai.ImgFrame.Type.GRAY8, dai.ImgResizeMode.CROP, fps)
    monoRightOut = monoRight.requestOutput((640, 400), dai.ImgFrame.Type.GRAY8, dai.ImgResizeMode.CROP, fps)

    stereo = p.create(dai.node.StereoDepth).build(monoLeftOut, monoRightOut)
    stereo.setLeftRightCheck(True)
    stereo.setSubpixel(True)

    archive = dai.NNArchive(dai.getModelFromZoo(dai.NNModelDescription("yolov6-nano", platform=device.getPlatformAsString())))
    spatialDetectionNetwork = p.create(dai.node.SpatialDetectionNetwork).build(camRgb, stereo, archive, fps=fps)
    # Stereo, the trackers, the spatial location calculator and the network's input ImageManip take 11 of the 16 SHAVEs
    spatialDetectionNetwork.setNNArchive(archive, 5)
    spatialDetectionNetwork.setNumInferenceThreads(1)

    encoderMjpeg = p.create(dai.node.VideoEncoder)
    encoderMjpeg.build(rgbOutput, profile=dai.VideoEncoderProperties.Profile.MJPEG)
    encoderH264 = p.create(dai.node.VideoEncoder)
    encoderH264.build(rgbOutput, profile=dai.VideoEncoderProperties.Profile.H264_MAIN)

    featureTracker = p.create(dai.node.FeatureTracker)
    objectTracker = p.create(dai.node.ObjectTracker)
    configure_trackers(spatialDetectionNetwork, featureTracker, objectTracker)
    monoLeftOut.link(featureTracker.inputImage)

    # Average latency only: the RVC2 firmware before e8bb62894 reused the report objects of a pool without clearing
    # their latency list, so with individual latencies a report outgrew the XLink metadata limit after three hours
    benchmarkReportQueues: Dict[str, dai.MessageQueue] = {}
    benchmarkReportQueues["spatial"] = add_benchmark(p, spatialDetectionNetwork.passthroughDepth, fps * 5, attachLatencies=False)
    benchmarkReportQueues["H264"] = add_benchmark(p, encoderH264.out, fps * 5, attachLatencies=False)
    benchmarkReportQueues["MJPEG"] = add_benchmark(p, encoderMjpeg.out, fps * 5, attachLatencies=False)
    benchmarkReportQueues["Stereo"] = add_benchmark(p, stereo.depth, fps * 5, attachLatencies=False)
    benchmarkReportQueues["Feat.Tracker"] = add_benchmark(p, featureTracker.outputFeatures, fps * 5, attachLatencies=False)
    benchmarkReportQueues["Obj.Tracker"] = add_benchmark(p, objectTracker.out, fps * 5, attachLatencies=False)

    # IMU: every report goes to the host, where its rate, timestamps and latency are checked
    imu = p.create(dai.node.IMU)
    imu.enableIMUSensor([dai.IMUSensor.ACCELEROMETER_RAW, dai.IMUSensor.GYROSCOPE_RAW], imuRateHz)
    imu.setBatchReportThreshold(SOAK_IMU_BATCH_REPORTS)
    imu.setMaxBatchReports(SOAK_IMU_BATCH_REPORTS)
    imu.out.createOutputQueue(maxSize=imuRateHz, blocking=False).addCallback(imuStats.onMessage)
    return benchmarkReportQueues


def build_boot_pipeline(p: dai.Pipeline, device: dai.Device) -> Tuple[dai.MessageQueue, Dict[str, dai.MessageQueue]]:
    """The camera + IMU pipeline of one boot cycle: the load that reproduced the RVC2 IMU startup race
    (tests/src/ondevice_tests/pipeline/node/imu_camera_startup_test.cpp)."""
    imu = p.create(dai.node.IMU)
    imu.enableIMUSensor([dai.IMUSensor.ACCELEROMETER_RAW, dai.IMUSensor.GYROSCOPE_RAW], BOOT_IMU_RATE_HZ)
    imu.setBatchReportThreshold(1)
    imu.setMaxBatchReports(10)
    imuQueue = imu.out.createOutputQueue()

    cameraQueues: Dict[str, dai.MessageQueue] = {}
    for features in device.getConnectedCameraFeatures():
        camera = p.create(dai.node.Camera).build(features.socket)
        name = str(features.socket).split(".")[-1]
        if features.socket == dai.CameraBoardSocket.CAM_A:
            colorOutput = camera.requestOutput((1280, 800), dai.ImgFrame.Type.NV12, dai.ImgResizeMode.CROP, 10.0)
            manip = p.create(dai.node.ImageManip)
            manip.initialConfig.setOutputSize(416, 416)
            manip.initialConfig.setFrameType(dai.ImgFrame.Type.BGR888p)
            manip.setMaxOutputFrameSize(416 * 416 * 3)
            colorOutput.link(manip.inputImage)
            script = p.create(dai.node.Script)
            script.setProcessor(dai.ProcessorType.LEON_MSS)
            script.setScript(BOOT_SCRIPT)
            manip.out.link(script.inputs["in"])
            cameraQueues[name] = script.outputs["out"].createOutputQueue(maxSize=4, blocking=False)
        else:
            monoOutput = camera.requestOutput((640, 400), dai.ImgFrame.Type.GRAY8, dai.ImgResizeMode.CROP, 15.0)
            cameraQueues[name] = monoOutput.createOutputQueue(maxSize=4, blocking=False)
    return imuQueue, cameraQueues


def boot_cycle_phase(deviceId: str, imuName: str, seconds: float) -> int:
    """Boots the device again and again until the time is up. Returns the number of boots."""
    print(f"Starting the boot-cycle phase: {seconds / 3600.0:.2f} hours of camera + IMU pipeline starts on device {deviceId}", flush=True)
    phaseEnd = time.monotonic() + seconds
    boots = 0
    slowestImu = 0.0
    slowestCameras = 0.0
    while time.monotonic() < phaseEnd:
        boot = boots + 1
        device = open_device(deviceId)
        pipeline: Optional[dai.Pipeline] = None
        try:
            # The firmware detects the IMU at boot. A boot without it is a failure.
            connectedImu = device.getConnectedIMU()
            if connectedImu != imuName:
                raise StabilityFailure(f"Boot {boot}: the device reports IMU '{connectedImu}', the first boot reported '{imuName}'")
            logs = DeviceLogs(device)
            pipeline = dai.Pipeline(device)
            imuQueue, cameraQueues = build_boot_pipeline(pipeline, device)
            pipeline.start()
            tStart = time.monotonic()
            firstMessageDeadline = tStart + BOOT_FIRST_MESSAGE_TIMEOUT.total_seconds()
            imuData = imuQueue.get(timeout=BOOT_FIRST_MESSAGE_TIMEOUT)
            firstImu = time.monotonic() - tStart
            if not isinstance(imuData, dai.IMUData) or not imuData.packets:
                errors = logs.take()
                raise StabilityFailure(f"Boot {boot}: no IMU data within {BOOT_FIRST_MESSAGE_TIMEOUT.total_seconds():.0f} s of pipeline start. Device errors: {errors}")
            # The cameras must keep running next to the IMU; their first frames are due by the same deadline as the IMU data
            for name, queue in cameraQueues.items():
                remaining = firstMessageDeadline - time.monotonic()
                if remaining <= 0 or queue.get(timeout=datetime.timedelta(seconds=remaining)) is None:
                    raise StabilityFailure(f"Boot {boot}: no frame from {name} within {BOOT_FIRST_MESSAGE_TIMEOUT.total_seconds():.0f} s of pipeline start. Device errors: {logs.take()}")
            firstCameras = time.monotonic() - tStart
            # An IMU error fails the boot even when IMU data arrives
            check_device_errors(logs.take(), f"Boot {boot}")
        finally:
            # Also after a failed check: the pipeline stops (and closes the device) before the device object goes
            if pipeline is not None and pipeline.isRunning():
                pipeline.stop()
            device.close()
        boots = boot
        slowestImu = max(slowestImu, firstImu)
        slowestCameras = max(slowestCameras, firstCameras)
        print(
            f"Boot {boot}: first IMU packet after {firstImu * 1000.0:.0f} ms, all cameras after {firstCameras * 1000.0:.0f} ms "
            f"(slowest so far: IMU {slowestImu * 1000.0:.0f} ms, cameras {slowestCameras * 1000.0:.0f} ms). Current time: {now_string()}",
            flush=True,
        )
    print(f"Boot-cycle phase passed: {boots} boots, slowest first IMU packet {slowestImu * 1000.0:.0f} ms, slowest cameras {slowestCameras * 1000.0:.0f} ms", flush=True)
    return boots


def soak_phase(device: dai.Device, platform: dai.Platform, fps: int, deadline: Optional[float], memoryWarmupSeconds: float):
    with dai.Pipeline(device) as p:
        logs = DeviceLogs(device)
        imuStats: Optional[ImuStats] = None
        imuRateHz = soak_imu_rate(device.getConnectedIMU())
        if platform == dai.Platform.RVC2:
            imuStats = ImuStats()
            benchmarkReportQueues = build_soak_pipeline_rvc2(p, device, fps, imuStats, imuRateHz)
            print(f"IMU '{device.getConnectedIMU()}' at {imuRateHz} Hz, {SOAK_IMU_BATCH_REPORTS} samples per message", flush=True)
        else:
            benchmarkReportQueues = build_soak_pipeline_rvc4(p, fps)
        memory = MemorySampler(p, device, platform)

        print(
            f"Starting the soak phase (logging every {LOG_INTERVAL_SECONDS} seconds; "
            f"memory leak detection after {memoryWarmupSeconds:.0f} seconds of warm-up)...",
            flush=True,
        )
        tStart = time.time()
        p.start()
        print(f"Benchmark streams: {benchmark_stream_map(p)}", flush=True)
        warmupEnd = time.monotonic() + memoryWarmupSeconds

        # Delay so the device process finishes starting up
        time.sleep(10)
        memoryUsage, memoryLine = memory.sample()
        print(f"Initial {memoryLine}", flush=True)
        warmupMaximum: Dict[str, int] = dict(memoryUsage)
        baselineMemoryUsage: Optional[Dict[str, int]] = None
        consecutiveTimeouts = {name: 0 for name in benchmarkReportQueues}
        lastReportTime = {name: time.monotonic() for name in benchmarkReportQueues}
        silentStreams = []  # The streams that timed out since the last report from any stream
        loopStart = time.monotonic()
        lastLogTime = loopStart - LOG_INTERVAL_SECONDS
        if imuStats is not None:
            imuStats.reset()  # The IMU starts a moment after the pipeline: the startup interval is not checked
        while deadline is None or time.monotonic() < deadline:
            logMetrics = time.monotonic() - lastLogTime >= LOG_INTERVAL_SECONDS
            for name, queue in benchmarkReportQueues.items():
                try:
                    report = queue.get(timeout=REPORT_TIMEOUT)
                except dai.MessageQueue.QueueException:
                    # The pipeline closes its queues when its device is gone
                    raise device_lost_failure(f"while waiting for the {name} benchmark report (the pipeline stopped)", logs.take()) from None
                if report is None:
                    consecutiveTimeouts[name] += 1
                    silentStreams.append(name)
                    silentSeconds = time.monotonic() - lastReportTime[name]
                    print(f"Timeout reached for {name} benchmark report ({consecutiveTimeouts[name]} in a row, silent for {silentSeconds:.0f} s). Current time: {now_string()}", flush=True)
                    # The device can be gone before the pipeline stops: depthai first waits for the crash dump
                    if device.isClosed():
                        raise device_lost_failure(f"while waiting for the {name} benchmark report", logs.take())
                    print(f"{memory.sample()[1]}. Current time: {now_string()}", flush=True)  # Is the device idle or busy while a stream is silent?
                    if consecutiveTimeouts[name] >= MAX_CONSECUTIVE_REPORT_TIMEOUTS:
                        raise StabilityFailure(f"No {name} benchmark report for {silentSeconds:.0f} s. Device errors: {logs.take()}")
                    if len(silentStreams) >= MAX_CONSECUTIVE_REPORT_TIMEOUTS:
                        raise StabilityFailure(
                            f"No benchmark report from any stream for {len(silentStreams)} minutes ({', '.join(silentStreams)} timed out in turn): "
                            f"the device pipeline stalled. Device errors: {logs.take()}"
                        )
                    continue
                consecutiveTimeouts[name] = 0
                lastReportTime[name] = time.monotonic()
                silentStreams.clear()

                if not isinstance(report, dai.BenchmarkReport):
                    print(f"{name} report is not an instance of dai.BenchmarkReport (got {type(report).__name__})")
                    queue.tryGetAll()
                    continue

                if logMetrics:
                    avgLatencyMs = report.averageLatency * 1000.0
                    latencies = list(report.latencies)
                    if latencies:
                        minLatencyMs = min(latencies) * 1000.0
                        maxLatencyMs = max(latencies) * 1000.0
                        jitterMs = calculate_latency_jitter(latencies) * 1000.0
                        latencySummary = (
                            f"latency(avg/min/max): {avgLatencyMs:.2f}/{minLatencyMs:.2f}/{maxLatencyMs:.2f} ms, "
                            f"jitter(stddev): {jitterMs:.2f} ms"
                        )
                    else:
                        latencySummary = f"latency(avg): {avgLatencyMs:.2f} ms, jitter(stddev): N/A (no individual latencies attached)"
                    print(f"{name} FPS: {report.fps:.2f}, {latencySummary}. Current time: {now_string()}")
                if report.fps < (fps / 10):
                    raise StabilityFailure(f"FPS dropped below {fps / 10} (FPS is {report.fps}) for {name} benchmark report")
                queue.tryGetAll()  # Clear the queue

            check_device_errors(logs.take(), "soak")

            if logMetrics:
                # The IMU is checked over whole intervals; the first log comes right after the start
                evaluate_imu_interval(imuStats, imuRateHz)
                sampledAfterWarmup = time.monotonic() >= warmupEnd
                memoryUsage, memoryLine = memory.sample()
                print(f"{memoryLine}. Current time: {now_string()}")
                print(f"Running for {datetime.timedelta(seconds=time.time() - tStart)}", flush=True)
                lastLogTime = time.monotonic()
                if baselineMemoryUsage is None and sampledAfterWarmup:
                    # The baseline holds the warm-up samples only: this first sample after the warm-up is checked against it
                    baselineMemoryUsage = dict(warmupMaximum)
                    print(f"Memory leak detection baseline frozen at the warm-up maximum: {baselineMemoryUsage} kB", flush=True)
                if baselineMemoryUsage is None:
                    for key, value in memoryUsage.items():
                        warmupMaximum[key] = max(warmupMaximum.get(key, 0), value)
                else:
                    for key, value in memoryUsage.items():
                        if value > MEMORY_LEAK_DETECTION_THRESHOLD * baselineMemoryUsage[key]:
                            raise StabilityFailure(
                                f"{key} memory usage {value} kB is above {MEMORY_LEAK_DETECTION_THRESHOLD:.2f} x the warm-up maximum {baselineMemoryUsage[key]} kB - potential memory leak detected"
                            )
        # The interval that ran into the timeout is checked too, so a short soak does not pass with an unchecked IMU
        evaluate_imu_interval(imuStats, imuRateHz)


def stability_test(fps: int, timeoutHours: Optional[float], bootCycleHours: Optional[float], memoryWarmupSeconds: float, deviceName: Optional[str]):
    tStart = time.monotonic()
    device = dai.Device(deviceName) if deviceName else dai.Device()
    platform = device.getPlatform()
    deviceId = device.getDeviceId()
    imuName = device.getConnectedIMU()
    print(f"Device {deviceId}, platform {device.getPlatformAsString()}, IMU '{imuName}'", flush=True)

    if bootCycleHours is None:
        bootCycleHours = BOOT_CYCLE_HOURS_DEFAULT.get(platform, 0.0)
    if timeoutHours is not None:
        bootCycleHours = min(bootCycleHours, timeoutHours)
    boots = 0
    if bootCycleHours > 0:
        if not imuName:
            raise StabilityFailure("The device reports no IMU, so the boot-cycle phase cannot check it")
        device.close()
        boots = boot_cycle_phase(deviceId, imuName, bootCycleHours * 3600.0)
        device = open_device(deviceId)

    deadline = None if timeoutHours is None else tStart + timeoutHours * 3600.0
    if deadline is None or time.monotonic() < deadline:
        soak_phase(device, platform, fps, deadline, memoryWarmupSeconds)
        phases = f"{boots} boot cycles, then the soak"
    else:
        print("The timeout is used up by the boot-cycle phase; skipping the soak phase", flush=True)
        device.close()
        phases = f"{boots} boot cycles, no soak"
    print(f"STABILITY TEST PASSED after {datetime.timedelta(seconds=time.monotonic() - tStart)} ({phases})", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--timeout", type=float, help="Stop the test after this many hours (boot cycles and soak together); unlimited when omitted")
    parser.add_argument("--boot-cycle-hours", type=float, help=f"Hours of boot cycles before the soak; default per platform: {{ {', '.join(f'{k.name}: {v}' for k, v in BOOT_CYCLE_HOURS_DEFAULT.items())} }}, other platforms 0")
    parser.add_argument("--memory-warmup-hours", type=float, default=MEMORY_LEAK_WARMUP_SECONDS / 3600.0, help="Hours of soak before the memory leak detection starts")
    parser.add_argument("--device", help="Device id, name or IP to use; the default device otherwise")
    args = parser.parse_args()
    if args.timeout is not None and (not math.isfinite(args.timeout) or args.timeout <= 0):
        parser.error("--timeout must be a positive finite number")
    if args.boot_cycle_hours is not None and (not math.isfinite(args.boot_cycle_hours) or args.boot_cycle_hours < 0):
        parser.error("--boot-cycle-hours must be a finite non-negative number")
    if not math.isfinite(args.memory_warmup_hours) or args.memory_warmup_hours < 0:
        parser.error("--memory-warmup-hours must be a finite non-negative number")
    started = time.monotonic()
    try:
        stability_test(30, args.timeout, args.boot_cycle_hours, args.memory_warmup_hours * 3600.0, args.device)
    except KeyboardInterrupt:
        # The HIL stability tool stops a run with Ctrl-C; that is not a failure of the device
        print(f"STABILITY TEST STOPPED: interrupted after {datetime.timedelta(seconds=time.monotonic() - started)}", flush=True)
        sys.exit(130)
    except BaseException as e:
        # The traceback first: the last line of the log is the verdict
        traceback.print_exc()
        print(f"STABILITY TEST FAILED: {type(e).__name__}: {e}", flush=True)
        sys.exit(1)
