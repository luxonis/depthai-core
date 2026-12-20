#!/usr/bin/env python3
"""Track objects across devices: an object keeps one ID while it crosses from one camera view into the next.

Every device detects on its own camera. ImgDetectionsFilter remaps the detections of all devices into the
calibrated panorama of the Stitching node and removes the duplicates in the overlaps, so one object is one
detection. ObjectTracker then tracks the merged detections: without a tracker frame it runs on the host in
the panorama coordinates, where the object moves continuously from one camera into the next.
Only the labels given with --labels are tracked (default: person). The panorama window shows the tracklets;
every camera window shows them remapped into its own view. Every window is recorded to an MP4 file under
--output-dir unless --no-record is given.

The merge ignores the distance between the cameras: in the overlap, the two cameras see the same object offset by
roughly baseline / distance, so the two boxes agree less the closer the object is. --iou is the overlap above which
they count as one object; lower it when an object gets two IDs at the seam, raise it when neighbours merge.
The seam finder splits the overlap between the cameras, and the filter drops detections outside their camera's part,
such as a person cut by a view edge: keep VORONOI or a graph cut, NONE hands the whole overlap to the last camera.
Keys: Q=quit."""
import argparse
from datetime import datetime, timedelta
from pathlib import Path

import cv2
import depthai as dai

FPS = 30
parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("calibration", help="JSON saved by the MultiDeviceCalibration example")
parser.add_argument("model", help="Model zoo slug, e.g. yolov6-nano; all cameras must share label IDs")
parser.add_argument("devices", nargs="+", help="At least two device IDs or IP addresses")
parser.add_argument("--projection", choices=["Perspective", "Equirectangular", "Cylindrical"], default="Cylindrical")
parser.add_argument("--seam-finder", choices=[name for name in dir(dai.node.Stitching.SeamFinder) if name.isupper()], default="VORONOI",
                    help="How the panorama overlap is split between the cameras (default: VORONOI; NONE keeps no seam and lets truncated detections through)")
parser.add_argument("--panorama-scale", type=int, choices=range(1, 5), default=1,
                    help="Stitching resolution multiplier for 640x400 camera views (default: 1)")
parser.add_argument("--sync-threshold-ms", type=int, default=1000 // FPS,
                    help=f"Maximum timestamp spread in milliseconds (default: {1000 // FPS}; does not synchronize capture)")
parser.add_argument("--iou", type=float, default=0.25,
                    help="IoU above which detections of different cameras are the same object (default: 0.25; the camera baseline offsets them)")
parser.add_argument("--lifespan", type=int, default=60, help="Frames a lost tracklet survives, e.g. in a gap between the views (default: 60)")
parser.add_argument("--labels", nargs="+", default=["person"], help="Class names of the model to track (default: person)")
parser.add_argument("--output-dir", type=Path, default=Path("recordings"), help="Folder for the MP4 recording of every window (default: recordings)")
parser.add_argument("--no-record", action="store_true", help="Do not record the windows")
args = parser.parse_args()
if len(args.devices) < 2:
    parser.error("at least two devices are required")
if not 0 < args.sync_threshold_ms <= 1000 / FPS:
    parser.error(f"sync threshold must be positive and at most one frame period ({1000 / FPS:.1f} ms at {FPS} FPS)")

PALETTE = [(0, 255, 0), (255, 128, 0), (0, 200, 255), (255, 0, 255), (255, 255, 0), (0, 128, 255), (128, 255, 128), (255, 128, 255)]


def drawTracklets(frame, tracklets):
    """Draw the tracklets whose roi, normalized to this frame, lies mostly inside it; a tracklet outside the view lies beyond its edges."""
    height, width = frame.shape[:2]
    for tracklet in tracklets.tracklets:
        if tracklet.status == dai.Tracklet.TrackingStatus.REMOVED:
            continue
        roi = tracklet.roi.denormalize(width, height)
        visibleWidth = min(roi.x + roi.width, width) - max(roi.x, 0)
        visibleHeight = min(roi.y + roi.height, height) - max(roi.y, 0)
        if roi.width <= 1 or roi.height <= 1 or visibleWidth <= 0 or visibleHeight <= 0:
            continue
        if visibleWidth * visibleHeight < 0.25 * roi.width * roi.height:
            continue
        lost = tracklet.status == dai.Tracklet.TrackingStatus.LOST
        color = (128, 128, 128) if lost else PALETTE[tracklet.id % len(PALETTE)]
        x, y, w, h = int(roi.x), int(roi.y), int(roi.width), int(roi.height)
        cv2.rectangle(frame, (x, y), (x + w, y + h), color, 1 if lost else 2)
        label = tracklet.srcImgDetection.labelName or str(tracklet.label)
        cv2.putText(frame, f"ID {tracklet.id} {label}{' lost' if lost else ''}", (x + 4, y + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)


recordings = {}
recordingPrefix = args.output_dir / datetime.now().strftime("multi_device_tracking_%Y%m%d_%H%M%S")


def record(viewName, frame):
    """Append the frame of a window to its MP4 file; the file is created with the size of the first frame."""
    writer = recordings.get(viewName)
    if writer is None:
        args.output_dir.mkdir(parents=True, exist_ok=True)
        path = f"{recordingPrefix}_{viewName.split(':')[0].replace(' ', '').lower()}.mp4"
        writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (frame.shape[1], frame.shape[0]))
        if not writer.isOpened():
            raise RuntimeError(f"Cannot create the recording {path}")
        print(f"Recording {viewName} to {path}")
        recordings[viewName] = writer
    writer.write(frame)


syncThreshold = timedelta(milliseconds=args.sync_threshold_ms)
with dai.Pipeline(createImplicitDevice=False) as pipeline:
    # Apply the graph before starting: all camera transformations must use a common coordinate system.
    calibration = dai.beta.MultiDeviceCalibrationHandler(args.calibration)
    pipeline.setMultiDeviceCalibration(calibration.getGraph())
    detectionSync = pipeline.create(dai.node.Sync)
    detectionSync.setRunOnHost(True)
    detectionSync.setSyncThreshold(syncThreshold)
    demux = pipeline.create(dai.node.MessageDemux)
    demux.setRunOnHost(True)
    detectionSync.out.link(demux.input)
    merged = pipeline.create(dai.node.ImgDetectionsFilter)
    merged.initialConfig.setConfidenceRange(0.5)
    merged.initialConfig.overlapMode = dai.ImgDetectionsFilterConfig.OverlapMode.NMS
    merged.initialConfig.overlapIouThreshold = args.iou
    labelIds = None
    # No tracker frame: the tracker runs on the host in the panorama, the frame of the merged detections.
    tracker = pipeline.create(dai.node.ObjectTracker)
    tracker.setTrackerIdAssignmentPolicy(dai.TrackerIdAssignmentPolicy.UNIQUE_ID)
    tracker.setTrackletMaxLifespan(args.lifespan)
    merged.out.link(tracker.inputDetections)

    views = []
    displayQueues = []
    for index, identifier in enumerate(args.devices):
        device = pipeline.addDevice(dai.DeviceInfo(identifier))
        camera = pipeline.create(dai.node.Camera, device).build(dai.CameraBoardSocket.CAM_A, sensorFps=FPS)
        model = dai.NNModelDescription(args.model, platform=device.getPlatformAsString())
        # Detect on undistorted frames: corners mapped from a distorted input do not stay a rectangle.
        networkInput = dai.ImgFrameCapability()
        networkInput.fps.fixed(FPS)
        networkInput.enableUndistortion = True
        network = pipeline.create(dai.node.DetectionNetwork, device).build(camera, model, networkInput)
        if labelIds is None:
            # All cameras share label IDs: resolve the class names once and merge only those labels.
            classes = network.getClasses() or []
            missing = [name for name in args.labels if name not in classes]
            if missing:
                parser.error(f"labels {missing} are not classes of {args.model}: {classes}")
            labelIds = [classes.index(name) for name in args.labels]
            merged.initialConfig.labelsToKeep = labelIds
        key = f"cam{index}"
        network.out.link(detectionSync.inputs[key])
        # MessageDemux accepts Buffer outputs; declare the concrete type for the typed filter inputs.
        demux.outputs[key].setPossibleDatatypes([(dai.DatatypeEnum.ImgDetections, False)])
        demux.outputs[key].link(merged.inputs[key])
        # Share one NV12 transfer between stitching and preview; separate BGR streams saturate Gigabit Ethernet.
        view = camera.requestOutput((640 * args.panorama_scale, 400 * args.panorama_scale),
                                    type=dai.ImgFrame.Type.NV12, fps=FPS, enableUndistortion=True)
        views.append(view)
        # Pair the camera view with the tracklets of the same capture by host timestamp.
        cameraDisplay = pipeline.create(dai.node.Sync)
        cameraDisplay.setRunOnHost(True)
        cameraDisplay.setSyncThreshold(syncThreshold)
        view.link(cameraDisplay.inputs["image"])
        tracker.out.link(cameraDisplay.inputs["tracklets"])
        displayQueues.append((f"Camera {index}: {identifier}", cameraDisplay.out.createOutputQueue(maxSize=1, blocking=False)))

    stitching = pipeline.create(dai.node.Stitching).build(views)
    stitching.setMode(dai.node.Stitching.Mode.PANORAMA)
    stitching.setUseInputCalibration(True)
    stitching.setSeamFinder(getattr(dai.node.Stitching.SeamFinder, args.seam_finder))
    stitching.setCameraModel(getattr(dai.CameraModel, args.projection))
    stitching.setMaxPanoramaSize(1600 * args.panorama_scale, 800 * args.panorama_scale)
    stitching.setSyncThreshold(syncThreshold)
    # The panorama is the common reference of the merged detections; its masks reject boxes outside their camera's part of it.
    stitching.out.link(merged.inputReference)
    for index in range(len(views)):
        stitching.outSourceMasks[f"input{index}"].link(merged.inputSourceMasks[f"cam{index}"])

    display = pipeline.create(dai.node.Sync)
    display.setRunOnHost(True)
    display.setSyncThreshold(syncThreshold)
    stitching.out.link(display.inputs["image"])
    tracker.out.link(display.inputs["tracklets"])
    panoramaWindow = "Multi-device tracking"
    displayQueues.append((panoramaWindow, display.out.createOutputQueue(maxSize=1, blocking=False)))
    previewWidth, previewHeight, panoramaWidth, panoramaHeight = 640, 400, 1280, 800
    for viewName, _ in displayQueues:
        cv2.namedWindow(viewName, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(viewName, *((panoramaWidth, panoramaHeight) if viewName == panoramaWindow else (previewWidth, previewHeight)))
    pipeline.start()
    try:
        while pipeline.isRunning():
            for viewName, queue in displayQueues:
                group = queue.tryGet()
                if group is None:
                    continue
                image = group["image"]
                frame = image.getCvFrame()
                tracklets = group["tracklets"]
                if viewName == panoramaWindow:
                    scale = min(panoramaWidth / frame.shape[1], panoramaHeight / frame.shape[0])
                    frame = cv2.resize(frame, (round(frame.shape[1] * scale), round(frame.shape[0] * scale)), interpolation=cv2.INTER_AREA)
                else:
                    # Tracklets live in the panorama; remap them into this camera view.
                    tracklets = tracklets.transformTo(image.getTransformation())
                    frame = cv2.resize(frame, (previewWidth, previewHeight), interpolation=cv2.INTER_AREA)
                drawTracklets(frame, tracklets)
                if not args.no_record:
                    record(viewName, frame)
                cv2.imshow(viewName, frame)
            if cv2.waitKey(1) & 0xFF in (ord("q"), ord("Q")):
                break
    finally:
        for writer in recordings.values():
            writer.release()
        cv2.destroyAllWindows()
