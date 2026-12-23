#!/usr/bin/env python3
"""Live demo for the LensHealth camera and stereo health monitoring node.

Works on both RVC4 (runs on-device ARM64 CPU) and RVC2 (runs on host CPU).
"""

import argparse
import sys
import time
import depthai as dai


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Live LensHealth monitoring demo")
    parser.add_argument("--socket", default="CAM_A", help="Camera board socket (e.g. CAM_A, CAM_B, CAM_C)")
    parser.add_argument("--width", type=int, default=1280, help="Camera stream width")
    parser.add_argument("--height", type=int, default=800, help="Camera stream height")
    parser.add_argument("--fps", type=float, default=30.0, help="Camera FPS")
    parser.add_argument("--every-n", type=int, default=1, help="Analyze every Nth frame (passthrough forwards all)")
    parser.add_argument("--features", action="store_true", help="Attach FeatureTracker for ego-motion gated dirt detection")
    parser.add_argument("--stereo", action="store_true", help="Attach StereoDepth (CAM_B + CAM_C) for depth/confidence health")
    parser.add_argument("--blur-threshold", type=float, default=100.0, help="Laplacian variance threshold for blur warning")
    parser.add_argument("--on-host", action="store_true", help="Force LensHealth to run on host even on RVC4")
    parser.add_argument("--headless", action="store_true", help="Print health reports to stdout instead of opening an OpenCV window")
    return parser.parse_args()


def socket_from_name(name: str) -> dai.CameraBoardSocket:
    try:
        return getattr(dai.CameraBoardSocket, name.upper())
    except AttributeError as exc:
        raise SystemExit(f"Unknown camera socket '{name}'. Expected e.g. CAM_A, CAM_B, CAM_C.") from exc


def status_color(status: dai.LensHealthReport.Status):
    if status == dai.LensHealthReport.Status.OK:
        return (60, 190, 80)
    if status == dai.LensHealthReport.Status.WARNING:
        return (30, 180, 245)
    return (55, 55, 235)


def active_flags(report: dai.LensHealthReport) -> list[str]:
    flags = []
    if report.isBlurry:
        flags.append("BLUR")
    if report.hasGlare:
        flags.append("GLARE")
    if report.isDark:
        flags.append("DARK")
    if report.isOccluded:
        flags.append("OCCLUDED")
    if report.hasDirt:
        flags.append("DIRT")
    if report.stereoDegraded:
        flags.append("STEREO_BAD")
    return flags


def draw_bar(cv2, frame, x: int, y: int, label: str, value: float, max_val: float, color, text_override: str | None = None):
    bar_w, bar_h = 170, 14
    frac = max(0.0, min(1.0, value / max_val if max_val > 0 else 0.0))
    cv2.putText(frame, label, (x, y + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (235, 235, 235), 1, cv2.LINE_AA)
    bx = x + 98
    cv2.rectangle(frame, (bx, y), (bx + bar_w, y + bar_h), (65, 65, 70), -1)
    cv2.rectangle(frame, (bx, y), (bx + int(bar_w * frac), y + bar_h), color, -1)
    txt = text_override if text_override is not None else f"{value:.2f}"
    cv2.putText(frame, txt, (bx + bar_w + 8, y + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (235, 235, 235), 1, cv2.LINE_AA)


def main() -> int:
    args = parse_args()
    cv2 = None
    if not args.headless:
        try:
            import cv2 as _cv2
            cv2 = _cv2
        except ImportError:
            print("OpenCV not installed; falling back to --headless mode.", file=sys.stderr)
            args.headless = True

    socket = socket_from_name(args.socket)
    with dai.Pipeline() as pipeline:
        cam = pipeline.create(dai.node.Camera).build(socket)
        cam_out = cam.requestOutput((args.width, args.height), dai.ImgFrame.Type.NV12, fps=args.fps)

        health = pipeline.create(dai.node.LensHealth)
        health.initialConfig.processEveryNFrames = max(1, args.every_n)
        health.initialConfig.blurThreshold = args.blur_threshold
        if args.on_host:
            health.setRunOnHost(True)
        cam_out.link(health.inputImage)

        if args.features:
            manip = pipeline.create(dai.node.ImageManip)
            manip.initialConfig.setFrameType(dai.ImgFrame.Type.GRAY8)
            manip.initialConfig.setOutputSize(min(args.width, 640), min(args.height, 400))
            cam_out.link(manip.inputImage)

            ft = pipeline.create(dai.node.FeatureTracker)
            ft.initialConfig.setCornerDetector(dai.FeatureTrackerConfig.CornerDetector.Type.HARRIS)
            ft.initialConfig.setNumTargetFeatures(128)
            motion = dai.FeatureTrackerConfig.MotionEstimator()
            motion.enable = True
            ft.initialConfig.setMotionEstimator(motion)
            manip.out.link(ft.inputImage)
            ft.outputFeatures.link(health.inputFeatures)

        if args.stereo:
            left = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
            right = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
            stereo = pipeline.create(dai.node.StereoDepth)
            stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.DEFAULT)
            left.requestOutput((640, 400), dai.ImgFrame.Type.NV12, fps=args.fps).link(stereo.left)
            right.requestOutput((640, 400), dai.ImgFrame.Type.NV12, fps=args.fps).link(stereo.right)
            stereo.depth.link(health.inputDepth)
            stereo.confidenceMap.link(health.inputConfidence)

        report_q = health.out.createOutputQueue(maxSize=4, blocking=False)
        pass_q = health.passthrough.createOutputQueue(maxSize=4, blocking=False)

        pipeline.start()
        device = pipeline.getDefaultDevice()
        platform = device.getPlatform().name if device is not None else "NONE"
        placement = "HOST" if health.runOnHost() else "DEVICE (on-chip ARM64)"
        print(f"LensHealth running | platform={platform} | placement={placement} | "
              f"features={'on' if args.features else 'off'} | stereo={'on' if args.stereo else 'off'}")
        if not args.headless:
            print("Controls: 'q' quit, 'r' relax blur threshold (20), 't' tighten blur threshold (150)")

        cfg_q = health.inputConfig.createInputQueue(maxSize=4, blocking=False) if not args.headless else None
        last_report = None
        fps_start = time.monotonic()
        frames = 0
        fps = 0.0

        while pipeline.isRunning():
            rep = report_q.tryGet()
            if rep is not None:
                last_report = rep
                if args.headless:
                    flags = ",".join(active_flags(rep)) or "none"
                    stereo_txt = (f" valid={rep.stereoValidFraction:.2f}" if rep.stereoValidFraction is not None else "") + (
                        f" conf={rep.stereoMeanConfidence:.2f}" if rep.stereoMeanConfidence is not None else ""
                    )
                    print(
                        f"[{rep.status.name:8s}] sharp={rep.sharpnessScore:7.1f} glare={rep.glareFraction:.2f} "
                        f"dark={rep.darkFraction:.2f} std={rep.intensityStdDev:5.1f} dirt={rep.dirtScore:.2f}"
                        f"{stereo_txt} flags={flags}"
                    )

            img_msg = pass_q.tryGet()
            if img_msg is None:
                time.sleep(0.002)
                continue

            frames += 1
            now = time.monotonic()
            if now - fps_start >= 1.0:
                fps = frames / (now - fps_start)
                frames = 0
                fps_start = now

            if args.headless:
                continue

            frame = img_msg.getCvFrame()
            if frame.ndim == 2:
                frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)

            overlay = frame.copy()
            panel_h = 215 if (args.stereo and last_report is not None) else 170
            cv2.rectangle(overlay, (12, 12), (370, 12 + panel_h), (22, 24, 28), -1)
            cv2.addWeighted(overlay, 0.78, frame, 0.22, 0, frame)

            if last_report is not None:
                col = status_color(last_report.status)
                flags = " | ".join(active_flags(last_report)) or "ALL CLEAR"
                cv2.putText(frame, f"{last_report.status.name}  ({placement.split()[0]})", (24, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2, cv2.LINE_AA)
                cv2.putText(frame, f"{flags}   {fps:.1f} FPS", (24, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (220, 225, 230), 1, cv2.LINE_AA)

                draw_bar(cv2, frame, 24, 70, "Sharpness", last_report.sharpnessScore, max(300.0, args.blur_threshold * 3.0),
                         (60, 190, 80) if not last_report.isBlurry else (30, 180, 245), f"{last_report.sharpnessScore:.0f}")
                draw_bar(cv2, frame, 24, 92, "Glare", last_report.glareFraction, 1.0,
                         (30, 180, 245) if last_report.hasGlare else (90, 160, 220))
                draw_bar(cv2, frame, 24, 114, "Dark", last_report.darkFraction, 1.0,
                         (55, 55, 235) if last_report.isDark else (90, 160, 220))
                draw_bar(cv2, frame, 24, 136, "StdDev", last_report.intensityStdDev, 80.0,
                         (55, 55, 235) if last_report.isOccluded else (90, 160, 220), f"{last_report.intensityStdDev:.1f}")
                draw_bar(cv2, frame, 24, 158, "Dirt", last_report.dirtScore, 1.0,
                         (55, 55, 235) if last_report.hasDirt else (90, 160, 220))
                if last_report.stereoValidFraction is not None:
                    draw_bar(cv2, frame, 24, 180, "Stereo OK", last_report.stereoValidFraction, 1.0,
                             (55, 55, 235) if last_report.stereoDegraded else (60, 190, 80))
                if last_report.stereoMeanConfidence is not None:
                    draw_bar(cv2, frame, 24, 202, "Conf", last_report.stereoMeanConfidence, 1.0,
                             (55, 55, 235) if last_report.stereoDegraded else (60, 190, 80))

            cv2.imshow("LensHealth Demo", frame)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if cfg_q is not None and key in (ord("r"), ord("t")):
                cfg = dai.LensHealthConfig()
                cfg.processEveryNFrames = max(1, args.every_n)
                cfg.blurThreshold = 20.0 if key == ord("r") else 150.0
                cfg_q.send(cfg)
                print(f"Updated runtime blurThreshold={cfg.blurThreshold}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
