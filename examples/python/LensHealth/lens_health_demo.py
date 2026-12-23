#!/usr/bin/env python3
"""Live demo for the LensHealth camera and stereo health monitoring node.

Works on both RVC4 (runs on-device ARM64 CPU) and RVC2 (runs on host CPU).
"""

import argparse
import sys
import time
import depthai as dai


DIRT_GRID = 8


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
    # BGR order for OpenCV
    if status == dai.LensHealthReport.Status.OK:
        return (90, 195, 60)
    if status == dai.LensHealthReport.Status.WARNING:
        return (35, 175, 245)
    return (70, 70, 235)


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


def draw_rounded_rect(cv2, img, p1, p2, color, radius: int = 8, thickness: int = -1):
    x1, y1 = p1
    x2, y2 = p2
    r = min(radius, (x2 - x1) // 2, (y2 - y1) // 2)
    if thickness < 0:
        cv2.rectangle(img, (x1 + r, y1), (x2 - r, y2), color, -1)
        cv2.rectangle(img, (x1, y1 + r), (x2, y2 - r), color, -1)
        for cx, cy in ((x1 + r, y1 + r), (x2 - r, y1 + r), (x1 + r, y2 - r), (x2 - r, y2 - r)):
            cv2.circle(img, (cx, cy), r, color, -1, cv2.LINE_AA)
    else:
        cv2.line(img, (x1 + r, y1), (x2 - r, y1), color, thickness, cv2.LINE_AA)
        cv2.line(img, (x1 + r, y2), (x2 - r, y2), color, thickness, cv2.LINE_AA)
        cv2.line(img, (x1, y1 + r), (x1, y2 - r), color, thickness, cv2.LINE_AA)
        cv2.line(img, (x2, y1 + r), (x2, y2 - r), color, thickness, cv2.LINE_AA)
        cv2.ellipse(img, (x1 + r, y1 + r), (r, r), 180, 0, 90, color, thickness, cv2.LINE_AA)
        cv2.ellipse(img, (x2 - r, y1 + r), (r, r), 270, 0, 90, color, thickness, cv2.LINE_AA)
        cv2.ellipse(img, (x2 - r, y2 - r), (r, r), 0, 0, 90, color, thickness, cv2.LINE_AA)
        cv2.ellipse(img, (x1 + r, y2 - r), (r, r), 90, 0, 90, color, thickness, cv2.LINE_AA)


def draw_bar(cv2, frame, x: int, y: int, label: str, value: float, max_val: float, color, text_override: str | None = None):
    bar_w, bar_h = 164, 12
    frac = max(0.0, min(1.0, value / max_val if max_val > 0 else 0.0))
    cv2.putText(frame, label, (x, y + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (235, 226, 220), 1, cv2.LINE_AA)
    bx = x + 76
    draw_rounded_rect(cv2, frame, (bx, y), (bx + bar_w, y + bar_h), (76, 63, 58), radius=4, thickness=-1)
    if frac > 0.01:
        fill_w = max(6, int(bar_w * frac))
        draw_rounded_rect(cv2, frame, (bx, y), (bx + fill_w, y + bar_h), color, radius=4, thickness=-1)
    txt = text_override if text_override is not None else f"{value:.2f}"
    cv2.putText(frame, txt, (bx + bar_w + 10, y + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (250, 244, 240), 1, cv2.LINE_AA)


def draw_hud(cv2, frame, report: dai.LensHealthReport | None, placement_tag: str, fps: float, blur_threshold: float):
    h, w = frame.shape[:2]
    show_stereo = report is not None and (report.stereoValidFraction is not None or report.stereoMeanConfidence is not None)
    has_dirt_tile = report is not None and report.hasDirt and report.dirtTileX is not None and report.dirtTileY is not None

    # Highlight the flagged smudge tile directly on the frame
    if has_dirt_tile:
        tx = int(report.dirtTileX)
        ty = int(report.dirtTileY)
        tx0 = int(w * tx / DIRT_GRID)
        ty0 = int(h * ty / DIRT_GRID)
        tx1 = int(w * (tx + 1) / DIRT_GRID)
        ty1 = int(h * (ty + 1) / DIRT_GRID)
        red = (70, 70, 235)
        cv2.rectangle(frame, (tx0, ty0), (tx1, ty1), red, 3)
        tag = f"DIRT TILE ({tx},{ty})"
        (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.42, 1)
        ly0 = max(0, ty0 - th - 10)
        cv2.rectangle(frame, (tx0, ly0), (tx0 + tw + 12, ly0 + th + 10), red, -1)
        cv2.putText(frame, tag, (tx0 + 6, ly0 + th + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (23, 17, 15), 1, cv2.LINE_AA)

    panel_w = 318
    panel_h = 208 if show_stereo else 168
    # Move panel to the right if the flagged dirt tile sits in the top-left quadrant
    hud_right = has_dirt_tile and int(report.dirtTileX) < 4 and int(report.dirtTileY) < 4
    px = max(12, w - 12 - panel_w) if hud_right else 12
    sc = status_color(report.status) if report is not None else (195, 160, 100)

    overlay = frame.copy()
    draw_rounded_rect(cv2, overlay, (px, 12), (px + panel_w, 12 + panel_h), (26, 20, 18), radius=10, thickness=-1)
    # Bottom controls strip
    strip_w = min(w - 24, 385)
    draw_rounded_rect(cv2, overlay, (12, h - 34), (12 + strip_w, h - 10), (26, 20, 18), radius=6, thickness=-1)
    cv2.addWeighted(overlay, 0.82, frame, 0.18, 0, frame)

    # Crisp border around status panel
    draw_rounded_rect(cv2, frame, (px, 12), (px + panel_w, 12 + panel_h), sc, radius=10, thickness=2)

    # Opposite-corner auto-sized status + FPS pill
    status_lbl = report.status.name if report is not None else "WAITING"
    pill_txt = f"{status_lbl}  {fps:.1f} FPS"
    (pw, ph), _ = cv2.getTextSize(pill_txt, cv2.FONT_HERSHEY_SIMPLEX, 0.44, 1)
    pill_w = pw + 26
    cx0 = 12 if hud_right else max(12, w - 12 - pill_w)
    draw_rounded_rect(cv2, frame, (cx0, 12), (cx0 + pill_w, 38), sc, radius=13, thickness=-1)
    cv2.putText(frame, pill_txt, (cx0 + 13, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (18, 14, 12), 1, cv2.LINE_AA)

    cv2.putText(frame, "Keys:  [q] quit   [r] relax blur (20)   [t] tighten blur (150)", (22, h - 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.39, (225, 212, 205), 1, cv2.LINE_AA)

    if report is None:
        cv2.putText(frame, f"WAITING ({placement_tag})", (px + 14, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.60, sc, 2, cv2.LINE_AA)
        return

    flags = " | ".join(active_flags(report)) or "ALL CLEAR"
    cv2.putText(frame, f"{report.status.name}  ({placement_tag})", (px + 14, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.62, sc, 2, cv2.LINE_AA)
    cv2.putText(frame, f"{flags}  |  {report.processingTimeMs:.2f} ms", (px + 14, 59), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (235, 226, 220), 1, cv2.LINE_AA)

    sharp_scale = max(300.0, blur_threshold * 3.0, report.sharpnessScore * 1.3)
    blue = (230, 155, 85)
    green = (90, 195, 60)
    amber = (35, 175, 245)
    red = (70, 70, 235)

    y = 70
    draw_bar(cv2, frame, px + 14, y, "Sharpness", report.sharpnessScore, sharp_scale, amber if report.isBlurry else green, f"{report.sharpnessScore:.0f}")
    draw_bar(cv2, frame, px + 14, y + 20, "Glare", report.glareFraction, 1.0, amber if report.hasGlare else blue)
    draw_bar(cv2, frame, px + 14, y + 40, "Dark", report.darkFraction, 1.0, red if report.isDark else blue)
    draw_bar(cv2, frame, px + 14, y + 60, "StdDev", report.intensityStdDev, 80.0, red if report.isOccluded else blue, f"{report.intensityStdDev:.1f}")
    draw_bar(cv2, frame, px + 14, y + 80, "Dirt", report.dirtScore, 1.0, red if report.hasDirt else blue)
    if report.stereoValidFraction is not None:
        draw_bar(cv2, frame, px + 14, y + 100, "Stereo OK", report.stereoValidFraction, 1.0, red if report.stereoDegraded else green)
    if report.stereoMeanConfidence is not None:
        draw_bar(cv2, frame, px + 14, y + 120, "Conf", report.stereoMeanConfidence, 1.0, red if report.stereoDegraded else green)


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
        placement = "HOST" if health.runOnHost() else "DEVICE"
        print(f"LensHealth running | platform={platform} | placement={placement} | "
              f"features={'on' if args.features else 'off'} | stereo={'on' if args.stereo else 'off'}")
        if not args.headless:
            print("Controls: 'q' quit, 'r' relax blur threshold (20), 't' tighten blur threshold (150)")

        cfg_q = health.inputConfig.createInputQueue(maxSize=4, blocking=False) if not args.headless else None
        last_report = None
        blur_threshold = args.blur_threshold
        fps_start = time.monotonic()
        frames = 0
        fps = 0.0

        while pipeline.isRunning():
            rep = report_q.tryGet()
            if rep is not None:
                last_report = rep
                if args.headless:
                    flags = ",".join(active_flags(rep)) or "none"
                    tile_txt = f" tile=({rep.dirtTileX},{rep.dirtTileY})" if rep.dirtTileX is not None and rep.dirtTileY is not None else ""
                    stereo_txt = (f" valid={rep.stereoValidFraction:.2f}" if rep.stereoValidFraction is not None else "") + (
                        f" conf={rep.stereoMeanConfidence:.2f}" if rep.stereoMeanConfidence is not None else ""
                    )
                    print(
                        f"[{rep.status.name:8s}] sharp={rep.sharpnessScore:7.1f} glare={rep.glareFraction:.2f} "
                        f"dark={rep.darkFraction:.2f} std={rep.intensityStdDev:5.1f} dirt={rep.dirtScore:.2f}{tile_txt}"
                        f"{stereo_txt} t={rep.processingTimeMs:.2f}ms flags={flags}"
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

            draw_hud(cv2, frame, last_report, placement, fps, blur_threshold)

            cv2.imshow("LensHealth Demo", frame)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if cfg_q is not None and key in (ord("r"), ord("t")):
                blur_threshold = 20.0 if key == ord("r") else 150.0
                cfg = dai.LensHealthConfig()
                cfg.processEveryNFrames = max(1, args.every_n)
                cfg.blurThreshold = blur_threshold
                cfg_q.send(cfg)
                print(f"Updated runtime blurThreshold={cfg.blurThreshold}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
