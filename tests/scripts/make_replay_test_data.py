#!/usr/bin/env python3
"""Generate the video and image files used by the replay-node catalog."""

import argparse
import json
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np


def run(cmd):
    subprocess.run(cmd, check=True)


def yuv_bytes(width, height, count):
    blob = bytearray()
    for n in range(count):
        # 16+7n exceeds a byte after frame 34. Later frames keep the low 8 bits.
        # The 30-frame files stay inside 16..219, which the catalog checks.
        y = (16 + 7 * n) & 255
        blob += bytes([y]) * (width * height)
        blob += bytes([128]) * (width * height // 2)
    return bytes(blob)


def encode(raw, out, width, height, rate, codec_args):
    run(
        [
            "ffmpeg",
            "-y",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "yuv420p",
            "-s",
            f"{width}x{height}",
            "-r",
            str(rate),
            "-i",
            str(raw),
            *codec_args,
            str(out),
        ]
    )


def bgr_pattern(width, height, n):
    # Keep in sync with bgrPattern() in replay_node_host_test.cpp.
    x = np.arange(width, dtype=np.int32)[None, :]
    y = np.arange(height, dtype=np.int32)[:, None]
    frame = np.empty((height, width, 3), dtype=np.uint8)
    frame[:, :, 0] = (x * 4 + n) & 255
    frame[:, :, 1] = (y * 5 + 2 * n) & 255
    frame[:, :, 2] = ((x + y) * 3 + 200 - 3 * n) & 255
    return frame


def write_develop_raw(out, name, width, height, count):
    # Develop RecordVideo wrote raw frames as FFV1 with pix_fmt bgra in .avi or .mkv.
    raw = out / "develop_raw.bgr"
    raw.write_bytes(b"".join(bgr_pattern(width, height, n).tobytes() for n in range(count)))
    run(
        [
            "ffmpeg",
            "-y",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "bgr24",
            "-s",
            f"{width}x{height}",
            "-r",
            "30",
            "-i",
            str(raw),
            "-c:v",
            "ffv1",
            "-pix_fmt",
            "bgra",
            str(out / name),
        ]
    )
    raw.unlink()


def mean_y(path, pix_fmt, width, height, count):
    proc = subprocess.run(
        ["ffmpeg", "-v", "error", "-i", str(path), "-f", "rawvideo", "-pix_fmt", pix_fmt, "-"],
        check=True,
        stdout=subprocess.PIPE,
    )
    frame = width * height
    chroma = width * height // 2
    step = frame + chroma
    values = []
    for n in range(count):
        plane = proc.stdout[n * step : n * step + frame]
        if len(plane) != frame:
            raise SystemExit(f"short decode for {path}")
        values.append(sum(plane) / frame)
    return values


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("outdir")
    args = parser.parse_args()
    out = Path(args.outdir)
    out.mkdir(parents=True, exist_ok=True)

    raw = out / "plain.yuv"
    raw.write_bytes(yuv_bytes(1920, 1080, 30))
    encode(raw, out / "plain_h264.mp4", 1920, 1080, 30, ["-c:v", "libx264", "-profile:v", "high", "-pix_fmt", "yuv420p", "-crf", "10", "-g", "10"])
    encode(raw, out / "plain_h265.mp4", 1920, 1080, 30, ["-c:v", "libx265", "-pix_fmt", "yuv420p", "-crf", "10", "-tag:v", "hvc1"])
    encode(raw, out / "plain_ffv1.avi", 1920, 1080, 30, ["-c:v", "ffv1", "-level", "3", "-pix_fmt", "yuv420p"])
    run(
        [
            "ffmpeg",
            "-y",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "yuvj420p",
            "-s",
            "1920x1080",
            "-r",
            "30",
            "-i",
            str(raw),
            "-c:v",
            "mjpeg",
            "-q:v",
            "2",
            "-pix_fmt",
            "yuvj420p",
            str(out / "plain_mjpeg.mp4"),
        ]
    )

    raw60 = out / "plain60.yuv"
    raw60.write_bytes(yuv_bytes(1920, 1080, 60))
    encode(raw60, out / "plain60_h264.mp4", 1920, 1080, 30, ["-c:v", "libx264", "-profile:v", "high", "-pix_fmt", "yuv420p", "-crf", "10", "-g", "10"])

    # Small frames for pacing checks: a 1080p stream at 30 fps needs more than a USB2 link carries.
    raw_small = out / "plain_small.yuv"
    raw_small.write_bytes(yuv_bytes(64, 48, 20))
    encode(raw_small, out / "plain_h264_small.mp4", 64, 48, 30, ["-c:v", "libx264", "-g", "1", "-pix_fmt", "yuv420p", "-crf", "10"])

    write_develop_raw(out, "develop_raw.avi", 64, 48, 10)
    write_develop_raw(out, "develop_raw.mkv", 64, 48, 10)

    gray = np.full((48, 64, 3), 98, dtype=np.uint8)
    cv2.imwrite(str(out / "gray100.jpg"), gray, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
    cv2.imwrite(str(out / "gray100.png"), gray)

    means = {}
    for name, pix in (
        ("plain_h264.mp4", "yuv420p"),
        ("plain_h265.mp4", "yuv420p"),
        ("plain_ffv1.avi", "yuv420p"),
        ("plain_mjpeg.mp4", "yuvj420p"),
    ):
        means[name] = mean_y(out / name, pix, 1920, 1080, 30)
    (out / "expected_meanY.json").write_text(json.dumps(means))

    (out / ".done").write_text("ok\n")


if __name__ == "__main__":
    main()
