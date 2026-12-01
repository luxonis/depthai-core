#!/usr/bin/env python3
"""ToF depth at a preset of modulation frequencies (RVC4).

Presets:
          MHz                       ratios    range
    1F    20                        1          7.49 m   the default 1-frequency mode
    2F    80 / 60                   4:3        7.49 m   the default 2-frequency mode
    2F200 200 / 20                  10:1       7.49 m
    DNES  200 / 177.78 / 133.33     9:8:6      6.75 m   the default frequencies of the sensor
    K1    177.78 / 166.67 / 133.33  16:15:12  13.49 m
    A3    144.44 / 133.33 / 177.78  13:12:16  13.49 m
    R13   111.11 / 100 / 144.44     10:9:13   13.49 m
    P5    119.23 / 107.31 / 155     10:9:13   12.57 m
    P1    200 / 188.24 / 152.94     17:16:13  12.74 m
    T2    161.9 / 152.38 / 200      17:16:21  15.74 m
    K2    177.78 / 133.33 / 80      20:15:9   16.86 m
    A1    133.33 / 124.44 / 80      15:14:9   16.86 m
    A2    133.33 / 124.44 / 177.78  15:14:20  16.86 m
    Q4    121.88 / 112.5 / 150      13:12:16  15.99 m
    V1    200 / 185.71 / 157.14     14:13:11  10.49 m
    K5    133.33 / 80 / 60          20:12:9   22.48 m
    L1    200 / 177.78 / 20         90:80:9   67.45 m
    L2    200 / 100 / 20            10:5:1     7.49 m
Instead of a preset you can give 1 to 3 frequencies in MHz separated by commas, e.g. 150,20.

Black: no depth (invalid, or confidence below the threshold). The color map runs from dark blue (near) to dark red
(the maximum depth: --max-depth, 10 m by default, or the unambiguous range of the frequencies when it is shorter).
Depth beyond it is set to 0: in a scene that ends within it, such depth is a phase unwrapping error.
When the sensor of the device runs other frequencies, the device restarts once (~6 s) at the pipeline start.

Usage:
    python tof_modulation_presets.py K1
    python tof_modulation_presets.py 161.904762,152.380952,200 --threshold 60 --max-depth 8000 --device <IP or MxID>

The slider under the image sets the confidence threshold. Press 'q' to quit.
"""

import argparse
import sys

import cv2
import numpy as np
import depthai as dai

# Each preset: base frequency in MHz and the integer multiples of it
PRESETS = {
    "1F": (20, [1]),
    "2F": (20, [4, 3]),
    "2F200": (20, [10, 1]),
    "DNES": (200 / 9, [9, 8, 6]),
    "K1": (100 / 9, [16, 15, 12]),
    "A3": (100 / 9, [13, 12, 16]),
    "R13": (100 / 9, [10, 9, 13]),
    "P5": (155 / 13, [10, 9, 13]),
    "P1": (200 / 17, [17, 16, 13]),
    "T2": (200 / 21, [17, 16, 21]),
    "K2": (80 / 9, [20, 15, 9]),
    "A1": (80 / 9, [15, 14, 9]),
    "A2": (80 / 9, [15, 14, 20]),
    "Q4": (150 / 16, [13, 12, 16]),
    "V1": (100 / 7, [14, 13, 11]),
    "K5": (20 / 3, [20, 12, 9]),
    "L1": (20 / 9, [90, 80, 9]),
    "L2": (20, [10, 5, 1]),
}
FPS = 10  # A 100 Mbit/s link carries ~11 depth frames/s; more fps only queue up and add latency


def floatGcd(a, b):
    """Greatest common divisor of two frequencies, with the tolerance of the phase unwrapping of the depth processing"""
    tolerance = 1e-5 * min(a, b) + 1.0
    while b > tolerance:
        a, b = b, a % b
    return a


def main():
    parser = argparse.ArgumentParser(description="ToF depth at a preset of modulation frequencies")
    parser.add_argument("preset", nargs="?", default="K1", help=f"One of {', '.join(PRESETS)}, or 1 to 3 frequencies in MHz such as 150,20")
    parser.add_argument("--threshold", type=int, default=40, help="Initial confidence threshold, 0-255")
    parser.add_argument("--max-depth", type=float, default=10000.0, help="Depth beyond this, in mm, is set to 0")
    parser.add_argument("--device", default=None, help="IP address or device ID; default: the first device found")
    args = parser.parse_args()
    preset = args.preset.upper()

    if preset in PRESETS:
        baseMHz, multiples = PRESETS[preset]
    else:
        try:
            frequencies = [float(f) for f in preset.split(",")]
        except ValueError:
            sys.exit(f"Unknown preset {preset}: use one of {', '.join(PRESETS)}, or frequencies in MHz such as 150,20")
        baseMHz = frequencies[0]
        for f in frequencies[1:]:
            baseMHz = floatGcd(baseMHz, f)
        multiples = [f / baseMHz for f in frequencies]
    # DNES asks for no frequencies: the sensor runs its default binary (200 / 177.78 / 133.33 MHz)
    frequenciesMHz = [] if preset == "DNES" else [baseMHz * m for m in multiples]
    rangeMm = 299792458 / (2 * baseMHz * 1e6) * 1000  # Unambiguous range: c / (2 * base frequency)
    maxDepthMm = min(rangeMm, args.max_depth)

    device = dai.Device(dai.DeviceInfo(args.device)) if args.device else dai.Device()
    with dai.Pipeline(device) as pipeline:
        tof = pipeline.create(dai.node.ToF).build(dai.CameraBoardSocket.AUTO, dai.ToFConfig.Profile.MID_RANGE, FPS, frequenciesMHz)
        inUse = [round(f, 3) for f in tof.tofBaseNode.getModulationFrequencies()] or "default"
        print(f"{preset}: range {rangeMm:.0f} mm, maximum depth {maxDepthMm:.0f} mm, modulation frequencies: {inUse} MHz")
        depthQueue = tof.depth.createOutputQueue(maxSize=4, blocking=False)
        confidenceQueue = tof.confidence.createOutputQueue(maxSize=4, blocking=False)

        window = f"depth {preset}"
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        cv2.createTrackbar("confidence", window, args.threshold, 255, lambda value: None)

        pipeline.start()
        confidences = {}
        while pipeline.isRunning():
            # Pair each depth frame with the confidence frame of the same sequence number
            depth = depthQueue.get()
            for c in confidenceQueue.tryGetAll():
                confidences[c.getSequenceNum()] = c
            confidence = confidences.pop(depth.getSequenceNum(), None)
            if confidence is None:
                confidence = confidenceQueue.get()
                if confidence.getSequenceNum() != depth.getSequenceNum():
                    confidences[confidence.getSequenceNum()] = confidence
                    continue
            confidences = {s: c for s, c in confidences.items() if s > depth.getSequenceNum()}

            threshold = cv2.getTrackbarPos("confidence", window)
            frame = depth.getFrame().copy()
            frame[confidence.getCvFrame() < threshold] = 0
            frame[frame >= maxDepthMm] = 0
            valid = frame[frame > 0]
            median = np.median(valid) if valid.size else 0
            print(f"\rthreshold {threshold:3d}  valid {valid.size / frame.size:5.1%}  median {median:6.0f} mm  max {frame.max():6d} mm   ", end="", flush=True)

            cv2.imshow(window, dai.utility.colorizeDepthFrame(frame, 100.0, maxDepthMm, useLog=True))
            if cv2.waitKey(1) == ord("q"):
                break
    print()


if __name__ == "__main__":
    main()
