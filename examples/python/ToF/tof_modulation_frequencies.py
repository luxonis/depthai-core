#!/usr/bin/env python3
"""ToF depth with modulation frequencies of your choice (RVC4).

Give 1 to 3 frequencies in MHz, one for each sensor context. Their number selects the sensor mode.
When the sensor of the device runs other frequencies, the device restarts once at the pipeline start
and the host reconnects to it.

Usage:
    python tof_modulation_frequencies.py 150 20
    python tof_modulation_frequencies.py 200 185.714286 157.142857

Press 'q' to quit.
"""

import argparse

import cv2
import depthai as dai


def main():
    parser = argparse.ArgumentParser(description="ToF depth with given modulation frequencies")
    parser.add_argument("frequencies", type=float, nargs="*", default=[150.0, 20.0], help="1 to 3 modulation frequencies in MHz")
    parser.add_argument("--max-depth", type=float, default=15000.0, help="Upper end of the color map in mm")
    args = parser.parse_args()

    pipeline = dai.Pipeline()
    tof = pipeline.create(dai.node.ToF).build(
        boardSocket=dai.CameraBoardSocket.AUTO,
        profile=dai.ToFConfig.Profile.MID_RANGE,
        fps=None,
        modulationFrequenciesMHz=args.frequencies,
    )
    print(f"Modulation frequencies: {tof.tofBaseNode.getModulationFrequencies()} MHz")

    depthQueue = tof.depth.createOutputQueue()

    with pipeline as p:
        p.start()
        while p.isRunning():
            depth = depthQueue.get()
            cv2.imshow("depth", dai.utility.colorizeDepthFrame(depth, 100.0, args.max_depth, useLog=True).getCvFrame())
            if cv2.waitKey(1) == ord("q"):
                break


if __name__ == "__main__":
    main()
