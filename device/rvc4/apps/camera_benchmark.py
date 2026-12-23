#!/usr/bin/env python3
import json
import os
import sys
import time

import depthai as dai


def process_cpu_seconds():
    with open("/proc/self/stat") as stat:
        fields = stat.read().rsplit(")", 1)[1].split()
    return (int(fields[11]) + int(fields[12])) / os.sysconf("SC_CLK_TCK")


def system_cpu_jiffies():
    with open("/proc/stat") as stat:
        values = [int(value) for value in stat.readline().split()[1:9]]
    total = sum(values)
    return total - values[3] - values[4], total


def rss_mib(pid="self"):
    try:
        with open(f"/proc/{pid}/status") as status:
            for line in status:
                if line.startswith("VmRSS:"):
                    return int(line.split()[1]) / 1024
    except OSError:
        pass
    return 0.0


def firmware_rss_mib():
    rss = 0.0
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            with open(f"/proc/{pid}/comm") as comm:
                if comm.read().startswith("depthai-device-"):
                    rss += rss_mib(pid)
        except OSError:
            pass
    return rss


def percentile(values, p):
    values = sorted(values)
    return values[min(len(values) - 1, int(p * len(values)))] if values else 0.0


def main():
    width, height = (int(sys.argv[1]), int(sys.argv[2])) if len(sys.argv) > 2 else (1920, 1080)
    fps = float(sys.argv[3]) if len(sys.argv) > 3 else 30.0
    seconds = int(sys.argv[4]) if len(sys.argv) > 4 else 20
    over_xlink = len(sys.argv) > 5 and sys.argv[5] == "xlink"

    device = dai.Device(dai.DeviceInfo.local()) if over_xlink else dai.Device()
    with dai.Pipeline(device) as pipeline:
        camera = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        queue = camera.requestOutput((width, height), dai.ImgFrame.Type.NV12, dai.ImgResizeMode.CROP, fps).createOutputQueue(8, False)
        pipeline.start()

        warmup_end = time.monotonic() + 3
        while time.monotonic() < warmup_end:
            queue.get()

        latencies, frames, missed, last_sequence = [], 0, 0, -1
        cpu_start, system_start = process_cpu_seconds(), system_cpu_jiffies()
        start = time.monotonic()
        while time.monotonic() < start + seconds:
            frame = queue.get()
            latencies.append((dai.Clock.now() - frame.getTimestamp()).total_seconds() * 1000)
            sequence = frame.getSequenceNum()
            if last_sequence >= 0 and sequence > last_sequence + 1:
                missed += sequence - last_sequence - 1
            last_sequence = sequence
            frames += 1
        wall = time.monotonic() - start
        cpu = process_cpu_seconds() - cpu_start
        system_end = system_cpu_jiffies()
        result = {
            "mode": "xlink" if over_xlink else "in-process",
            "language": "python",
            "width": width,
            "height": height,
            "fps_requested": fps,
            "seconds": round(wall, 1),
            "frames": frames,
            "fps": round(frames / wall, 2),
            "missed": missed,
            "latency_ms": {
                "mean": round(sum(latencies) / len(latencies), 2) if latencies else 0.0,
                "p50": round(percentile(latencies, 0.5), 2),
                "p95": round(percentile(latencies, 0.95), 2),
                "max": round(percentile(latencies, 1.0), 2),
            },
            "app_cpu_percent": round(100 * cpu / wall, 1),
            "system_cpu_percent": round(100 * (system_end[0] - system_start[0]) / (system_end[1] - system_start[1]), 1),
            "app_rss_mib": round(rss_mib(), 1),
            "firmware_rss_mib": round(firmware_rss_mib(), 1) if over_xlink else 0.0,
        }
        print(json.dumps(result))


if __name__ == "__main__":
    main()
