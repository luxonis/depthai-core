#!/usr/bin/env python3
"""
Run the performance benchmarks on one device and print the results as JSON.

    python3 tests/performance/run.py                          # all benchmarks
    python3 tests/performance/run.py stereo_400p stereo_800p  # only these
    python3 tests/performance/run.py --list
    python3 tests/performance/run.py --device <ip or device id> > result.json

The JSON document is the only text on stdout. The progress and the logs of
the library go to stderr. The exit code is 1 when a benchmark failed or timed out.
"""

import argparse
import json
import os
import platform
import sys

import depthai as dai

from benchmarks import BENCHMARKS


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("benchmarks", nargs="*", metavar="NAME", help="Benchmarks to run (default: all)")
    parser.add_argument("--list", action="store_true", help="Print the names of the benchmarks and exit")
    parser.add_argument("--device", help="Device IP, device ID or name (default: the first device found)")
    parser.add_argument("--reports", type=int, default=5, help="Benchmark reports to measure, 100 messages each")
    args = parser.parse_args()

    if args.list:
        print("\n".join(BENCHMARKS))
        return 0
    names = args.benchmarks or list(BENCHMARKS)
    unknown = [n for n in names if n not in BENCHMARKS]
    if unknown:
        parser.error(f"unknown benchmark: {', '.join(unknown)} (available: {', '.join(BENCHMARKS)})")

    # The library logs to stdout. Send that to stderr and keep stdout for the JSON document.
    sys.stdout.flush()
    json_out = os.fdopen(os.dup(1), "w")
    os.dup2(2, 1)

    results = {}  # node -> benchmark name -> result
    devices = []
    for name in names:
        print(f"[{name}] running...", file=sys.stderr, flush=True)
        benchmark = BENCHMARKS[name]
        result = benchmark.run(device_id=args.device, num_reports=args.reports)
        fps = result["fps"]["mean"] if result["fps"] else None
        print(f"[{name}] {result['status']} fps={fps} {result['error'] or ''}", file=sys.stderr, flush=True)
        devices.append(result.pop("device"))  # all benchmarks run on the same device: report it once
        results.setdefault(benchmark.node, {})[name] = result

    device = next((d for d in devices if d), None)
    firmware = {"RVC2": dai.__device_version__, "RVC4": dai.__device_rvc4_version__}
    document = {
        "depthai": {
            "version": dai.__version__,
            "commit": dai.__commit__ or None,
            "module": dai.__file__,
            "device_firmware": firmware.get((device or {}).get("platform")),
        },
        "host": {"os": platform.platform(), "arch": platform.machine(), "python": platform.python_version()},
        "device": device,
        "benchmarks": results,
    }
    json.dump(document, json_out, indent=2)
    json_out.write("\n")
    json_out.close()
    return 0 if all(r["status"] in ("ok", "skipped") for group in results.values() for r in group.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
