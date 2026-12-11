#!/usr/bin/env python3
"""
Turn the JSON output of run.py into a Markdown report.

    python3 tests/performance/run.py | python3 tests/performance/to_markdown.py
    python3 tests/performance/to_markdown.py result.json > result.md
"""

import argparse
import json
import sys
from typing import Any, Dict, List

# JSON key of a system metric -> column title. Metrics that no benchmark reports get no column.
SYSTEM_COLUMNS = {
    "cpu_pct": "CPU %",
    "process_cpu_pct": "Process CPU %",
    "leon_css_cpu_pct": "Leon CSS %",
    "leon_mss_cpu_pct": "Leon MSS %",
    "gpu_pct": "GPU %",
    "dsp_hvx_pct": "DSP HVX %",
    "dsp_hmx_pct": "DSP HMX %",
    "process_mem_mib": "Process RAM MiB",
    "ddr_used_mib": "DDR MiB",
    "cmx_used_kib": "CMX KiB",
    "chip_temp_c": "Temp °C",
}


def table(header: List[str], rows: List[List[str]]) -> str:
    lines = [header, ["---"] * len(header)] + rows
    return "\n".join("| " + " | ".join(line) + " |" for line in lines)


def mean(stats: Any, digits: int = 1) -> str:
    return "-" if not stats else f"{stats['mean']:.{digits}f}"


def mean_stdev(stats: Any, digits: int = 1) -> str:
    return "-" if not stats else f"{stats['mean']:.{digits}f} ± {stats['stdev']:.{digits}f}"


def info_line(title: str, values: Dict[str, Any]) -> str:
    return f"- **{title}:** " + ", ".join(f"{k} `{v}`" for k, v in values.items() if v is not None)


def results_table(benchmarks: Dict[str, Dict[str, Any]]) -> str:
    """The results of the benchmarks of one node."""
    columns = [key for key in SYSTEM_COLUMNS if any(b["system"].get(key) for b in benchmarks.values())]
    return table(
        ["Benchmark", "Status", "FPS", "Latency ms"] + [SYSTEM_COLUMNS[c] for c in columns],
        [
            [name, b["status"] if b["status"] in ("ok", "skipped") else f"**{b['status']}**", mean_stdev(b["fps"], 2), mean_stdev(b["latency_ms"])]
            + [mean(b["system"].get(c)) for c in columns]
            for name, b in benchmarks.items()
        ],
    )


def to_markdown(document: Dict[str, Any]) -> str:
    device = document.get("device") or {}
    parts = [
        f"# Performance: {device.get('product_name') or device.get('name') or 'no device'}",
        "\n".join(
            [
                info_line("Device", device) if device else "- **Device:** none connected",
                info_line("DepthAI", {k: v for k, v in document["depthai"].items() if k != "module"}),
                info_line("Host", document["host"]),
            ]
        ),
        "FPS and latency are mean ± standard deviation over the reports; the other columns are means.",
    ]
    errors = []
    for node, benchmarks in document["benchmarks"].items():
        parts += [f"## {node}", results_table(benchmarks)]
        errors += [f"- **{name}:** {b['error']}" for name, b in benchmarks.items() if b["status"] not in ("ok", "skipped")]
    if errors:
        parts += ["## Errors", "\n".join(errors)]
    return "\n\n".join(parts) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("json", nargs="?", help="JSON file from run.py (default: stdin)")
    args = parser.parse_args()
    with open(args.json) if args.json else sys.stdin as f:
        document = json.load(f)
    sys.stdout.write(to_markdown(document))


if __name__ == "__main__":
    main()
