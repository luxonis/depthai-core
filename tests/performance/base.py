"""Base class of the performance benchmarks and the JSON form of a result."""

import dataclasses
import statistics
import time
from typing import Any, Dict, List, Optional, Tuple

import depthai as dai

MESSAGES_PER_REPORT = 100  # BenchmarkIn sends one report for this many messages
WARMUP_REPORTS = 1  # reports dropped at the start of a benchmark
TIMEOUT_S = 120.0  # for one benchmark


def _stats(values: List[float], digits: int = 3) -> Optional[Dict[str, float]]:
    """mean / min / max / stdev of the samples, None when there are no samples."""
    if not values:
        return None
    return {
        "mean": round(statistics.mean(values), digits),
        "min": round(min(values), digits),
        "max": round(max(values), digits),
        "stdev": round(statistics.stdev(values), digits) if len(values) > 1 else 0.0,
    }


def _to_json(value: Any) -> Any:
    """Make benchmark parameters JSON friendly (enums -> names, tuples -> lists)."""
    if isinstance(value, (str, int, float, bool)) or value is None:
        return value
    if isinstance(value, (list, tuple)):
        return [_to_json(v) for v in value]
    if isinstance(value, dict):
        return {k: _to_json(v) for k, v in value.items()}
    return getattr(value, "name", str(value))


def _try(fn):
    try:
        return fn()
    except Exception:
        return None


def system_metrics(infos: List[Any]) -> Dict[str, Any]:
    """Summarize the SystemLogger messages. The metrics depend on the platform."""
    if not infos:
        return {}
    mib = 1024**2

    def metric(get, scale: float = 1.0):
        # The device reports -1 for a counter that it does not have
        return _stats([get(i) * scale for i in infos if get(i) >= 0], digits=2)

    metrics = {
        "ddr_used_mib": metric(lambda i: i.ddrMemoryUsage.used, 1 / mib),
        "ddr_total_mib": round(infos[-1].ddrMemoryUsage.total / mib, 1),
        "chip_temp_c": metric(lambda i: i.chipTemperature.average),
    }
    if hasattr(infos[0], "cpuAvgUsage"):  # RVC4
        metrics.update(
            {
                "cpu_pct": metric(lambda i: i.cpuAvgUsage.average, 100),
                "process_cpu_pct": metric(lambda i: i.processCpuAvgUsage.average, 100),
                "process_mem_mib": metric(lambda i: i.processMemoryUsage, 1 / 1024),  # KiB
                # Older depthai versions do not have these fields
                "gpu_pct": metric(lambda i: getattr(i, "gpuUtilizationPercent", -1)),
                "dsp_hvx_pct": metric(lambda i: getattr(i, "dspHvxActivityPercent", -1)),
                "dsp_hmx_pct": metric(lambda i: getattr(i, "dspHmxActivityPercent", -1)),
            }
        )
    else:  # RVC2
        metrics.update(
            {
                "leon_css_cpu_pct": metric(lambda i: i.leonCssCpuUsage.average, 100),
                "leon_mss_cpu_pct": metric(lambda i: i.leonMssCpuUsage.average, 100),
                "cmx_used_kib": metric(lambda i: i.cmxMemoryUsage.used, 1 / 1024),
            }
        )
    return metrics


def device_info(device: dai.Device) -> Dict[str, Any]:
    return {
        "id": _try(device.getDeviceId),
        "name": _try(device.getDeviceName),
        "product_name": _try(device.getProductName),
        "platform": _try(device.getPlatformAsString),
        "os_version": _try(lambda: str(device.getOSVersion())) or None,  # RVC4 only
        "connection": _try(lambda: device.getDeviceInfo().protocol.name),
    }


def connect(device_id: Optional[str], timeout_s: float = 30.0) -> dai.Device:
    """Connect, and retry while the device reboots after the previous benchmark."""
    deadline = time.monotonic() + timeout_s
    while True:
        try:
            return dai.Device(device_id) if device_id else dai.Device()
        except RuntimeError:
            if time.monotonic() > deadline:
                raise
            time.sleep(1.0)


class PerformanceBenchmark:
    """
    Measures the FPS and the latency of one output, and the load of the device.

    A benchmark is a dataclass: its fields are the parameters of the tested
    node, and ``create_output`` builds the node from them.
    """

    node = ""  # name of the tested node, e.g. "StereoDepth": the results are grouped by it

    platforms: Tuple[str, ...] = ("RVC2", "RVC4")  # the benchmark is skipped on other devices

    def create_output(self, pipeline: dai.Pipeline) -> dai.Node.Output:
        """Create the tested node in ``pipeline`` and return the output to measure."""
        raise NotImplementedError

    def run(self, device_id: Optional[str] = None, num_reports: int = 5) -> Dict[str, Any]:
        """Measure ``num_reports`` benchmark reports and return the result. Does not raise."""
        result = {
            "params": _to_json({f.name: getattr(self, f.name) for f in dataclasses.fields(self)}),
            "status": "ok",  # ok | skipped | timeout | error
            "error": None,
            "device": None,
            "fps": None,
            "latency_ms": None,
            "system": {},
        }
        started = time.monotonic()
        try:
            with connect(device_id) as device:
                result["device"] = device_info(device)
                if result["device"]["platform"] not in self.platforms:
                    result["status"] = "skipped"
                    result["error"] = f"runs only on {', '.join(self.platforms)}"
                    return result
                reports, system = self._measure(device, num_reports)
            result["fps"] = _stats([r.fps for r in reports])
            result["latency_ms"] = _stats([r.averageLatency * 1000 for r in reports])
            result["system"] = system_metrics(system)
            if len(reports) < num_reports:
                result["status"] = "timeout"
                result["error"] = f"{len(reports)} of {num_reports} reports in {TIMEOUT_S:g} s"
        except Exception as e:  # the next benchmark must still run
            result["status"] = "error"
            result["error"] = f"{type(e).__name__}: {e}"
        finally:
            result["duration_s"] = round(time.monotonic() - started, 1)
        return result

    def _measure(self, device: dai.Device, num_reports: int) -> Tuple[List[dai.BenchmarkReport], List[Any]]:
        """Run the pipeline and return the benchmark reports and the SystemLogger messages."""
        with dai.Pipeline(device) as pipeline:
            benchmark = pipeline.create(dai.node.BenchmarkIn)
            benchmark.sendReportEveryNMessages(MESSAGES_PER_REPORT)
            benchmark.logReportsAsWarnings(False)
            self.create_output(pipeline).link(benchmark.input)
            report_queue = benchmark.report.createOutputQueue()

            logger = pipeline.create(dai.node.SystemLogger)
            logger.setRate(1.0)
            system_queue = logger.out.createOutputQueue(maxSize=8, blocking=False)

            pipeline.start()
            reports: List[dai.BenchmarkReport] = []
            system: List[Any] = []
            warmup = WARMUP_REPORTS
            deadline = time.monotonic() + TIMEOUT_S
            while pipeline.isRunning() and len(reports) < num_reports and time.monotonic() < deadline:
                report = report_queue.tryGet()
                if report is None:
                    time.sleep(0.01)
                    continue
                samples = system_queue.tryGetAll()
                if warmup > 0:  # a warm-up report and its samples are dropped
                    warmup -= 1
                    continue
                reports.append(report)
                system.extend(samples)
            return reports, system
