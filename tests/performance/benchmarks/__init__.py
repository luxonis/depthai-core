"""
The performance benchmarks, one module per node.

To add benchmarks of a node, add a module ``<Node>.py`` here with a
``PerformanceBenchmark`` subclass and a ``BENCHMARKS`` dict of its named
configurations. Every module of this package is loaded automatically.
"""

import importlib
import pkgutil
from typing import Dict

from base import PerformanceBenchmark

BENCHMARKS: Dict[str, PerformanceBenchmark] = {}
for _module in sorted(m.name for m in pkgutil.iter_modules(__path__)):
    for _name, _benchmark in importlib.import_module(f"{__name__}.{_module}").BENCHMARKS.items():
        if _name in BENCHMARKS:
            raise RuntimeError(f"Benchmark name '{_name}' is defined twice (second time in {_module}.py)")
        BENCHMARKS[_name] = _benchmark
