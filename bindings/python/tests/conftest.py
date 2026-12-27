# -*- coding: utf-8 -*-
"""pytest configuration."""

import os
import sys

import pytest

# Early diagnostic for failed imports
import depthai  # noqa: F401  # Supplies SDK symbols for the macOS test helper.
import depthai_pybind11_tests  # noqa: F401


def _check_gil_disabled():
    if os.environ.get("DEPTHAI_REQUIRE_GIL_DISABLED") == "1":
        if not hasattr(sys, "_is_gil_enabled") or sys._is_gil_enabled():
            raise pytest.UsageError("This test run requires a free-threaded Python with the GIL disabled")


def pytest_sessionstart(session):
    _check_gil_disabled()


def pytest_sessionfinish(session, exitstatus):
    _check_gil_disabled()
