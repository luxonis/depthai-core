"""dai2dai proof of concept: one depthai pipeline across several depthai processes.

See poc/dai2dai/README.md for what it shows and what it leaves out.
"""

from .api import DeviceRef, Pipeline, runningOnDevice, serve
from .graph import MASTER
from .protocol import PROTOCOL_VERSION

__all__ = ["DeviceRef", "MASTER", "PROTOCOL_VERSION", "Pipeline", "runningOnDevice", "serve"]
