"""SyncConfig message and Sync.inputConfig, with the Sync node running on the host."""
from datetime import timedelta

import depthai as dai
import pytest


def make_buffer(sequence_num, timestamp):
    buffer = dai.Buffer()
    buffer.setSequenceNum(sequence_num)
    buffer.setTimestamp(timestamp)
    buffer.setTimestampDevice(timestamp)
    return buffer


def test_sync_node_deprecated_sync_attempts_keyword():
    with dai.Pipeline(False) as pipeline:
        sync = pipeline.create(dai.node.Sync)
        with pytest.warns(FutureWarning, match="maxDataSize"):
            sync.setSyncAttempts(maxDataSize=3)  # The keyword of older releases
        assert sync.getSyncAttempts() == 3
        sync.setSyncAttempts(syncAttempts=2)  # The keyword is the name of the C++ parameter
        assert sync.getSyncAttempts() == 2
        sync.setSyncAttempts(4)
        assert sync.getSyncAttempts() == 4
        sync.setSyncThreshold(syncThreshold=timedelta(milliseconds=3))
        assert sync.getSyncThreshold() == timedelta(milliseconds=3)


def test_sync_applies_config_on_host():
    with dai.Pipeline(False) as pipeline:
        sync = pipeline.create(dai.node.Sync)
        sync.setRunOnHost(True)
        sync.setSyncThreshold(timedelta(milliseconds=1))
        left = sync.inputs["left"].createInputQueue()
        right = sync.inputs["right"].createInputQueue()
        config_queue = sync.inputConfig.createInputQueue()
        out = sync.out.createOutputQueue(maxSize=4, blocking=False)
        pipeline.start()

        config = dai.SyncConfig()
        assert config.getSyncThreshold() is None
        assert config.getSyncAttempts() is None
        config.setSyncAttempts(3)
        assert config.syncAttempts == 3
        config.syncAttempts = None
        config.setSyncThreshold(timedelta(milliseconds=60))
        assert config.syncThresholdNs == 60_000_000
        assert config.getSyncThreshold() == timedelta(milliseconds=60)
        config_queue.send(config)

        # Pairs 50 ms apart are only in sync with the threshold of the config, not with the 1 ms at the start. Each
        # input queue forwards on its own thread, so the config can reach the node after the first pair: send pairs
        # until a group comes out.
        group = None
        for pair in range(10):
            base = timedelta(seconds=1) + pair * timedelta(milliseconds=200)
            left.send(make_buffer(2 * pair, base))
            right.send(make_buffer(2 * pair + 1, base + timedelta(milliseconds=50)))
            group = out.get(timeout=timedelta(milliseconds=200))
            if group is not None:
                break
        assert group is not None
        # Both messages come from the same pair
        assert group["left"].getSequenceNum() + 1 == group["right"].getSequenceNum()
