import depthai as dai
import pytest


def test_pipeline_task_queue_settings():
    pipeline = dai.Pipeline(False)
    assert pipeline.getTaskQueueBlocking()
    pipeline.setTaskQueueMaxSize(8)
    assert pipeline.getTaskQueueMaxSize() == 8
    pipeline.setTaskQueueBlocking(False)
    assert not pipeline.getTaskQueueBlocking()
    with pytest.raises(ValueError):
        pipeline.setTaskQueueMaxSize(0)
