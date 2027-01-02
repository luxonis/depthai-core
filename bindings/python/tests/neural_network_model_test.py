"""Host-only tests for loading neural network models from memory and paths."""

from itertools import product
from pathlib import Path

import pytest

from depthai_pybind11_tests import neural_network_model as m

MODEL_DATA = bytes(range(256))


@pytest.mark.parametrize("keyword", [False, True])
@pytest.mark.parametrize("model_type,data", [*product((bytes, bytearray, list), (b"", MODEL_DATA)), (str, MODEL_DATA), (Path, MODEL_DATA)])
def test_set_other_model_format(tmp_path, model_type, data, keyword):
    nn = m.create_neural_network()
    if model_type in (str, Path):
        path = tmp_path / "model.dlc"
        path.write_bytes(data)
        name, model = "path", model_type(path)
    else:
        name, model = "model", model_type(data)

    if keyword:
        nn.setOtherModelFormat(**{name: model})
    else:
        nn.setOtherModelFormat(model)
    if model_type in (bytearray, list):
        model.clear()

    assert bytes(nn.getAssetManager().get("__model").data) == data
