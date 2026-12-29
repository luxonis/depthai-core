# -*- coding: utf-8 -*-
import sys
from pathlib import Path

import pytest

import depthai as dai

@pytest.mark.parametrize("path_type", [str, Path])
def test_utf8_path_asset_manager(tmp_path, path_type):

    FILE_CONTENTS="Hello World 👍"

    tmp_sneaky_file_dir = tmp_path / "UTF-8 dir 🙈🙉🙉"
    tmp_sneaky_file_dir.mkdir()
    tmp_sneaky_file_path = tmp_sneaky_file_dir / "sneaky 👍 čćšđžĆČLpđšlčk file.txt"
    tmp_sneaky_file_path.write_bytes(FILE_CONTENTS.encode("utf-8"))

    assetManager = dai.AssetManager()
    asset = assetManager.set('test', path_type(tmp_sneaky_file_path))
    assert(bytes(asset.data) == FILE_CONTENTS.encode("utf-8"))
