"""Checks for Python Stable ABI (cp312-abi3) module naming and wheel combining."""

import importlib.util
from pathlib import Path
import sys
import zipfile

import depthai as dai
import depthai_pybind11_tests as native_tests
import pytest


def _load_combine_wheels():
    script = Path(__file__).resolve().parents[1] / "ci" / "combine_wheels.py"
    spec = importlib.util.spec_from_file_location("combine_wheels", script)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _make_wheel(path: Path, files: dict[str, bytes]) -> None:
    with zipfile.ZipFile(path, "w") as wheel:
        for name, data in files.items():
            wheel.writestr(name, data)


def test_stable_abi_extension_suffix():
    if not native_tests.stable_abi_build:
        pytest.skip("Requires DEPTHAI_PYTHON_STABLE_ABI=ON")

    for module in (dai, native_tests):
        filename = Path(module.__file__).name
        if sys.platform == "win32":
            assert filename == f"{module.__name__}.pyd", filename
        else:
            assert ".abi3" in filename and filename.endswith(".so"), filename


def test_combine_wheels_extension_detection():
    cw = _load_combine_wheels()

    assert cw._is_python_extension_so("depthai.cpython-39-x86_64-linux-gnu.so")
    assert cw._is_python_extension_so("depthai.cpython-315t-aarch64-linux-gnu.so")
    assert cw._is_python_extension_so("depthai.abi3.so")
    assert cw._is_python_extension_so("depthai.abi3-x86_64-linux-gnu.so")
    assert cw._is_python_extension_so("depthai.abi3t.so")

    assert not cw._is_python_extension_so("libdepthai-core.so")
    assert not cw._is_python_extension_so("libopencv_core.so.410")
    assert not cw._is_python_extension_so("depthai.pyd")


def test_combine_wheels_tags_with_abi3():
    cw = _load_combine_wheels()

    infos = [
        cw.WheelInfo.from_wheel_name("depthai-3.5.0-cp312-abi3-manylinux_2_28_x86_64.whl"),
        cw.WheelInfo.from_wheel_name("depthai-3.5.0-cp39-cp39-manylinux_2_28_x86_64.whl"),
        cw.WheelInfo.from_wheel_name("depthai-3.5.0-cp315-cp315t-manylinux_2_28_x86_64.whl"),
        cw.WheelInfo.from_wheel_name("depthai-3.5.0-cp311-cp311-manylinux_2_28_x86_64.whl"),
        cw.WheelInfo.from_wheel_name("depthai-3.5.0-cp310-cp310-manylinux_2_28_x86_64.whl"),
    ]
    combined = cw.WheelInfo.combine(infos)
    assert combined.wheel_name == (
        "depthai-3.5.0-cp39.cp310.cp311.cp312.cp315-cp39.cp310.cp311.abi3.cp315t-manylinux_2_28_x86_64.whl"
    )

    single = cw.WheelInfo.combine([infos[0]])
    assert single.wheel_name == "depthai-3.5.0-cp312-abi3-manylinux_2_28_x86_64.whl"

    duplicate_py = cw.WheelInfo.combine([
        cw.WheelInfo.from_wheel_name("depthai-3.5.0-cp315-cp315-manylinux_2_28_x86_64.whl"),
        cw.WheelInfo.from_wheel_name("depthai-3.5.0-cp315-cp315t-manylinux_2_28_x86_64.whl"),
    ])
    assert duplicate_py.python_tag == "cp315"
    assert duplicate_py.abi_tag == "cp315.cp315t"


def test_combine_wheels_linux_keeps_abi3_extension(tmp_path, monkeypatch):
    cw = _load_combine_wheels()
    monkeypatch.setattr(cw, "_replace_needed", lambda lib_path, name_map: None)

    in_dir = tmp_path / "in"
    out_dir = tmp_path / "out"
    in_dir.mkdir()
    out_dir.mkdir()

    wheel_meta = b"Wheel-Version: 1.0\nGenerator: test\nRoot-Is-Purelib: false\nTag: cp311-cp311-manylinux_2_28_x86_64\n"
    _make_wheel(
        in_dir / "depthai-3.5.0-cp311-cp311-manylinux_2_28_x86_64.whl",
        {
            "depthai.cpython-311-x86_64-linux-gnu.so": b"cp311-ext",
            "libdepthai-core.so": b"duplicate-root-so",
            "depthai.libs/libdepthai-core-aaaa1111.so": b"core-lib",
            "depthai-3.5.0.dist-info/WHEEL": wheel_meta,
            "depthai-3.5.0.dist-info/METADATA": b"Name: depthai\nVersion: 3.5.0\n",
        },
    )
    _make_wheel(
        in_dir / "depthai-3.5.0-cp312-abi3-manylinux_2_28_x86_64.whl",
        {
            "depthai.abi3.so": b"abi3-ext",
            "libdepthai-core.so": b"duplicate-root-so",
            "depthai.libs/libdepthai-core-bbbb2222.so": b"core-lib",
            "depthai-3.5.0.dist-info/WHEEL": wheel_meta.replace(b"cp311-cp311", b"cp312-abi3"),
            "depthai-3.5.0.dist-info/METADATA": b"Name: depthai\nVersion: 3.5.0\n",
        },
    )

    cw._combine_wheels_linux(str(in_dir), str(out_dir), strip=False)

    combined = out_dir / "depthai-3.5.0-cp311.cp312-cp311.abi3-manylinux_2_28_x86_64.whl"
    assert combined.is_file()
    with zipfile.ZipFile(combined) as zf:
        names = set(zf.namelist())
        assert "depthai.cpython-311-x86_64-linux-gnu.so" in names
        assert "depthai.abi3.so" in names
        assert "libdepthai-core.so" not in names
        wheel_text = zf.read("depthai-3.5.0.dist-info/WHEEL").decode()
        assert "Tag: cp311-cp311-manylinux_2_28_x86_64" in wheel_text
        assert "Tag: cp312-abi3-manylinux_2_28_x86_64" in wheel_text


def test_combine_wheels_macos_keeps_abi3_extension(tmp_path):
    cw = _load_combine_wheels()

    in_dir = tmp_path / "in"
    out_dir = tmp_path / "out"
    in_dir.mkdir()
    out_dir.mkdir()

    wheel_meta = b"Wheel-Version: 1.0\nGenerator: test\nRoot-Is-Purelib: false\nTag: cp312-abi3-macosx_11_0_arm64\n"
    _make_wheel(
        in_dir / "depthai-3.5.0-cp312-abi3-macosx_11_0_arm64.whl",
        {
            "depthai.abi3.so": b"abi3-ext",
            "libextra.dylib": b"duplicate-dylib",
            "palace.dylibs/libdepthai-core.dylib": b"core-dylib",
            "depthai-3.5.0.dist-info/WHEEL": wheel_meta,
            "depthai-3.5.0.dist-info/METADATA": b"Name: depthai\nVersion: 3.5.0\n",
        },
    )

    cw._combine_wheels_macos(str(in_dir), str(out_dir), strip=False)

    combined = out_dir / "depthai-3.5.0-cp312-abi3-macosx_11_0_arm64.whl"
    assert combined.is_file()
    with zipfile.ZipFile(combined) as zf:
        names = set(zf.namelist())
        assert "depthai.abi3.so" in names
        assert "libextra.dylib" not in names
        assert "palace.dylibs/libdepthai-core.dylib" in names
