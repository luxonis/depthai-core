import doctest
import importlib.util
import os
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch
import zipfile


REPO_ROOT = Path(__file__).resolve().parents[2]
COMBINE_WHEELS_PATH = REPO_ROOT / "bindings" / "python" / "ci" / "combine_wheels.py"


def _load_combine_wheels():
    spec = importlib.util.spec_from_file_location("combine_wheels_under_test", COMBINE_WHEELS_PATH)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _create_fake_windows_wheel(folder: Path, wheel_name: str, pyd_name: str, dll_names: list[str]):
    wheel_path = folder / wheel_name
    dist_info = "depthai-3.0.0.dist-info"
    data_dir = "depthai-3.0.0.data"
    with zipfile.ZipFile(wheel_path, "w") as zf:
        zf.writestr(pyd_name, b"fake-pyd")
        for dll in dll_names:
            zf.writestr(f"{data_dir}/platlib/{dll}", b"fake-dll")
        zf.writestr(f"{dist_info}/WHEEL", "Wheel-Version: 1.0\nTag: cp312-cp312-win_amd64\n")
        zf.writestr(f"{dist_info}/METADATA", "Metadata-Version: 2.1\nName: depthai\nVersion: 3.0.0\n")
        zf.writestr(f"{dist_info}/RECORD", "")
    return wheel_path


class CombineWheelsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cw = _load_combine_wheels()

    def test_extract_versions_doctests_and_empty(self):
        result = doctest.testmod(self.cw)
        self.assertEqual(result.failed, 0)
        self.assertEqual(self.cw._extract_versions(""), ())
        self.assertEqual(self.cw._extract_versions("cp39"), (39,))
        self.assertEqual(self.cw._extract_versions("cp36.cp37t"), (36, 37))

    def test_wheel_info_combine_sorts_platform_tags_deterministically(self):
        w1 = self.cw.WheelInfo.from_wheel_name("depthai-3.0.0-cp311-cp311-macosx_15_0_arm64.whl")
        w2 = self.cw.WheelInfo.from_wheel_name("depthai-3.0.0-cp312-cp312-macosx_14_0_arm64.whl")
        combined_a = self.cw.WheelInfo.combine([w1, w2], require_platform_uniqueness=False)
        combined_b = self.cw.WheelInfo.combine([w2, w1], require_platform_uniqueness=False)
        self.assertEqual(combined_a.platform_tag, "macosx_14_0_arm64.macosx_15_0_arm64")
        self.assertEqual(combined_a.wheel_name, combined_b.wheel_name)

    def test_magic_hash_is_deterministic_hex_without_dots(self):
        h1 = self.cw._compute_magic_hash("depthai-3.0.0-cp312-cp312-win_amd64.whl")
        h2 = self.cw._compute_magic_hash("depthai-3.0.0-cp312-cp312-win_amd64.whl")
        self.assertEqual(h1, h2)
        self.assertRegex(h1, r"^[0-9a-f]{8}$")
        self.assertNotIn(".", h1)

    def test_generate_record_file_uses_posix_separators_on_windows_paths(self):
        with tempfile.TemporaryDirectory() as td:
            staging = Path(td)
            dist_info = staging / "depthai-3.0.0.dist-info"
            platlib = staging / "depthai-3.0.0.data" / "platlib"
            dist_info.mkdir(parents=True)
            platlib.mkdir(parents=True)
            (dist_info / "METADATA").write_text("Name: depthai\n", encoding="utf-8")
            (platlib / "foo.dll").write_bytes(b"abc")

            real_relpath = os.path.relpath

            def windows_relpath(path, start):
                return real_relpath(path, start).replace("/", "\\")

            with patch.object(self.cw.os.path, "relpath", side_effect=windows_relpath):
                record_path = Path(self.cw._generate_record_file(str(staging), str(dist_info)))

            lines = record_path.read_text(encoding="utf-8").splitlines()
            self.assertTrue(len(lines) >= 3)
            for line in lines:
                entry_path = line.split(",", 1)[0]
                self.assertNotIn("\\", entry_path, f"Backslash found in RECORD entry: {line}")
            self.assertIn("depthai-3.0.0.dist-info/RECORD,,", lines)

    def test_combine_wheels_windows_propagates_pyd_patching_error(self):
        with tempfile.TemporaryDirectory() as td:
            in_dir = Path(td) / "in"
            out_dir = Path(td) / "out"
            in_dir.mkdir()
            out_dir.mkdir()
            _create_fake_windows_wheel(
                in_dir,
                "depthai-3.0.0-cp312-cp312-win_amd64.whl",
                "depthai.cp312-win_amd64.pyd",
                ["dep-1234.dll"],
            )

            fake_dll_utils = types.ModuleType("delvewheel._dll_utils")
            fake_dll_utils.get_direct_mangleable_needed = lambda path, *_: {"dep-1234.dll"}

            def failing_replace(path, *_args, **_kwargs):
                raise RuntimeError("pyd patch failed")

            fake_dll_utils.replace_needed = failing_replace
            fake_pkg = types.ModuleType("delvewheel")
            fake_pkg._dll_utils = fake_dll_utils

            with patch.dict(sys.modules, {"delvewheel": fake_pkg, "delvewheel._dll_utils": fake_dll_utils}):
                with self.assertRaisesRegex(RuntimeError, "pyd patch failed"):
                    self.cw._combine_wheels_windows(str(in_dir), str(out_dir), strip=False)
            self.assertEqual(list(out_dir.iterdir()), [])

    def test_combine_wheels_windows_propagates_dll_patching_error(self):
        with tempfile.TemporaryDirectory() as td:
            in_dir = Path(td) / "in"
            out_dir = Path(td) / "out"
            in_dir.mkdir()
            out_dir.mkdir()
            _create_fake_windows_wheel(
                in_dir,
                "depthai-3.0.0-cp312-cp312-win_amd64.whl",
                "depthai.cp312-win_amd64.pyd",
                ["dep-1234.dll"],
            )

            fake_dll_utils = types.ModuleType("delvewheel._dll_utils")
            fake_dll_utils.get_direct_mangleable_needed = lambda path, *_: {"dep-1234.dll"}

            def fail_on_dll(path, *_args, **_kwargs):
                if str(path).endswith(".dll"):
                    raise RuntimeError("dll patch failed")

            fake_dll_utils.replace_needed = fail_on_dll
            fake_pkg = types.ModuleType("delvewheel")
            fake_pkg._dll_utils = fake_dll_utils

            with patch.dict(sys.modules, {"delvewheel": fake_pkg, "delvewheel._dll_utils": fake_dll_utils}):
                with self.assertRaisesRegex(RuntimeError, "dll patch failed"):
                    self.cw._combine_wheels_windows(str(in_dir), str(out_dir), strip=False)
            self.assertEqual(list(out_dir.iterdir()), [])


if __name__ == "__main__":
    unittest.main()
