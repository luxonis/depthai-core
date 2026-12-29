import contextlib
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import clang_tidy_diff_filter as tidy_filter


def section(path, old=None):
    old = old or path
    return f"diff --git a/{old} b/{path}\n--- a/{old}\n+++ b/{path}\n@@ -1,0 +2,1 @@\n+int x;\n"


class DiffTests(unittest.TestCase):
    def test_split_diff_and_new_path(self):
        deleted = "diff --git a/src/gone.cpp b/src/gone.cpp\n--- a/src/gone.cpp\n+++ /dev/null\n@@ -1 +0,0 @@\n-int x;\n"
        renamed = "diff --git a/src/old.cpp b/src/new.cpp\nsimilarity index 100%\nrename from src/old.cpp\nrename to src/new.cpp\n"
        sections = tidy_filter.split_diff(section("src/a.cpp") + deleted + renamed + section("src/b.hpp", "src/c.hpp"))
        self.assertEqual([tidy_filter.new_path(part) for part in sections], ["src/a.cpp", None, None, "src/b.hpp"])
        self.assertEqual("".join(sections[0]), section("src/a.cpp"))


class HeaderEntryTests(unittest.TestCase):
    def test_header_gets_source_command_without_precompiled_header(self):
        entry = {"directory": "/b", "file": "/r/src/a.cpp", "command": "c++ -I/r/include -include /b/cmake_pch.hxx -include /r/x.hpp -o a.o -c /r/src/a.cpp"}
        self.assertEqual(
            tidy_filter.header_entry(entry, "/r/src/a.hpp"),
            {"directory": "/b", "file": "/r/src/a.hpp", "arguments": ["c++", "-I/r/include", "-include", "/r/x.hpp", "-o", "a.o", "-c", "/r/src/a.hpp"]},
        )


class MainTests(unittest.TestCase):
    def run_filter(self, diff, scan_output):
        root = Path(os.path.realpath(self.enterContext(tempfile.TemporaryDirectory())))
        for name in ["src/a.cpp", "src/b.cpp", "src/off.cpp", "src/h.hpp", "src/lonely.hpp"]:
            (root / name).parent.mkdir(parents=True, exist_ok=True)
            (root / name).write_text("")
        build = root / "build"
        build.mkdir()
        entries = [{"directory": str(build), "file": str(root / name), "command": f"c++ -D{Path(name).stem} -c {root / name}"} for name in ["src/a.cpp", "src/b.cpp"]]
        (build / "compile_commands.json").write_text(json.dumps(entries))
        scan = subprocess.CompletedProcess([], 1, stdout=scan_output.replace("ROOT", str(root)))
        stdout, stderr = io.StringIO(), io.StringIO()
        cwd = os.getcwd()
        os.chdir(root)
        try:
            with patch.object(sys, "argv", ["filter", "build", "build/tidy"]), patch.object(sys, "stdin", io.StringIO(diff)), patch.object(
                tidy_filter.subprocess, "run", return_value=scan
            ), contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
                tidy_filter.main()
        finally:
            os.chdir(cwd)
        database = json.loads((build / "tidy" / "compile_commands.json").read_text())
        return root, stdout.getvalue(), stderr.getvalue(), database

    def test_keeps_configured_files_and_gives_headers_a_command(self):
        diff = section("src/a.cpp") + section("src/off.cpp") + section("src/h.hpp") + section("src/lonely.hpp") + section("README.md")
        scan = "b.o: ROOT/src/b.cpp \\\n  ROOT/src/h.hpp\na.o: ROOT/src/a.cpp ROOT/src/h.hpp\n"
        root, stdout, stderr, database = self.run_filter(diff, scan)
        self.assertEqual(stdout, section("src/a.cpp") + section("src/h.hpp"))
        self.assertIn("::notice file=src/off.cpp,", stderr)
        self.assertIn("::notice file=src/lonely.hpp,", stderr)
        self.assertEqual(database[-1]["arguments"], ["c++", "-Da", "-c", str(root / "src/h.hpp")])
        self.assertEqual(len(database), 3)


if __name__ == "__main__":
    unittest.main()
