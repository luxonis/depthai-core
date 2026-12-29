from contextlib import redirect_stdout
import io
import json
import os
from pathlib import Path
import shutil
import signal
import stat
import subprocess
import sys
import tempfile
import textwrap
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check_mutations as cm


def _git_init_and_commit(repo_dir: Path, files: dict[str, str], message: str) -> None:
    env = {
        **os.environ,
        "GIT_CONFIG_NOSYSTEM": "1",
        "GIT_CONFIG_GLOBAL": os.devnull,
        "GIT_AUTHOR_NAME": "Test",
        "GIT_AUTHOR_EMAIL": "test@example.com",
        "GIT_COMMITTER_NAME": "Test",
        "GIT_COMMITTER_EMAIL": "test@example.com",
    }
    if not (repo_dir / ".git").exists():
        subprocess.run(["git", "-C", str(repo_dir), "init", "-q"], check=True, env=env)
    for rel, content in files.items():
        path = repo_dir / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(textwrap.dedent(content), encoding="utf-8")
    subprocess.run(["git", "-C", str(repo_dir), "add", "-A"], check=True, env=env)
    subprocess.run(["git", "-C", str(repo_dir), "commit", "-q", "-m", message], check=True, env=env)


class DiffAndClassificationTests(unittest.TestCase):
    def test_parse_diff_lines_handles_adds_deletions_quoted_and_real_git_spaced_paths(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo = Path(tmp)
            _git_init_and_commit(repo, {"src/a b.cpp": "int x = 1;\n"}, "base")
            (repo / "src/a b.cpp").write_text("int x = 2;\n", encoding="utf-8")
            diff = cm.git(repo, "diff", "--unified=0", "--no-color", "--no-ext-diff", "HEAD")
            parsed = cm.parse_diff_lines(diff)
            self.assertEqual(parsed, {"src/a b.cpp": {1}})
            self.assertEqual(cm.classify_path("src/a b.cpp"), "cpp")

        synthetic = textwrap.dedent("""\
            diff --git a/src/a.cpp b/src/a.cpp
            --- a/src/a.cpp
            +++ b/src/a.cpp
            @@ -10,0 +11,3 @@
            +int a = 1;
            +int b = 2;
            +int c = 3;
            @@ -20,2 +23,0 @@
            -old1
            -old2
            diff --git a/src/removed.cpp b/src/removed.cpp
            --- a/src/removed.cpp
            +++ /dev/null
            @@ -1,2 +0,0 @@
            -gone
            diff --git "a/src/sp ace.cpp" "b/src/sp ace.cpp"
            --- "a/src/sp ace.cpp"
            +++ "b/src/sp ace.cpp"
            @@ -5 +5 @@
            +return 0;
        """)
        self.assertEqual(cm.parse_diff_lines(synthetic), {"src/a.cpp": {11, 12, 13}, "src/sp ace.cpp": {5}})

    def test_deletion_only_and_deleted_files_stay_in_touched_paths_for_layer1(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo = Path(tmp)
            _git_init_and_commit(
                repo,
                {
                    "ci/guard.py": "def check(x):\n    if x < 0:\n        raise ValueError('neg')\n    return x\n",
                    "ci/doomed.py": "VALUE = 1\n",
                    "ci/tests/test_guard.py": textwrap.dedent("""\
                        import sys
                        from pathlib import Path
                        import unittest
                        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
                        import guard

                        class GuardTest(unittest.TestCase):
                            def test_ok(self):
                                self.assertEqual(guard.check(5), 5)
                    """),
                },
                "base",
            )
            (repo / "ci/guard.py").write_text("def check(x):\n    return x\n", encoding="utf-8")
            (repo / "ci/doomed.py").unlink()
            _, added_lines, touched = cm.get_diff_info(repo, "HEAD")
            self.assertNotIn("ci/guard.py", added_lines)
            self.assertIn("ci/guard.py", touched)
            self.assertIn("ci/doomed.py", touched)

            buf = io.StringIO()
            with redirect_stdout(buf):
                rc = cm.main(["--root", str(repo), "--base", "HEAD", "--enforce", "--format", "json"])
            self.assertEqual(rc, 1)
            payload = json.loads(buf.getvalue())
            self.assertEqual(payload["layer1"]["status"], "failed")
            self.assertFalse((repo / "ci/doomed.py").exists())

    def test_classify_path_respects_production_test_and_skipped_boundaries(self):
        self.assertEqual(cm.classify_path("src/pipeline/datatype/TransformData.cpp"), "cpp")
        self.assertEqual(cm.classify_path("include/depthai/common/TensorInfo.hpp"), "cpp")
        self.assertEqual(cm.classify_path("device/rvc4/src/camera/IspRouteAllocator.cpp"), "cpp")
        self.assertEqual(cm.classify_path("bindings/python/src/pipeline/node/HostNodeBindings.cpp"), "cpp")
        self.assertEqual(cm.classify_path("rust/imgproc/src/color/rgb2yuv.rs"), "rust")
        self.assertEqual(cm.classify_path("ci/check_comments.py"), "python")
        self.assertEqual(cm.classify_path("tests/src/onhost_tests/foo_test.cpp"), "test")
        self.assertEqual(cm.classify_path("ci/tests/test_comments.py"), "test")
        self.assertEqual(cm.classify_path("3rdparty/foo/bar.cpp"), "skipped")
        self.assertEqual(cm.classify_path("device/rvc4/src/vendor/dai_device_isp.h"), "skipped")
        self.assertEqual(cm.classify_path("src/bspatch/bspatch.c"), "skipped")
        self.assertEqual(cm.classify_path(".github/workflows/main.yml"), "skipped")

    def test_coverage_intersection_expands_llvm_regions_and_keeps_layer1_active(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            gcov_file = root / "gcov.json"
            gcov_file.write_text(json.dumps({
                "files": [{
                    "file": str(root / "src/math.cpp"),
                    "lines": [{"line_number": 10, "count": 3}, {"line_number": 11, "count": 0}],
                }]
            }))
            cov = cm.load_coverage_map(gcov_file, root)
            mutatable, uncovered = cm.filter_covered_lines({"src/math.cpp": {10, 11}, "src/other.cpp": {5}}, cov)
            self.assertEqual(mutatable, {"src/math.cpp": {10}, "src/other.cpp": {5}})
            self.assertEqual(uncovered, {"src/math.cpp": [11]})

            llvm_file = root / "llvm.json"
            llvm_file.write_text(json.dumps({
                "data": [{
                    "files": [{
                        "filename": "src/math.cpp",
                        "segments": [
                            [10, 1, 2, True, True],
                            [15, 1, 0, True, False],
                            [20, 1, 5, False, False],
                            [22, 1, 1, True, True],
                            [24, 5, 0, True, False],
                        ],
                    }]
                }]
            }))
            llvm_cov = cm.load_coverage_map(llvm_file, root)
            self.assertEqual(llvm_cov["src/math.cpp"], {10, 11, 12, 13, 14, 22, 23, 24})

            flat_file = root / "flat.json"
            flat_file.write_text(json.dumps({"src/math.cpp": [10, 14]}))
            self.assertEqual(cm.load_coverage_map(flat_file, root), {"src/math.cpp": {10, 14}})

    def test_uncovered_diff_still_runs_layer1_under_enforce(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo = Path(tmp)
            _git_init_and_commit(
                repo,
                {
                    "ci/tool.py": "def fn(x):\n    return x\n",
                    "ci/tests/test_tool.py": textwrap.dedent("""\
                        import unittest
                        class T(unittest.TestCase):
                            def test_noop(self):
                                self.assertEqual(1, 1)
                    """),
                },
                "base",
            )
            (repo / "ci/tool.py").write_text("def fn(x):\n    return x + 1\n", encoding="utf-8")
            cov_json = repo / "cov.json"
            cov_json.write_text(json.dumps({"ci/tool.py": []}), encoding="utf-8")
            buf = io.StringIO()
            with redirect_stdout(buf):
                rc = cm.main([
                    "--root", str(repo),
                    "--base", "HEAD",
                    "--coverage-json", str(cov_json),
                    "--enforce",
                    "--format", "json",
                ])
            self.assertEqual(rc, 1)
            payload = json.loads(buf.getvalue())
            self.assertEqual(payload["layer1"]["status"], "failed")
            self.assertEqual(payload["uncovered_lines"], {"ci/tool.py": [2]})


class CppAstAndDiagnosticsTests(unittest.TestCase):
    def test_finds_all_five_operator_groups_including_switch_case_bodies_and_nested_exprs(self):
        source = textwrap.dedent("""\
            #include <vector>
            int compute(int a, int b, bool flag, const std::vector<int>& dims, int mode) {
                switch (mode) {
                    case 1:
                        return dims[0];
                    default:
                        break;
                }
                if (a + 1 < b && !flag) {
                    recompute(a);
                    return -a;
                }
                return true ? a : b;
            }
        """).encode("utf-8")
        mutants = cm.find_cpp_mutants("src/math.cpp", source, set(range(1, 20)))
        ops = {m.operator for m in mutants}
        self.assertEqual(ops, {"remove_void_call", "relational", "logical", "arithmetic", "constant_return"})
        self.assertTrue(any(m.line == 5 and m.original == "0" and m.mutated == "1" for m in mutants))
        self.assertFalse(any(m.line == 4 for m in mutants))
        self.assertTrue(any(m.line == 10 and m.operator == "remove_void_call" for m in mutants))
        self.assertTrue(any(m.line == 11 and m.operator == "arithmetic" and m.original == "-a" for m in mutants))

        rewritten, selected = cm.apply_cpp_schemata(source, mutants)
        self.assertEqual(len(selected), len(mutants))
        self.assertIn(b"DAI_MUTATION_SCHEMATA_HELPER", rewritten)
        self.assertIn(b"static_cast<bool>(flag)", rewritten)

    def test_skips_arid_cpp_constructs(self):
        source = textwrap.dedent("""\
            #include <array>
            #include <iostream>
            #include <string>
            #include <vector>
            constexpr int kSize = 4 + 2;
            constexpr int addConst(int x) { return x + 1; }
            void noisy(std::vector<int>& v, const std::string& name) {
                static_assert(sizeof(int) >= 4, "32-bit int");
                std::array<int, 4> arr{};
                v.reserve(10 + 5);
                logger->info("count {}", 1 + 2);
                std::cout << (1 + 2) << "\\n";
                std::string full = name + "_suffix";
                for (int i = 0; i < 10; i = i + 1) {
                    v.push_back(i);
                }
            }
        """).encode("utf-8")
        mutants = cm.find_cpp_mutants("src/noisy.cpp", source, set(range(1, 25)))
        mutated_lines = {m.line for m in mutants}
        self.assertEqual(mutated_lines, {14, 15})

    def test_parse_compiler_error_lines_supports_gcc_msvc_and_only_shifted_line(self):
        output = (
            "/repo/src/a.cpp:34:12: error: no match for operator-\n"
            "C:\\work\\repo\\src\\b.cpp(24,5): error C2676: binary '-' does not define this operator\n"
        )
        shifts = {"src/a.cpp": (2, 14), "src/b.cpp": (2, 14)}
        locs = cm._parse_compiler_error_lines(output, ["src/a.cpp", "src/b.cpp"], shifts)
        self.assertEqual(locs, {("src/a.cpp", 20), ("src/b.cpp", 10)})
        self.assertNotIn(("src/a.cpp", 34), locs)


class CMakeDiscoveryCTestAndProcessTests(unittest.TestCase):
    def test_discover_cmake_targets_resolves_glob_loops_variables_and_file_api(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "tests/src/onhost_tests/imgproc").mkdir(parents=True)
            (root / "tests/src/onhost_tests/imgproc/arith_test.cpp").write_text("int main(){}\n")
            (root / "tests/src/onhost_tests/pipeline/node").mkdir(parents=True)
            (root / "tests/src/onhost_tests/pipeline/node/img_detections_filter_test.cpp").write_text("int main(){}\n")
            (root / "tests/CMakeLists.txt").write_text(textwrap.dedent("""\
                file(GLOB _imgproc_tests CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/src/onhost_tests/imgproc/*_test.cpp")
                foreach(_imgproc_test_src IN LISTS _imgproc_tests)
                    get_filename_component(_imgproc_test "${_imgproc_test_src}" NAME_WE)
                    dai_add_test(imgproc_${_imgproc_test} "${_imgproc_test_src}")
                endforeach()
                set(FILTER_TEST_DIR src/onhost_tests/pipeline/node)
                foreach(name img_detections_filter_test)
                    dai_add_test(${name} ${FILTER_TEST_DIR}/${name}.cpp)
                endforeach()
            """))
            targets, unmapped = cm.discover_cmake_targets_detailed(
                root,
                [
                    "tests/src/onhost_tests/imgproc/arith_test.cpp",
                    "tests/src/onhost_tests/pipeline/node/img_detections_filter_test.cpp",
                    "tests/src/onhost_tests/orphan_test.cpp",
                ],
            )
            self.assertEqual(targets, ["imgproc_arith_test", "img_detections_filter_test"])
            self.assertEqual(unmapped, ["tests/src/onhost_tests/orphan_test.cpp"])

            reply_dir = root / "build/.cmake/api/v1/reply"
            reply_dir.mkdir(parents=True)
            (reply_dir / "target-api_test-Debug.json").write_text(json.dumps({
                "name": "file_api_target",
                "type": "EXECUTABLE",
                "sources": [{"path": "tests/src/onhost_tests/orphan_test.cpp"}],
            }))
            targets_api, unmapped_api = cm.discover_cmake_targets_detailed(
                root, ["tests/src/onhost_tests/orphan_test.cpp"], build_dir=root / "build"
            )
            self.assertEqual(targets_api, ["file_api_target"])
            self.assertEqual(unmapped_api, [])

    def test_build_cpp_commands_prefers_ctest_with_no_tests_error_and_detects_skip(self):
        with tempfile.TemporaryDirectory() as tmp:
            build = Path(tmp) / "build"
            (build / "tests").mkdir(parents=True)
            binary = build / "tests/sample_test"
            binary.write_text("#!/bin/sh\nexit 0\n")
            binary.chmod(0o755)
            (build / "tests/CTestTestfile.cmake").write_text('add_test([=[sample_test]=] "sample_test")\n')

            cmds = cm.build_cpp_commands(build, ["sample_test"], [])
            self.assertEqual(len(cmds), 1)
            self.assertEqual(cmds[0][0], "ctest")
            self.assertIn("--no-tests=error", cmds[0])
            self.assertTrue(cm._is_ctest_skipped_output(cmds[0], "1/1 Test #1: sample_test ...***Skipped 0.01 sec"))
            self.assertFalse(cm._is_ctest_skipped_output(cmds[0], "1/1 Test #1: sample_test ...   Passed 0.01 sec"))

    def test_rebuild_targets_runs_in_root_and_does_not_noop_when_cpp_build_required(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            ok, _, msg = cm.rebuild_targets(root, None, [], 1, build_cmd=None, require_build=True)
            self.assertFalse(ok)
            self.assertIn("no C++ build", msg)

            marker = root / "cwd.txt"
            ok_cwd, _, _ = cm.rebuild_targets(
                root,
                None,
                [],
                1,
                build_cmd=f"{sys.executable} -c \"import os, pathlib; pathlib.Path('cwd.txt').write_text(os.getcwd())\"",
                require_build=True,
            )
            self.assertTrue(ok_cwd)
            self.assertEqual(Path(marker.read_text()).resolve(), root.resolve())

    def test_timeout_terminates_descendant_process_tree(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            sentinel = root / "leaked.txt"
            child_py = root / "child.py"
            parent_py = root / "parent.py"
            child_py.write_text(
                "import pathlib, sys, time\n"
                "time.sleep(0.4)\n"
                "pathlib.Path(sys.argv[1]).write_text('leaked')\n",
                encoding="utf-8",
            )
            parent_py.write_text(
                "import subprocess, sys, time\n"
                "subprocess.Popen([sys.executable, sys.argv[1], sys.argv[2]])\n"
                "time.sleep(10)\n",
                encoding="utf-8",
            )
            status, _, _, _ = cm.run_command_list(
                [[sys.executable, str(parent_py), str(child_py), str(sentinel)]],
                root,
                timeout_s=0.15,
            )
            self.assertEqual(status, "timeout")
            time.sleep(0.6)
            self.assertFalse(sentinel.exists(), "descendant process survived timeout")

    def test_unmeasured_score_is_none_and_fails_enforce_when_outcomes_all_compile_error(self):
        m = cm.Mutant(1, "src/x.cpp", 10, "arithmetic", "+", "-")
        report = cm.Report(base="abc", head="WORKTREE", outcomes=[cm.MutantOutcome(m, "compile_error", 0.0, "err")])
        self.assertIsNone(report.score_pct())
        self.assertIn("(n/a)", cm.format_text_report(report, 1, 7))
        self.assertIsNone(json.loads(cm.format_json_report(report, 1, 7))["summary"]["score_pct"])

    def test_rust_outcomes_handle_null_function_metadata(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "rust/imgproc").mkdir(parents=True)
            (root / "rust/imgproc/Cargo.toml").write_text("[package]\nname='imgproc'\n")

            def fake_run(cmd, **_kwargs):
                out_idx = cmd.index("--output") + 1
                out_dir = Path(cmd[out_idx]) / "mutants.out"
                out_dir.mkdir(parents=True, exist_ok=True)
                (out_dir / "outcomes.json").write_text(json.dumps({
                    "outcomes": [{
                        "summary": "CaughtMutant",
                        "scenario": {
                            "Mutant": {
                                "file": "src/lib.rs",
                                "span": {"start": {"line": 12}},
                                "function": None,
                                "replacement": "0",
                            }
                        },
                    }]
                }))
                return subprocess.CompletedProcess(cmd, 0, "", "")

            with patch.object(cm.shutil, "which", return_value="/usr/bin/cargo-mutants"), \
                 patch.object(cm, "git", return_value="diff --git a/rust/imgproc/src/lib.rs b/rust/imgproc/src/lib.rs\n"), \
                 patch.object(cm.subprocess, "run", side_effect=fake_run):
                outcomes, notes, _ = cm.run_layer2_rust(root, "HEAD", None, {"rust/imgproc/src/lib.rs": {12}}, 2)
            self.assertEqual(notes, [])
            self.assertEqual(len(outcomes), 1)
            self.assertEqual(outcomes[0].status, "killed")
            self.assertEqual(outcomes[0].mutant.original, "")


class SurvivorCapAndFormattingTests(unittest.TestCase):
    def test_cap_survivors_enforces_per_line_and_per_pr_limits(self):
        survivors = []
        mid = 1
        for line in range(1, 12):
            for _ in range(3):
                survivors.append(cm.MutantOutcome(cm.Mutant(mid, "src/a.cpp", line, "relational", "<", "<="), "survived"))
                mid += 1
        capped = cm.cap_survivors(survivors, max_per_line=1, max_total=7)
        self.assertEqual(len(capped), 7)
        self.assertEqual(len({s.mutant.line for s in capped}), 7)

    def test_github_and_json_formatters_include_layer1_and_capped_survivors(self):
        m = cm.Mutant(1, "src/x.cpp", 42, "remove_void_call", "init();", "/* omitted */")
        report = cm.Report(
            base="abc1234",
            head="WORKTREE",
            layer1=cm.Layer1Result("failed", "still passed on base", 0.5),
            outcomes=[cm.MutantOutcome(m, "survived", 0.1)],
        )
        gh = cm.format_github_annotations(report, 1, 7)
        self.assertIn("::warning title=Layer 1 counterfactual check failed::", gh)
        self.assertIn("::warning file=src/x.cpp,line=42,title=Surviving mutant (remove_void_call)::", gh)
        payload = json.loads(cm.format_json_report(report, 1, 7))
        self.assertEqual(payload["summary"]["survived"], 1)
        self.assertEqual(payload["layer1"]["status"], "failed")


@unittest.skipUnless(shutil.which("c++"), "requires a C++ compiler on PATH")
class EndToEndCppMutationTests(unittest.TestCase):
    def _setup_cpp_repo(self, tmp_dir: str, base_src: str, head_src: str, test_src: str) -> tuple[Path, str, str]:
        repo = Path(tmp_dir)
        _git_init_and_commit(repo, {"src/calc.hpp": base_src, "tests/calc_test.cpp": test_src}, "base")
        (repo / "src/calc.hpp").write_text(textwrap.dedent(head_src), encoding="utf-8")
        out_bin = repo / "calc_test"
        build_cmd = f"c++ -std=c++17 -O0 {repo / 'tests/calc_test.cpp'} -I{repo / 'src'} -o {out_bin}"
        return repo, build_cmd, str(out_bin)

    def test_strong_test_builds_head_passes_layer1_and_kills_all_cpp_mutants(self):
        base_src = """\
            #pragma once
            #include <memory>
            struct Filter {
                int scale = 1;
                int cached = 0;
                void init() { cached = scale * 10 + 1; }
                void setScale(int s) { scale = s; }
                int apply(int x, const std::shared_ptr<int>& guard) const {
                    if (!guard || x < 0) return -x;
                    return cached + x;
                }
            };
        """
        head_src = """\
            #pragma once
            #include <memory>
            struct Filter {
                int scale = 1;
                int cached = 0;
                void init() { cached = scale * 10 + 1; }
                void setScale(int s) {
                    scale = s;
                    if (s > 0) init(); else cached = 0;
                }
                int apply(int x, const std::shared_ptr<int>& guard) const {
                    if (!guard || x < 0) return -x;
                    return cached + x;
                }
            };
        """
        strong_test = """\
            #include "calc.hpp"
            #include <memory>
            int main() {
                Filter f;
                auto g = std::make_shared<int>(1);
                f.setScale(1);
                if (f.apply(5, g) != 16) return 1;
                f.setScale(3);
                if (f.apply(5, g) != 36) return 1;
                f.setScale(0);
                if (f.apply(5, g) != 5) return 1;
                f.setScale(-2);
                if (f.apply(5, g) != 5) return 1;
                if (f.apply(-4, g) != 4) return 1;
                if (f.apply(4, nullptr) != -4) return 1;
                return 0;
            }
        """
        with tempfile.TemporaryDirectory() as tmp:
            repo, build_cmd, test_bin = self._setup_cpp_repo(tmp, base_src, head_src, strong_test)
            expected_bytes = (repo / "src/calc.hpp").read_bytes()
            buf = io.StringIO()
            with redirect_stdout(buf):
                rc = cm.main([
                    "--root", str(repo),
                    "--base", "HEAD",
                    "--build-cmd", build_cmd,
                    "--test-cmd", test_bin,
                    "--enforce",
                    "--min-score", "100",
                    "--format", "json",
                ])
            self.assertEqual(rc, 0, buf.getvalue())
            payload = json.loads(buf.getvalue())
            self.assertEqual(payload["layer1"]["status"], "passed")
            self.assertGreater(payload["summary"]["killed"], 0)
            self.assertEqual(payload["summary"]["survived"], 0)
            self.assertEqual(payload["summary"]["score_pct"], 100.0)
            self.assertEqual((repo / "src/calc.hpp").read_bytes(), expected_bytes)

    def test_weak_tautology_test_fails_layer1_and_leaves_survivors(self):
        base_src = """\
            #pragma once
            struct Filter {
                int value = 0;
                void update(int x) { value = x; }
            };
        """
        head_src = """\
            #pragma once
            struct Filter {
                int value = 0;
                void recompute() { value *= 2; }
                void update(int x) {
                    value = x;
                    recompute();
                }
            };
        """
        weak_test = """\
            #include "calc.hpp"
            int main() {
                Filter f;
                f.update(5);
                return 0;
            }
        """
        with tempfile.TemporaryDirectory() as tmp:
            repo, build_cmd, test_bin = self._setup_cpp_repo(tmp, base_src, head_src, weak_test)
            l1 = cm.run_layer1_counterfactual(repo, "HEAD", ["src/calc.hpp"], [[test_bin]], None, [], 2, build_cmd)
            self.assertEqual(l1.status, "failed")
            outcomes, _, _ = cm.run_layer2_cpp(repo, {"src/calc.hpp": {4, 6, 7}}, [[test_bin]], None, [], 2, build_cmd, 0.1, 3.0)
            self.assertTrue(any(o.status == "survived" and o.mutant.operator == "remove_void_call" for o in outcomes))

    def test_new_api_marks_layer1_not_applicable_and_still_evaluates_layer2(self):
        base_src = """\
            #pragma once
            inline int existingFn(int x) { return x; }
        """
        head_src = """\
            #pragma once
            inline int existingFn(int x) { return x; }
            inline int classifySign(int x) { return x < 0 ? -1 : 1; }
        """
        test_src = """\
            #include "calc.hpp"
            int main() {
                if (classifySign(-3) != -1) return 1;
                if (classifySign(0) != 1) return 1;
                if (classifySign(1) != 1) return 1;
                return 0;
            }
        """
        with tempfile.TemporaryDirectory() as tmp:
            repo, build_cmd, test_bin = self._setup_cpp_repo(tmp, base_src, head_src, test_src)
            l1 = cm.run_layer1_counterfactual(repo, "HEAD", ["src/calc.hpp"], [[test_bin]], None, [], 2, build_cmd)
            self.assertEqual(l1.status, "not_applicable")
            outcomes, _, _ = cm.run_layer2_cpp(repo, {"src/calc.hpp": {3}}, [[test_bin]], None, [], 2, build_cmd, 0.1, 3.0)
            self.assertGreaterEqual(len(outcomes), 2)
            self.assertTrue(all(o.status == "killed" for o in outcomes))

    def test_iterative_self_healing_across_two_files_and_all_unviable_fails_enforce(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo = Path(tmp)
            tag_def = "struct Tag { int v; Tag operator+(const Tag& o) const { return {v + o.v}; } };"
            _git_init_and_commit(
                repo,
                {
                    "src/a.hpp": f"#pragma once\n{tag_def}\ninline int runA(int x) {{ return x; }}\n",
                    "src/b.hpp": "#pragma once\n#include \"a.hpp\"\ninline int runB(int x) { return x; }\n",
                    "tests/ab_test.cpp": textwrap.dedent("""\
                        #include "a.hpp"
                        #include "b.hpp"
                        int main() {
                            if (runA(8) != 0) return 1;
                            if (runA(9) != 1) return 1;
                            if (runB(8) != 0) return 1;
                            if (runB(9) != 1) return 1;
                            return 0;
                        }
                    """),
                },
                "base",
            )
            (repo / "src/a.hpp").write_text(textwrap.dedent(f"""\
                #pragma once
                {tag_def}
                inline int runA(int x) {{
                    Tag a{{x}}, b{{1}};
                    Tag c = a + b;
                    return c.v < 10 ? 0 : 1;
                }}
            """))
            (repo / "src/b.hpp").write_text(textwrap.dedent("""\
                #pragma once
                #include "a.hpp"
                inline int runB(int x) {
                    Tag a{x}, b{1};
                    Tag c = a + b;
                    return c.v < 10 ? 0 : 1;
                }
            """))
            out_bin = repo / "ab_test"
            build_cmd = f"c++ -std=c++17 -O0 -Wfatal-errors {repo / 'tests/ab_test.cpp'} -I{repo / 'src'} -o {out_bin}"
            outcomes, _, _ = cm.run_layer2_cpp(
                repo,
                {"src/a.hpp": {5, 6}, "src/b.hpp": {5, 6}},
                [[str(out_bin)]],
                None,
                [],
                2,
                build_cmd,
                0.1,
                3.0,
            )
            self.assertTrue(any(o.mutant.path == "src/a.hpp" and o.status == "compile_error" for o in outcomes))
            self.assertTrue(any(o.mutant.path == "src/b.hpp" and o.status == "compile_error" for o in outcomes))
            self.assertTrue(any(o.mutant.path == "src/a.hpp" and o.status == "killed" for o in outcomes))
            self.assertTrue(any(o.mutant.path == "src/b.hpp" and o.status == "killed" for o in outcomes))

            (repo / "src/a.hpp").write_text(textwrap.dedent(f"""\
                #pragma once
                {tag_def}
                inline int runA(int x) {{
                    Tag a{{x}}, b{{1}};
                    return (a + b).v;
                }}
            """))
            (repo / "src/b.hpp").write_text(textwrap.dedent("""\
                #pragma once
                #include "a.hpp"
                inline int runB(int x) { return runA(x); }
            """))
            (repo / "tests/ab_test.cpp").write_text(textwrap.dedent("""\
                #include "a.hpp"
                #include "b.hpp"
                int main() { return runA(8) == 9 && runB(8) == 9 ? 0 : 1; }
            """))
            buf = io.StringIO()
            with redirect_stdout(buf):
                rc = cm.main([
                    "--root", str(repo),
                    "--base", "HEAD",
                    "--layer", "2",
                    "--build-cmd", build_cmd,
                    "--test-cmd", str(out_bin),
                    "--enforce",
                    "--format", "json",
                ])
            self.assertEqual(rc, 1, buf.getvalue())
            payload = json.loads(buf.getvalue())
            self.assertGreater(payload["summary"]["total"], 0)
            self.assertEqual(payload["summary"]["evaluated"], 0)
            self.assertIsNone(payload["summary"]["score_pct"])


class EndToEndPythonMutationTests(unittest.TestCase):
    def test_python_utf8_parentheses_crlf_mode_pycache_explicit_cmd_and_new_module(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo = Path(tmp)
            _git_init_and_commit(repo, {"ci/existing.py": "VALUE = 1\n"}, "base")

            src_bytes = (
                b'def calc(a, b, c):\r\n'
                b'    label = "\xc3\xa9"\r\n'
                b'    return (a + b) * c\r\n'
            )
            new_mod = repo / "ci/new_mod.py"
            new_mod.write_bytes(src_bytes)
            os.chmod(new_mod, 0o755)

            test_file = repo / "ci/tests/test_new_mod.py"
            test_file.parent.mkdir(parents=True, exist_ok=True)
            test_file.write_text(textwrap.dedent("""\
                import sys
                from pathlib import Path
                import unittest
                sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
                import new_mod

                class NewModTest(unittest.TestCase):
                    def test_calc(self):
                        self.assertEqual(new_mod.calc(2, 3, 4), 20)
            """), encoding="utf-8")

            muts = cm.find_python_mutants("ci/new_mod.py", src_bytes, {2, 3})
            rendered = [cm.apply_single_python_mutant(src_bytes, m).decode("utf-8") for m in muts]
            self.assertTrue(any("(((a + b)) / (c))" in r or "((a + b) / (c))" in r for r in rendered), rendered)
            self.assertTrue(any("((a) - (b))" in r for r in rendered), rendered)

            extra_marker = repo / "extra_ran.txt"
            extra_cmd = f"{sys.executable} -c \"import pathlib; pathlib.Path({str(extra_marker)!r}).write_text('yes')\""
            buf = io.StringIO()
            with redirect_stdout(buf):
                rc = cm.main([
                    "--root", str(repo),
                    "--base", "HEAD",
                    "--test-cmd", extra_cmd,
                    "--enforce",
                    "--min-score", "100",
                    "--format", "json",
                ])
            self.assertEqual(rc, 0, buf.getvalue())
            payload = json.loads(buf.getvalue())
            self.assertEqual(payload["layer1"]["status"], "not_applicable")
            self.assertEqual(payload["summary"]["killed"], 2)
            self.assertEqual(payload["summary"]["score_pct"], 100.0)
            self.assertTrue(extra_marker.is_file())
            self.assertEqual(new_mod.read_bytes(), src_bytes)
            self.assertEqual(stat.S_IMODE(new_mod.stat().st_mode), 0o755)

    def test_python_utf8_on_same_line_produces_valid_mutant_and_syntax_error_is_compile_error(self):
        src = 'def f(x):\n    text = "é"; return x < 1\n'.encode("utf-8")
        muts = cm.find_python_mutants("ci/u.py", src, {2})
        self.assertEqual(len(muts), 1)
        mutated = cm.apply_single_python_mutant(src, muts[0])
        compile(mutated, "ci/u.py", "exec")
        self.assertIn(b"((x) <= (1))", mutated)

        with tempfile.TemporaryDirectory() as tmp:
            repo = Path(tmp)
            target = repo / "ci/bad.py"
            target.parent.mkdir(parents=True)
            target.write_bytes(b"def f(x):\n    return x < 1\n")
            bad_mutant = cm.Mutant(1, "ci/bad.py", 2, "relational", "<", "<=", 21, 26, "py_replace:def broken(")
            with patch.object(cm, "find_python_mutants", return_value=[bad_mutant]):
                outcomes, _ = cm.run_layer2_python(repo, {"ci/bad.py": {2}}, [[sys.executable, "-c", "pass"]], 0.1, 3.0)
            self.assertEqual(len(outcomes), 1)
            self.assertEqual(outcomes[0].status, "compile_error")

    def test_sigterm_during_layer1_restores_original_production_file(self):
        if not hasattr(signal, "SIGTERM"):
            self.skipTest("SIGTERM unavailable")
        with tempfile.TemporaryDirectory() as tmp:
            repo = Path(tmp)
            _git_init_and_commit(repo, {"ci/tool.py": "VAL = 1\n"}, "base")
            (repo / "ci/tool.py").write_bytes(b"VAL = 2\n")
            with patch.object(cm, "run_command_list", side_effect=lambda *a, **kw: os.kill(os.getpid(), signal.SIGTERM)):
                with self.assertRaises(KeyboardInterrupt):
                    cm.run_layer1_counterfactual(repo, "HEAD", ["ci/tool.py"], [[sys.executable, "-c", "pass"]], None, [], 1)
            self.assertEqual((repo / "ci/tool.py").read_bytes(), b"VAL = 2\n")


if __name__ == "__main__":
    unittest.main()
