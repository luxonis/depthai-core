from contextlib import redirect_stdout
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import textwrap
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check_mutations as cm


def _git_init_and_commit(repo_dir, files, message):
    env = {
        **os.environ,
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
    def test_parse_diff_lines_handles_adds_deletions_and_quoted_paths(self):
        diff = textwrap.dedent("""\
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
        parsed = cm.parse_diff_lines(diff)
        self.assertEqual(parsed, {"src/a.cpp": {11, 12, 13}, "src/sp ace.cpp": {5}})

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

    def test_coverage_intersection_supports_gcov_llvm_and_simple_json(self):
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
                "data": [{"files": [{"filename": "src/math.cpp", "segments": [[10, 1, 2, True, True], [11, 1, 0, True, True]]}]}]
            }))
            self.assertEqual(cm.load_coverage_map(llvm_file, root), {"src/math.cpp": {10}})

            flat_file = root / "flat.json"
            flat_file.write_text(json.dumps({"src/math.cpp": [10, 14]}))
            self.assertEqual(cm.load_coverage_map(flat_file, root), {"src/math.cpp": {10, 14}})


class CppAstMutatorTests(unittest.TestCase):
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
        self.assertTrue(any(m.line == 14 and m.operator == "relational" and m.original == "<" for m in mutants))
        self.assertTrue(any(m.line == 15 and m.operator == "remove_void_call" for m in mutants))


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

    def test_discover_cmake_targets_maps_test_sources(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cmake = root / "tests" / "CMakeLists.txt"
            cmake.parent.mkdir(parents=True)
            cmake.write_text(textwrap.dedent("""\
                dai_add_test(transform_data_test src/onhost_tests/transform_data_test.cpp)
                add_executable(custom_test ${CMAKE_CURRENT_SOURCE_DIR}/src/onhost_tests/custom_test.cpp)
            """))
            targets = cm.discover_cmake_targets(root, ["tests/src/onhost_tests/transform_data_test.cpp", "tests/src/onhost_tests/custom_test.cpp"])
            self.assertEqual(targets, ["transform_data_test", "custom_test"])


@unittest.skipUnless(shutil.which("c++"), "requires a C++ compiler on PATH")
class EndToEndCppMutationTests(unittest.TestCase):
    def _setup_cpp_repo(self, tmp_dir, base_src, head_src, test_src):
        repo = Path(tmp_dir)
        _git_init_and_commit(repo, {"src/calc.hpp": base_src, "tests/calc_test.cpp": test_src}, "base")
        (repo / "src/calc.hpp").write_text(textwrap.dedent(head_src), encoding="utf-8")
        out_bin = repo / "calc_test"
        build_cmd = f"c++ -std=c++17 -O0 {repo / 'tests/calc_test.cpp'} -I{repo / 'src'} -o {out_bin}"
        subprocess.run(build_cmd.split(), check=True)
        return repo, build_cmd, str(out_bin)

    def test_strong_test_passes_layer1_and_kills_all_nested_cpp_mutants(self):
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
            #include <cassert>
            #include <memory>
            int main() {
                Filter f;
                auto g = std::make_shared<int>(1);
                f.setScale(1);
                assert(f.apply(5, g) == 16);
                f.setScale(3);
                assert(f.apply(5, g) == 36);
                f.setScale(0);
                assert(f.apply(5, g) == 5);
                f.setScale(-2);
                assert(f.apply(5, g) == 5);
                assert(f.apply(-4, g) == 4);
                assert(f.apply(4, nullptr) == -4);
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
            #include <cassert>
            int main() {
                assert(classifySign(-3) == -1);
                assert(classifySign(0) == 1);
                assert(classifySign(1) == 1);
                return 0;
            }
        """
        with tempfile.TemporaryDirectory() as tmp:
            repo, build_cmd, test_bin = self._setup_cpp_repo(tmp, base_src, head_src, test_src)
            l1 = cm.run_layer1_counterfactual(repo, "HEAD", ["src/calc.hpp"], [[test_bin]], None, [], 2, build_cmd)
            self.assertEqual(l1.status, "not_applicable")
            outcomes, _, _ = cm.run_layer2_cpp(repo, {"src/calc.hpp": {3}}, [[test_bin]], None, [], 2, build_cmd, 0.1, 3.0)
            self.assertTrue(len(outcomes) >= 2)
            self.assertTrue(all(o.status == "killed" for o in outcomes))

    def test_self_healing_excludes_uncompilable_custom_operator_mutant(self):
        base_src = """\
            #pragma once
            struct Tag { int v; Tag operator+(const Tag& o) const { return {v + o.v}; } };
            inline int run(int x) { return x; }
        """
        head_src = """\
            #pragma once
            struct Tag { int v; Tag operator+(const Tag& o) const { return {v + o.v}; } };
            inline int run(int x) {
                Tag a{x}, b{1};
                Tag c = a + b;
                return c.v < 10 ? 0 : 1;
            }
        """
        test_src = """\
            #include "calc.hpp"
            #include <cassert>
            int main() {
                assert(run(8) == 0);
                assert(run(9) == 1);
                assert(run(12) == 1);
                return 0;
            }
        """
        with tempfile.TemporaryDirectory() as tmp:
            repo, build_cmd, test_bin = self._setup_cpp_repo(tmp, base_src, head_src, test_src)
            outcomes, _, _ = cm.run_layer2_cpp(repo, {"src/calc.hpp": {5, 6}}, [[test_bin]], None, [], 2, build_cmd, 0.1, 3.0)
            self.assertTrue(any(o.status == "compile_error" and o.mutant.line == 5 for o in outcomes))
            self.assertTrue(any(o.status == "killed" and o.mutant.line == 6 for o in outcomes))


class EndToEndPythonMutationTests(unittest.TestCase):
    def test_python_diff_mutator_kills_and_catches_survivors(self):
        base_py = """\
            def bucket(x):
                return 0
        """
        head_py = """\
            def bucket(x):
                if x < 0:
                    return -1
                if x > 1:
                    return 2
                return 0
        """
        strong_test = """\
            import sys
            from pathlib import Path
            import unittest
            sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
            import tool

            class ToolTest(unittest.TestCase):
                def test_bucket(self):
                    self.assertEqual(tool.bucket(-0.5), -1)
                    self.assertEqual(tool.bucket(0), 0)
                    self.assertEqual(tool.bucket(0.5), 0)
                    self.assertEqual(tool.bucket(1), 0)
                    self.assertEqual(tool.bucket(2.0), 2)
        """
        with tempfile.TemporaryDirectory() as tmp:
            repo = Path(tmp)
            _git_init_and_commit(repo, {"ci/tool.py": base_py, "ci/tests/test_tool.py": strong_test}, "base")
            (repo / "ci/tool.py").write_text(textwrap.dedent(head_py), encoding="utf-8")
            original = (repo / "ci/tool.py").read_text(encoding="utf-8")

            test_cmds = cm.discover_python_test_commands(repo, ["ci/tool.py"], sys.executable)
            self.assertEqual(len(test_cmds), 1)
            l1 = cm.run_layer1_counterfactual(repo, "HEAD", ["ci/tool.py"], test_cmds, None, [], 1)
            self.assertEqual(l1.status, "passed")

            outcomes, _ = cm.run_layer2_python(repo, {"ci/tool.py": {2, 4}}, test_cmds, 0.1, 3.0)
            self.assertEqual(len(outcomes), 2)
            self.assertTrue(all(o.status == "killed" for o in outcomes))
            self.assertEqual((repo / "ci/tool.py").read_text(encoding="utf-8"), original)


if __name__ == "__main__":
    unittest.main()
