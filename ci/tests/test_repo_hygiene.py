from contextlib import redirect_stderr, redirect_stdout
import io
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import textwrap
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check_repo_hygiene as hygiene


BASE_CMAKE = """\
function(dai_add_test test_name test_src)
    add_test(NAME ${test_name} COMMAND ${test_name})
    set_tests_properties(${test_name} PROPERTIES ENVIRONMENT "${test_env}")
endfunction()

function(dai_set_test_labels test_name)
    set_tests_properties(${test_name} PROPERTIES LABELS "${ARGN}")
endfunction()

dai_add_test(legacy_unlabeled_test src/onhost_tests/legacy_unlabeled_test.cpp)
dai_set_test_labels(legacy_unlabeled_test onhost)

dai_add_test(existing_clean_test src/onhost_tests/existing_clean_test.cpp)
dai_set_test_labels(existing_clean_test onhost ci)
"""


class UnitParserTests(unittest.TestCase):
    def test_is_test_source_cpp_exclusions(self):
        excluded = [
            "tests/src/helpers/test_wrapper.cpp",
            "tests/src/helpers/nested/util.cpp",
            "tests/src/ondevice_tests/telemetry_test_child.cpp",
            "tests/src/ondevice_tests/regression/tcp_host_disconnect_child.cpp",
            "tests/src/onhost_tests/foo_child_proc.cpp",
            "tests/src/onhost_tests/bar_helper.cpp",
            "tests/src/onhost_tests/bar_helper_utils.cpp",
            "tests/src/onhost_tests/header_only.hpp",
            "src/pipeline/Node.cpp",
        ]
        included = [
            "tests/src/onhost_tests/new_test.cpp",
            "tests/src/ondevice_tests/regression/boot.cpp",
            "tests/src/onhost_tests/utility/fork_child_test.cpp",
            "tests/src/onhost_tests/pipeline/node/img_detections_filter_helpers_test.cpp",
        ]
        self.assertEqual([p for p in excluded if hygiene.is_test_source_cpp(p)], [])
        self.assertEqual([p for p in included if not hygiene.is_test_source_cpp(p)], [])

    def test_gha_expression_injection_scanner(self):
        workflow = textwrap.dedent("""\
            name: Test
            description: |
              Example prose mentioning:
              run: echo "${{ github.head_ref }}"
            jobs:
              build:
                steps:
                  - name: Safe env binding
                    env:
                      HEAD_REF: ${{ github.head_ref }}
                      INPUT_VAL: ${{ inputs.target }}
                      OUT_VAL: ${{ steps.prev.outputs.version }}
                    run: |
                      echo "$HEAD_REF"
                      echo "$INPUT_VAL"
                      echo "${{ runner.os }}"
                  - name: Unsafe multiline run
                    run: |
                      echo "${{ github.head_ref }}"
                      echo "${{ github.ref_name }}"
                      echo "${{ github.ref }}"
                      echo "${{ github.event.pull_request.title }}"
                      echo "${{ inputs.flavor }}"
                      echo "${{ steps.tag.outputs.version }}"
                  - name: Unsafe inline run
                    run: echo "${{ github.head_ref }}" && echo "${{ inputs.mode }}"
                  - name: Unsafe folded run
                    run: >-
                      echo "${{ github.event.inputs.branch }}"
                  - name: Unsafe wrapped plain run
                    run: echo
                      "${{ steps.build.outputs.tag }}"
            """)
        findings = hygiene.find_gha_run_injections(workflow)
        self.assertEqual(
            [(line, expr) for line, _, expr in findings],
            [
                (19, "github.head_ref"),
                (20, "github.ref_name"),
                (21, "github.ref"),
                (22, "github.event.pull_request.title"),
                (23, "inputs.flavor"),
                (24, "steps.tag.outputs.version"),
                (26, "github.head_ref"),
                (26, "inputs.mode"),
                (29, "github.event.inputs.branch"),
                (32, "steps.build.outputs.tag"),
            ],
        )

    def test_shell_errexit_detection(self):
        safe_scripts = [
            "#!/usr/bin/env bash\nset -euo pipefail\necho ok\n",
            "#!/bin/bash\n# comment\nset -e\necho ok\n",
            "#!/bin/sh\nset -o errexit\necho ok\n",
            "#!/bin/bash -e\necho ok\n",
            "#!/usr/bin/env -S bash -euo pipefail\necho ok\n",
        ]
        unsafe_scripts = [
            "#!/bin/bash\necho ok\n",
            "#!/bin/bash\n# set -euo pipefail\necho ok\n",
            "#!/bin/bash\nset +e\necho ok\n",
            "#!/bin/bash\nfunc() {\n  set -e\n}\necho ok\n",
        ]
        for script in safe_scripts:
            with self.subTest(safe=script):
                self.assertTrue(hygiene.has_shell_errexit(script))
        for script in unsafe_scripts:
            with self.subTest(unsafe=script):
                self.assertFalse(hygiene.has_shell_errexit(script))

    def test_cmake_foreach_and_variable_expansion(self):
        cmake = textwrap.dedent("""\
            function(dai_add_test test_name test_src)
                set_tests_properties(${test_name} PROPERTIES ENVIRONMENT "${test_env}")
            endfunction()
            set(NODE_DIR src/onhost_tests/pipeline/node)
            foreach(name alpha_test beta_test)
                dai_add_test(${name} ${NODE_DIR}/${name}.cpp)
                dai_set_test_labels(${name} onhost ci)
            endforeach()
            add_test(NAME raw_ok_test COMMAND alpha_test)
            set_tests_properties(raw_ok_test PROPERTIES ENVIRONMENT "${test_env};EXTRA=1")
            """)
        refs, targets, env_sets = hygiene.parse_tests_cmake(cmake)
        self.assertIn("src/onhost_tests/pipeline/node/alpha_test.cpp", refs)
        self.assertIn("src/onhost_tests/pipeline/node/beta_test.cpp", refs)
        self.assertEqual(targets["alpha_test"].labels, {"onhost", "ci"})
        self.assertEqual(targets["beta_test"].labels, {"onhost", "ci"})
        self.assertEqual(len(env_sets), 1)
        self.assertEqual(env_sets[0][2], "raw_ok_test")

    def test_gha_list_item_explicit_block_scalar_indent(self):
        safe_workflow = textwrap.dedent("""\
            jobs:
              build:
                steps:
                  - run: |2
                      echo "$HEAD_REF"
                    env:
                      HEAD_REF: ${{ github.head_ref }}
            """)
        self.assertEqual(hygiene.find_gha_run_injections(safe_workflow), [])

        unsafe_workflow = textwrap.dedent("""\
            jobs:
              build:
                steps:
                  - name: |2
                      Multi-line step name
                    run: echo "${{ github.head_ref }}"
                  - name: |
                    run: echo "${{ inputs.branch }}"
            """)
        findings = hygiene.find_gha_run_injections(unsafe_workflow)
        self.assertEqual(
            [(line, expr) for line, _, expr in findings],
            [(6, "github.head_ref"), (8, "inputs.branch")],
        )

    def test_gha_yaml_comments_stripped_for_plain_not_block_scalars(self):
        workflow = textwrap.dedent("""\
            jobs:
              build:
                steps:
                  - name: Safe inline comment
                    run: echo "$HEAD_REF"  # replaces ${{ github.head_ref }}
                  - name: Safe wrapped plain continuation comment
                    run: echo
                      "$HEAD_REF"  # replaces ${{ inputs.target }}
                  - name: Safe next-line plain scalar comment
                    run:
                      echo "$HEAD_REF"  # replaces ${{ github.ref_name }}
                  - name: Unsafe hash inside double quotes
                    run: echo "# ${{ github.head_ref }}"
                  - name: Unsafe hash inside single quotes
                    run: 'echo "# ${{ inputs.mode }}"'
                  - name: Unsafe escaped quotes inside double-quoted scalar
                    run: "echo \\"# ${{ github.ref }}\\""
                  - name: Unsafe block scalar shell comment still interpolated
                    run: |
                      # comment with ${{ github.event.pull_request.title }}
                      echo ok
                  - name: Unsafe URL continuation line
                    run: echo
                      https://example.com "${{ steps.build.outputs.tag }}"
            """)
        findings = hygiene.find_gha_run_injections(workflow)
        self.assertEqual(
            [(line, expr) for line, _, expr in findings],
            [
                (13, "github.head_ref"),
                (15, "inputs.mode"),
                (17, "github.ref"),
                (20, "github.event.pull_request.title"),
                (24, "steps.build.outputs.tag"),
            ],
        )

    def test_cmake_set_property_without_append_and_two_arg_test_env(self):
        cmake = textwrap.dedent("""\
            set(test_env "BASE=1")
            add_test(NAME raw_ok COMMAND foo)
            set_tests_properties(raw_ok PROPERTIES ENVIRONMENT "${test_env};EXTRA=1")
            add_test(NAME raw_prop_ok COMMAND foo)
            set_property(TEST raw_prop_ok PROPERTY ENVIRONMENT "${test_env};EXTRA=1")
            dai_add_test(dai_prop_bad src/onhost_tests/dai_prop_bad.cpp)
            set_property(TEST dai_prop_bad PROPERTY ENVIRONMENT "FOO=1")
            set_property(TEST dai_prop_bad APPEND PROPERTY ENVIRONMENT "BAR=1")
            set_property(TEST dai_prop_bad APPEND_STRING PROPERTY ENVIRONMENT ";BAZ=1")
            """)
        _, _, env_sets = hygiene.parse_tests_cmake(cmake)
        self.assertEqual(
            [(target, val) for _, _, target, val, _ in env_sets],
            [
                ("raw_ok", "${test_env};EXTRA=1"),
                ("raw_prop_ok", "${test_env};EXTRA=1"),
                ("dai_prop_bad", "FOO=1"),
            ],
        )


class RepoHygieneGitTests(unittest.TestCase):
    def setUp(self):
        environment = patch.dict(
            os.environ,
            {"GIT_CONFIG_GLOBAL": os.devnull, "GIT_CONFIG_NOSYSTEM": "1", "GITHUB_ACTIONS": "false"},
        )
        environment.start()
        self.addCleanup(environment.stop)
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)
        self.git("init", "-q")
        self.write("tests/CMakeLists.txt", BASE_CMAKE)
        self.write("tests/src/onhost_tests/legacy_unlabeled_test.cpp", "int main() { return 0; }\n")
        self.write("tests/src/onhost_tests/existing_clean_test.cpp", "int main() { return 0; }\n")
        self.write("scripts/legacy_script.sh", "#!/bin/bash\necho legacy\n")
        self.write(
            ".github/workflows/legacy.yml",
            textwrap.dedent("""\
                name: Legacy
                on: [push]
                jobs:
                  j:
                    runs-on: ubuntu-24.04
                    steps:
                      - run: echo "line 1"
                      - run: echo "${{ github.head_ref }}"
                """),
        )
        self.commit("base")
        self.git("tag", "base")

    def tearDown(self):
        self.directory.cleanup()

    def git(self, *args):
        subprocess.run(
            [
                "git",
                "-C",
                str(self.root),
                "-c",
                "init.defaultBranch=main",
                "-c",
                "user.name=test",
                "-c",
                "user.email=test@example.com",
                "-c",
                "commit.gpgsign=false",
                "-c",
                "tag.gpgsign=false",
                "-c",
                "core.hooksPath=/dev/null",
                "-c",
                "maintenance.auto=false",
                "-c",
                "gc.auto=0",
                *args,
            ],
            check=True,
            capture_output=True,
        )

    def write(self, path, text):
        file = self.root / path
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(text)

    def commit(self, message):
        self.git("add", "-A")
        self.git("commit", "-q", "-m", message)

    def run_checker(self, *args):
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            code = hygiene.main(list(args), root=self.root)
        return code, out.getvalue().splitlines(), err.getvalue()

    def test_clean_branch_passes_diff_mode_even_with_legacy_issues(self):
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual((code, out), (0, ["No repository hygiene problems found."]))

    def test_all_mode_audits_legacy_issues(self):
        code, out, _ = self.run_checker("--all")
        self.assertEqual(code, 1)
        rules = {line.split("[", 1)[1].split("]", 1)[0] for line in out}
        self.assertEqual(rules, {"ctest-labels", "gha-expression-injection", "shell-errexit"})

    def test_unregistered_cpp_test_fails_and_helpers_pass(self):
        self.write("tests/src/onhost_tests/orphan_test.cpp", "int main() { return 0; }\n")
        self.write("tests/src/helpers/shared_helper.cpp", "void helper() {}\n")
        self.write("tests/src/ondevice_tests/foo_child.cpp", "int main() { return 0; }\n")
        self.write("tests/src/onhost_tests/bar_helper.cpp", "void bar() {}\n")
        self.commit("add orphan and helpers")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(
            out,
            ["tests/src/onhost_tests/orphan_test.cpp:1:1: [ctest-registration] test source 'tests/src/onhost_tests/orphan_test.cpp' is not referenced in tests/CMakeLists.txt"],
        )

    def test_registered_cpp_test_with_valid_labels_passes(self):
        self.write("tests/src/onhost_tests/good_test.cpp", "int main() { return 0; }\n")
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE
            + "\ndai_add_test(good_test src/onhost_tests/good_test.cpp)\n"
            + "dai_set_test_labels(good_test onhost ci)\n"
            + 'set_property(TEST good_test APPEND PROPERTY ENVIRONMENT "EXTRA=1")\n',
        )
        self.commit("add good test")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual((code, out), (0, ["No repository hygiene problems found."]))

    def test_cpp_test_registered_through_a_glob_passes(self):
        self.write("tests/src/onhost_tests/imgproc/warp_test.cpp", "int main() { return 0; }\n")
        self.write("tests/src/onhost_tests/orphan_test.cpp", "int main() { return 0; }\n")
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE + '\nfile(GLOB _tests CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/src/onhost_tests/imgproc/*_test.cpp")\nfile(GLOB _top "*_test.cpp")\n',
        )
        self.commit("add glob registered test")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 1)
        self.assertIn("orphan_test.cpp", out[0])

    def test_onhost_factory_flashing_fails(self):
        self.write("tests/src/onhost_tests/flash_test.cpp", "int main() { return 0; }\n")
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE
            + "\ndai_add_test(flash_test src/onhost_tests/flash_test.cpp)\n"
            + "dai_set_test_labels(flash_test onhost ci)\n"
            + 'set_property(TEST flash_test APPEND PROPERTY ENVIRONMENT "DEPTHAI_ALLOW_FACTORY_FLASHING=12345")\n',
        )
        self.commit("add dangerous onhost flashing test")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 1)
        self.assertIn("[ctest-onhost-flashing]", out[0])

    def test_set_tests_properties_environment_clobber_fails(self):
        self.write("tests/src/onhost_tests/env_test.cpp", "int main() { return 0; }\n")
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE
            + "\ndai_add_test(env_test src/onhost_tests/env_test.cpp)\n"
            + "dai_set_test_labels(env_test onhost ci)\n"
            + 'set_tests_properties(env_test PROPERTIES ENVIRONMENT "FOO=BAR")\n',
        )
        self.commit("clobber test_env")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 1)
        self.assertIn("[ctest-env-clobber]", out[0])

    def test_missing_ci_or_target_label_fails_and_manual_passes(self):
        self.write("tests/src/onhost_tests/no_schedule_test.cpp", "int main() { return 0; }\n")
        self.write("tests/src/onhost_tests/no_target_test.cpp", "int main() { return 0; }\n")
        self.write("tests/src/onhost_tests/manual_test.cpp", "int main() { return 0; }\n")
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE
            + "\ndai_add_test(no_schedule_test src/onhost_tests/no_schedule_test.cpp)\n"
            + "dai_set_test_labels(no_schedule_test onhost)\n"
            + "dai_add_test(no_target_test src/onhost_tests/no_target_test.cpp)\n"
            + "dai_set_test_labels(no_target_test ci)\n"
            + "dai_add_test(manual_test src/onhost_tests/manual_test.cpp)\n"
            + "dai_set_test_labels(manual_test ondevice manual)\n",
        )
        self.commit("add label cases")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 2)
        self.assertTrue(all("[ctest-labels]" in line for line in out))
        self.assertTrue(any("no_schedule_test" in line for line in out))
        self.assertTrue(any("no_target_test" in line for line in out))

    def test_dead_and_referenced_model_manifests(self):
        self.write(
            "examples/python/models/unused-blob/model.yml",
            "files:\n  - name: unused_2021.blob\n",
        )
        self.write(
            "examples/python/models/live-asset/model.yml",
            "files:\n  - name: live_sample.jpg\n",
        )
        self.write(
            "examples/python/models/live-archive/model.yml",
            "files:\n  - name: frames.zip\npostprocessing:\n  - $type: unpack_archive\n    file: frames.zip\n",
        )
        self.write(
            "examples/python/Demo/demo.py",
            "img = '../models/live_sample.jpg'\ndata = Path('../models/frames')\n",
        )
        self.write(
            "examples/python/install_requirements.py",
            'models = ["unused-blob", "unused_2021.blob"]\n',
        )
        self.commit("add manifests")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(
            out,
            ["examples/python/models/unused-blob/model.yml:1:1: [dead-model-manifest] model manifest 'examples/python/models/unused-blob/model.yml' is not referenced by any file under examples/ or tests/"],
        )

    def test_gha_expression_injection_diff_aware_and_actions(self):
        self.write(
            ".github/workflows/legacy.yml",
            textwrap.dedent("""\
                name: Legacy
                on: [push]
                jobs:
                  j:
                    runs-on: ubuntu-24.04
                    steps:
                      - run: echo "line 1 updated"
                      - run: echo "${{ github.head_ref }}"
                """),
        )
        self.write(
            ".github/actions/custom/action.yml",
            textwrap.dedent("""\
                name: Custom
                runs:
                  using: composite
                  steps:
                    - shell: bash
                      run: |
                        echo "${{ inputs.branch }}"
                """),
        )
        self.commit("edit legacy and add bad action")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 1)
        self.assertTrue(out[0].startswith(".github/actions/custom/action.yml:7:"))
        self.assertIn("[gha-expression-injection]", out[0])

    def test_shell_script_safety_only_flags_new_scripts_in_diff_mode(self):
        self.write("scripts/legacy_script.sh", "#!/bin/bash\necho updated legacy\n")
        self.write("ci/good_new.sh", "#!/usr/bin/env bash\nset -euo pipefail\necho ok\n")
        self.write("ci/bad_new.sh", "#!/usr/bin/env bash\necho oops\n")
        self.write("scripts/sub/bad_sub.sh", "#!/bin/sh\n# set -e\necho oops\n")
        self.commit("scripts update")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(
            out,
            [
                "ci/bad_new.sh:1:1: [shell-errexit] shell script 'ci/bad_new.sh' must enable fail-fast mode (e.g. 'set -euo pipefail' or 'set -e')",
                "scripts/sub/bad_sub.sh:1:1: [shell-errexit] shell script 'scripts/sub/bad_sub.sh' must enable fail-fast mode (e.g. 'set -euo pipefail' or 'set -e')",
            ],
        )

    def test_raw_add_test_with_test_env_passes_while_dai_add_test_env_override_fails(self):
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE
            + '\nadd_test(NAME raw_ext_test COMMAND existing_clean_test)\n'
            + 'set_tests_properties(raw_ext_test PROPERTIES ENVIRONMENT "${test_env};EXTRA=1")\n',
        )
        self.commit("add raw test keeping test_env")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual((code, out), (0, ["No repository hygiene problems found."]))

    def test_stripping_ci_label_from_existing_test_fails(self):
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE.replace(
                "dai_set_test_labels(existing_clean_test onhost ci)",
                "dai_set_test_labels(existing_clean_test onhost)",
            ),
        )
        self.commit("strip ci label")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 1)
        self.assertIn("[ctest-labels]", out[0])
        self.assertIn("existing_clean_test", out[0])

    def test_pure_deletion_of_dai_set_test_labels_fails(self):
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE.replace("dai_set_test_labels(existing_clean_test onhost ci)\n", ""),
        )
        self.commit("delete label line completely")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 1)
        self.assertIn("[ctest-labels]", out[0])
        self.assertIn("existing_clean_test", out[0])

    def test_set_property_environment_without_append_fails_and_two_arg_test_env_passes(self):
        self.write("tests/src/onhost_tests/prop_bad_test.cpp", "int main() { return 0; }\n")
        self.write("tests/src/onhost_tests/prop_ok_test.cpp", "int main() { return 0; }\n")
        self.write(
            "tests/CMakeLists.txt",
            'set(test_env "BASE=1")\n'
            + BASE_CMAKE
            + "\ndai_add_test(prop_bad_test src/onhost_tests/prop_bad_test.cpp)\n"
            + "dai_set_test_labels(prop_bad_test onhost ci)\n"
            + 'set_property(TEST prop_bad_test PROPERTY ENVIRONMENT "FOO=1")\n'
            + "dai_add_test(prop_ok_test src/onhost_tests/prop_ok_test.cpp)\n"
            + "dai_set_test_labels(prop_ok_test onhost ci)\n"
            + 'set_property(TEST prop_ok_test APPEND PROPERTY ENVIRONMENT "FOO=1")\n'
            + 'set_property(TEST prop_ok_test APPEND_STRING PROPERTY ENVIRONMENT ";BAR=2")\n'
            + "add_test(NAME raw_env_ok COMMAND prop_ok_test)\n"
            + 'set_tests_properties(raw_env_ok PROPERTIES ENVIRONMENT "${test_env};EXTRA=1")\n'
            + "add_test(NAME raw_prop_ok COMMAND prop_ok_test)\n"
            + 'set_property(TEST raw_prop_ok PROPERTY ENVIRONMENT "${test_env};EXTRA=1")\n',
        )
        self.commit("test set_property without append and two-arg test_env")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 1)
        self.assertIn("[ctest-env-clobber]", out[0])
        self.assertIn("prop_bad_test", out[0])

    def test_pure_deletion_of_append_in_multiline_set_property_fails(self):
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE
            + "\nset_property(TEST existing_clean_test\n"
            + "    APPEND\n"
            + '    PROPERTY ENVIRONMENT "FOO=1"\n'
            + ")\n",
        )
        self.commit("add multiline append env")
        self.git("tag", "before_append_delete")
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE
            + "\nset_property(TEST existing_clean_test\n"
            + '    PROPERTY ENVIRONMENT "FOO=1"\n'
            + ")\n",
        )
        self.commit("delete APPEND line")
        code, out, _ = self.run_checker("--base", "before_append_delete")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 1)
        self.assertIn("[ctest-env-clobber]", out[0])
        self.assertIn("existing_clean_test", out[0])

    def test_shell_script_moved_into_ci_requires_errexit(self):
        self.write("misc/helper.sh", "#!/bin/bash\necho moved\n")
        self.commit("add misc script")
        self.git("tag", "before_move")
        self.git("config", "diff.renames", "false")
        (self.root / "ci").mkdir(exist_ok=True)
        self.git("mv", "misc/helper.sh", "ci/helper.sh")
        self.commit("move into ci")
        code, out, _ = self.run_checker("--base", "before_move")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 1)
        self.assertIn("[shell-errexit]", out[0])

    def test_repo_guardrails_workflow_is_clean(self):
        workflow_path = Path(__file__).resolve().parents[2] / ".github/workflows/ci_guardrails.yml"
        if workflow_path.is_file():
            self.assertEqual(hygiene.find_gha_run_injections(workflow_path.read_text()), [])

    def test_github_actions_annotations_and_bad_base_exit_two(self):
        self.write("ci/unsafe.sh", "#!/bin/bash\necho bad\n")
        with patch.dict(os.environ, {"GITHUB_ACTIONS": "true"}):
            code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 2)
        self.assertTrue(out[1].startswith("::error file=ci/unsafe.sh,line=1,col=1,title=Repo hygiene (shell-errexit)::"))
        self.assertEqual(self.run_checker("--base", "nonexistent-ref")[0], 2)

    def test_unregistered_python_binding_test_fails_and_cpp_pair_passes(self):
        self.write(
            "bindings/python/tests/CMakeLists.txt",
            'set(PYBIND11_TEST_FILES\n    "registered_test.py"\n    "paired_test.cpp"\n)\n',
        )
        self.write("bindings/python/tests/registered_test.py", "def test_ok():\n    assert 1 + 1 == 2\n")
        self.write("bindings/python/tests/paired_test.py", "def test_paired():\n    assert 2 + 2 == 4\n")
        self.write("bindings/python/tests/unregistered_test.py", "def test_dead():\n    assert 3 == 3\n")
        self.write("bindings/python/tests/conftest.py", "FIXTURE = 1\n")
        self.commit("add python tests")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 1)
        self.assertIn("[pytest-registration]", out[0])
        self.assertIn("unregistered_test.py", out[0])

    def test_tautology_assertions_fail_in_cpp_and_python_but_comments_and_strings_pass(self):
        self.write(
            "tests/src/onhost_tests/taut_test.cpp",
            'int main() {\n'
            '    // REQUIRE(true)\n'
            '    const char* s = "REQUIRE(true)";\n'
            '    REQUIRE(true);\n'
            '    CHECK_FALSE(false);\n'
            '    return 0;\n'
            '}\n',
        )
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE
            + "\ndai_add_test(taut_test src/onhost_tests/taut_test.cpp)\n"
            + "dai_set_test_labels(taut_test onhost ci)\n",
        )
        self.write("bindings/python/tests/CMakeLists.txt", 'set(PYBIND11_TEST_FILES "py_taut_test.py")\n')
        self.write(
            "bindings/python/tests/py_taut_test.py",
            "def test_bad():\n"
            "    assert True\n"
            "    assert not False\n"
            "    assert 'assert True' in 'assert True'\n",
        )
        self.commit("add tautologies")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 4)
        self.assertTrue(all("[test-tautology]" in line for line in out))

    def test_host_sleeps_fail_unless_explicitly_annotated_and_device_tests_are_exempt(self):
        self.write(
            "tests/src/onhost_tests/sleep_test.cpp",
            "void run() {\n"
            "    std::this_thread::sleep_for(std::chrono::milliseconds(50));\n"
            "    std::this_thread::sleep_for(std::chrono::milliseconds(5));  // hygiene: allow-sleep\n"
            "}\n",
        )
        self.write(
            "tests/src/ondevice_tests/device_sleep_test.cpp",
            "void run() {\n"
            "    std::this_thread::sleep_for(std::chrono::milliseconds(500));\n"
            "}\n",
        )
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE
            + "\ndai_add_test(sleep_test src/onhost_tests/sleep_test.cpp)\n"
            + "dai_set_test_labels(sleep_test onhost ci)\n"
            + "dai_add_test(device_sleep_test src/ondevice_tests/device_sleep_test.cpp)\n"
            + "dai_set_test_labels(device_sleep_test ondevice rvc4 ci)\n",
        )
        self.write("bindings/python/tests/CMakeLists.txt", 'set(PYBIND11_TEST_FILES "py_sleep_test.py")\n')
        self.write(
            "bindings/python/tests/py_sleep_test.py",
            "import time\n"
            "def test_wait():\n"
            "    time.sleep(0.2)\n"
            "    time.sleep(0.01)  # hygiene: allow-sleep\n",
        )
        self.commit("add sleeps")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 2)
        self.assertTrue(all("[test-host-sleep]" in line for line in out))
        self.assertTrue(any("sleep_test.cpp:2:" in line for line in out))
        self.assertTrue(any("py_sleep_test.py:3:" in line for line in out))

    def test_cross_file_copy_paste_clone_fails_on_new_clone_but_allows_small_legacy_edit(self):
        body = "".join(
            f"    const int computed_value_{i} = runDeterministicTransformStep({i}, input_matrix_alpha, output_buffer_beta);\n"
            for i in range(24)
        )
        self.write("tests/src/onhost_tests/original_math_test.cpp", f"void test_original() {{\n{body}}}\n")
        self.write("tests/src/onhost_tests/legacy_clone_test.cpp", f"void test_legacy() {{\n{body}}}\n")
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE
            + "\ndai_add_test(original_math_test src/onhost_tests/original_math_test.cpp)\n"
            + "dai_set_test_labels(original_math_test onhost ci)\n"
            + "dai_add_test(legacy_clone_test src/onhost_tests/legacy_clone_test.cpp)\n"
            + "dai_set_test_labels(legacy_clone_test onhost ci)\n",
        )
        self.commit("seed existing files")
        self.git("tag", "before_clone_pr")

        self.write(
            "tests/src/onhost_tests/legacy_clone_test.cpp",
            f"void test_legacy() {{\n{body}    int minor_edit = 1;\n}}\n",
        )
        self.commit("tiny edit to legacy clone")
        code, out, _ = self.run_checker("--base", "before_clone_pr")
        self.assertEqual(code, 0, out)

        self.write("tests/src/onhost_tests/new_clone_test.cpp", f"void test_cloned() {{\n{body}}}\n")
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE
            + "\ndai_add_test(original_math_test src/onhost_tests/original_math_test.cpp)\n"
            + "dai_set_test_labels(original_math_test onhost ci)\n"
            + "dai_add_test(legacy_clone_test src/onhost_tests/legacy_clone_test.cpp)\n"
            + "dai_set_test_labels(legacy_clone_test onhost ci)\n"
            + "dai_add_test(new_clone_test src/onhost_tests/new_clone_test.cpp)\n"
            + "dai_set_test_labels(new_clone_test onhost ci)\n",
        )
        self.commit("add verbatim 24-line clone")
        code, out, _ = self.run_checker("--base", "before_clone_pr")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 1)
        self.assertIn("[test-copy-paste-clone]", out[0])
        self.assertIn("new_clone_test.cpp", out[0])

    def test_cmake_bracket_comments_unconditional_replace_variables_and_removed_registration(self):
        self.write(
            "bindings/python/tests/CMakeLists.txt",
            'set(EXTRA_TEST "var_registered_test.py")\n'
            'set(PYBIND11_TEST_FILES "removed_test.py" "cleared_test.py")\n'
            'set(PYBIND11_TEST_FILES "removed_test.py")\n'
            'list(APPEND PYBIND11_TEST_FILES ${EXTRA_TEST})\n'
            'if(DEPTHAI_BUILD_BETA)\n'
            '    set(PYBIND11_TEST_FILES "beta_only_test.py")\n'
            'endif()\n'
            '#[[set(PYBIND11_TEST_FILES "bracket_commented_test.py")]]\n'
            '#[=[\n'
            'list(APPEND PYBIND11_TEST_FILES "multiline_bracket_test.py")\n'
            ']=]\n',
        )
        self.write("bindings/python/tests/var_registered_test.py", "def test_ok():\n    assert 1 == 1\n")
        self.write("bindings/python/tests/beta_only_test.py", "def test_beta():\n    assert 2 == 2\n")
        self.write("bindings/python/tests/removed_test.py", "def test_removed():\n    assert 3 == 3\n")
        self.write("bindings/python/tests/cleared_test.py", "def test_cleared():\n    assert 4 == 4\n")
        self.write("bindings/python/tests/bracket_commented_test.py", "def test_bracket():\n    assert 5 == 5\n")
        self.write("bindings/python/tests/multiline_bracket_test.py", "def test_mbracket():\n    assert 6 == 6\n")
        self.commit("test cmake bracket comments, overwrite, and vars")

        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        flagged = {line.split(":", 1)[0] for line in out if "[pytest-registration]" in line}
        self.assertEqual(
            flagged,
            {
                "bindings/python/tests/cleared_test.py",
                "bindings/python/tests/bracket_commented_test.py",
                "bindings/python/tests/multiline_bracket_test.py",
            },
        )

        self.git("tag", "before_unreg")
        self.write(
            "bindings/python/tests/CMakeLists.txt",
            'set(EXTRA_TEST "var_registered_test.py")\n'
            'set(PYBIND11_TEST_FILES)\n'
            'list(APPEND PYBIND11_TEST_FILES ${EXTRA_TEST})\n'
            'if(DEPTHAI_BUILD_BETA)\n'
            '    set(PYBIND11_TEST_FILES "beta_only_test.py")\n'
            'endif()\n',
        )
        self.commit("remove removed_test.py from cmake without touching python file")
        code, out, _ = self.run_checker("--base", "before_unreg")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 1)
        self.assertIn("[pytest-registration]", out[0])
        self.assertIn("removed_test.py", out[0])

    def test_cpp_raw_strings_multiline_tautologies_and_all_sleep_spellings(self):
        self.write(
            "tests/src/onhost_tests/raw_and_sleep_test.cpp",
            'const char* fixture = R"fixture(\n'
            'REQUIRE(true)\n'
            'sleep_for(100)\n'
            'sleep(1)\n'
            ')fixture";\n'
            'void test_fn(int x) {\n'
            '    REQUIRE(\n'
            '        true\n'
            '    );\n'
            '    sleep(1);\n'
            '    nanosleep(nullptr, nullptr);\n'
            '    Sleep(100);\n'
            '}\n',
        )
        self.write(
            "tests/CMakeLists.txt",
            BASE_CMAKE
            + "\ndai_add_test(raw_and_sleep_test src/onhost_tests/raw_and_sleep_test.cpp)\n"
            + "dai_set_test_labels(raw_and_sleep_test onhost ci)\n",
        )
        self.commit("add raw string, multiline tautology, and sleep spellings")
        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 4, out)
        self.assertTrue(any("raw_and_sleep_test.cpp:7:" in line and "[test-tautology]" in line for line in out))
        sleep_lines = sorted(int(line.split(":")[1]) for line in out if "[test-host-sleep]" in line)
        self.assertEqual(sleep_lines, [10, 11, 12])

    def test_python_sleep_aliases_multiline_spans_and_hash_inside_strings_for_clones(self):
        self.write(
            "bindings/python/tests/CMakeLists.txt",
            'set(PYBIND11_TEST_FILES\n'
            '    "aliases_test.py"\n'
            '    "hash_alpha_test.py"\n'
            '    "hash_beta_test.py"\n'
            ')\n',
        )
        self.write(
            "bindings/python/tests/aliases_test.py",
            "import time as t\n"
            "from time import sleep\n"
            "from time import sleep as snooze\n"
            "def test_existing(actual):\n"
            "    assert (\n"
            "        actual\n"
            "    )\n"
            "    t.sleep(\n"
            "        0.1\n"
            "    )\n"
            "    sleep(0.1)\n"
            "    snooze(0.1)\n",
        )
        alpha_body = "".join(
            f'    assert compute_component_value({i}, "pipeline_node_descriptor") == "component#alpha_{i}"\n'
            for i in range(24)
        )
        beta_body = "".join(
            f'    assert compute_component_value({i}, "pipeline_node_descriptor") == "component#beta_{i}"\n'
            for i in range(24)
        )
        self.write("bindings/python/tests/hash_alpha_test.py", f"def test_alpha():\n{alpha_body}")
        self.write("bindings/python/tests/hash_beta_test.py", f"def test_beta():\n{beta_body}")
        self.commit("seed python alias and hash-string tests")
        self.git("tag", "before_py_edits")

        code, out, _ = self.run_checker("--base", "base")
        self.assertEqual(code, 1)
        sleep_lines = sorted(int(line.split(":")[1]) for line in out if "[test-host-sleep]" in line)
        self.assertEqual(sleep_lines, [8, 11, 12])
        self.assertFalse(any("[test-copy-paste-clone]" in line for line in out), out)

        self.write(
            "bindings/python/tests/aliases_test.py",
            "import time as t\n"
            "from time import sleep\n"
            "from time import sleep as snooze\n"
            "def test_existing(actual):\n"
            "    assert (\n"
            "        True\n"
            "    )\n"
            "    t.sleep(\n"
            "        0.2\n"
            "    )\n"
            "    sleep(0.1)\n"
            "    snooze(0.1)\n",
        )
        self.commit("edit inner lines of multiline assert and sleep")
        code, out, _ = self.run_checker("--base", "before_py_edits")
        self.assertEqual(code, 1)
        self.assertEqual(len(out), 2, out)
        self.assertTrue(any("aliases_test.py:5:" in line and "[test-tautology]" in line for line in out))
        self.assertTrue(any("aliases_test.py:8:" in line and "[test-host-sleep]" in line for line in out))


if __name__ == "__main__":
    unittest.main()
