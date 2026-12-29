#!/usr/bin/env python3
"""Enforce repository hygiene guardrails on changed files or the full repo.

Guardrails:
  A. CTest registration & label hygiene under tests/src/ and tests/CMakeLists.txt.
  B. Referenced-manifest check for examples/python/models/*/model.yml.
  C. GitHub Actions ${{ }} expression injection check inside run: blocks.
  D. Shell fail-fast (set -e / set -euo pipefail) check for new ci/ and scripts/ .sh files.
  E. Test anti-slop hygiene (Python test registration, literal tautologies, new host sleeps,
     and >= 20-line cross-file test copy-paste clones).

Exit codes: 0 no problems, 1 problems found, 2 the check could not run.
"""

import argparse
import ast
from collections import Counter
from dataclasses import dataclass, field
import os
from pathlib import Path, PurePosixPath
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]

SCHEDULE_LABELS = frozenset({"ci", "ci_nightly", "ci_weekly", "manual"})
TARGET_LABELS = frozenset({
    "onhost",
    "ondevice",
    "rvc2",
    "rvc2_all",
    "rvc4",
    "rvc4ffc",
    "rvc4fsync",
    "rvc4ptp",
    "rvc4rgb",
    "usb",
    "poe",
})
BINARY_SUFFIXES = frozenset({
    ".bin",
    ".blob",
    ".bz2",
    ".dai",
    ".gz",
    ".ico",
    ".jpeg",
    ".jpg",
    ".mp4",
    ".onnx",
    ".pdf",
    ".pgm",
    ".png",
    ".pyc",
    ".so",
    ".superblob",
    ".tar",
    ".tgz",
    ".webp",
    ".whl",
    ".xz",
    ".zip",
})

HUNK = re.compile(r"^@@ -\S+ \+(\d+)(?:,(\d+))? @@")
GIT_ESCAPES = {"a": 7, "b": 8, "t": 9, "n": 10, "v": 11, "f": 12, "r": 13, '"': 34, "\\": 92}
CMAKE_VAR_REF = re.compile(r"\$\{([A-Za-z_][A-Za-z0-9_]*)\}")
CMAKE_SOURCE_PREFIX = re.compile(r"^\$\{CMAKE_CURRENT_(?:SOURCE|LIST)_DIR\}/")
MODEL_FILE_NAME = re.compile(r"^\s*-\s*name:\s*['\"]?([^\s'\"#]+)['\"]?", re.MULTILINE)
YAML_KEY_LINE = re.compile(r"^([ \t]*)((?:-\s+)?)([A-Za-z0-9_.-]+)\s*:(?=\s|$)(.*)$")
YAML_BLOCK_SCALAR = re.compile(r"^[|>](?:([+-])?(\d+)?|(\d+)?([+-])?)$")
GHA_EXPR = re.compile(r"\$\{\{(.*?)\}\}", re.DOTALL)
UNSAFE_GHA_CONTEXT = re.compile(
    r"\b(?:"
    r"github\.head_ref\b"
    r"|github\.ref_name\b"
    r"|github\.ref\b"
    r"|github\.event\.[A-Za-z0-9_.-]+"
    r"|inputs\.[A-Za-z0-9_.-]+"
    r"|steps\.[A-Za-z0-9_-]+\.outputs\.[A-Za-z0-9_.-]+"
    r")"
)
SHEBANG_ERREXIT = re.compile(r"^#!.*\s-[A-Za-z]*e[A-Za-z]*(?:\s|$)")
SHELL_ERREXIT = re.compile(r"^set\s+(?:[^#\n]*?\s)?(?:-[A-Za-z]*e[A-Za-z]*|-o\s+errexit)(?:\s|$|#)")
CPP_TAUTOLOGY_RE = re.compile(r"\b(?:REQUIRE|CHECK)\s*\(\s*true\s*\)|\b(?:REQUIRE_FALSE|CHECK_FALSE)\s*\(\s*false\s*\)")
CPP_SLEEP_RE = re.compile(r"\b(?:sleep_for|sleep_until|usleep)\s*\(")
CPP_STRING_LITERAL_RE = re.compile(r'"(?:\\.|[^"\\])*"')
ALLOW_SLEEP_MARKER = "hygiene: allow-sleep"
CLONE_WINDOW = 20
CLONE_MIN_CHARS = 600
CLONE_MIN_CHANGED_LINES = 10
TRIVIAL_CLONE_LINES = frozenset({"{", "}", "};", ");", ")", "(", "break;", "continue;", "else {", "} else {"})


@dataclass(frozen=True)
class Problem:
    path: str
    line: int
    column: int
    rule: str
    message: str


@dataclass(frozen=True)
class CMakeCommand:
    name: str
    args: tuple
    start_line: int
    end_line: int
    trigger_spans: tuple


@dataclass
class TestTarget:
    name: str
    via_dai_add_test: bool = False
    add_spans: list = field(default_factory=list)
    label_spans: list = field(default_factory=list)
    env_spans: list = field(default_factory=list)
    labels: set = field(default_factory=set)
    env_values: list = field(default_factory=list)


def git(root, *args):
    result = subprocess.run(["git", "-C", str(root), *args], capture_output=True, check=True)
    return result.stdout.decode("utf-8", "replace")


def git_show_file(root, rev, path):
    result = subprocess.run(["git", "-C", str(root), "show", f"{rev}:{path}"], capture_output=True)
    if result.returncode != 0:
        return None
    return result.stdout.decode("utf-8", "replace")


def unquote_path(text):
    raw, out, index = text.encode("utf-8", "surrogateescape"), bytearray(), 0
    while index < len(raw):
        if raw[index] == 0x5C and index + 1 < len(raw):
            following = chr(raw[index + 1])
            if following in "01234567" and index + 3 < len(raw):
                out.append(int(raw[index + 1:index + 4], 8))
                index += 4
                continue
            if following in GIT_ESCAPES:
                out.append(GIT_ESCAPES[following])
                index += 2
                continue
        out.append(raw[index])
        index += 1
    return out.decode("utf-8", "replace")


def diff_path(header):
    name = header[len("+++ "):]
    if len(name) > 1 and name.startswith('"') and name.endswith('"'):
        name = unquote_path(name[1:-1])
    elif name.endswith("\t"):
        name = name[:-1]
    return name[len("b/"):] if name.startswith("b/") else None


def changed_lines(root, base):
    merge_base = git(root, "merge-base", base, "HEAD").strip()
    diff = git(
        root,
        "-c",
        "core.quotePath=false",
        "diff",
        "--unified=0",
        "--find-renames",
        "--no-color",
        "--no-ext-diff",
        "--src-prefix=a/",
        "--dst-prefix=b/",
        merge_base,
        "--",
    )
    targets = {}
    path = None
    header = False
    for line in diff.split("\n"):
        if line.startswith("diff --git "):
            header, path = True, None
        elif header and line.startswith("+++ "):
            path = diff_path(line)
            if path is not None:
                targets.setdefault(path, set())
        elif line.startswith("@@ "):
            header = False
            match = HUNK.match(line)
            if path is not None and match:
                start = int(match[1])
                count = int(match[2]) if match[2] is not None else 1
                targets[path].update(range(start, start + count))
    for path in git(root, "ls-files", "--others", "--exclude-standard", "-z").split("\0"):
        if path:
            targets[path] = None
    return targets


def changed_file_statuses(root, base):
    merge_base = git(root, "merge-base", base, "HEAD").strip()
    raw = git(root, "diff", "--name-status", "--find-renames", "--diff-filter=AMR", "-z", merge_base, "--")
    tokens = [token for token in raw.split("\0") if token]
    added = set()
    modified = set()
    index = 0
    while index < len(tokens):
        status = tokens[index]
        if status.startswith(("R", "C")):
            if index + 2 < len(tokens):
                old_path, new_path = tokens[index + 1], tokens[index + 2]
                modified.add(new_path)
                if is_ci_or_scripts_sh(new_path) and not is_ci_or_scripts_sh(old_path):
                    added.add(new_path)
            index += 3
        else:
            if index + 1 < len(tokens):
                if status == "A":
                    added.add(tokens[index + 1])
                else:
                    modified.add(tokens[index + 1])
            index += 2
    for path in git(root, "ls-files", "--others", "--exclude-standard", "-z").split("\0"):
        if path:
            added.add(path)
    return added, modified


def all_repo_files(root):
    raw = git(root, "ls-files", "-z", "--cached", "--others", "--exclude-standard")
    return [path for path in raw.split("\0") if path]


def tokenize_cmake_commands(text):
    commands = []
    length = len(text)
    index = 0
    line = 1
    while index < length:
        ch = text[index]
        if ch == "\n":
            line += 1
            index += 1
            continue
        if ch in " \t\r":
            index += 1
            continue
        if ch == "#":
            newline = text.find("\n", index)
            if newline == -1:
                break
            index = newline
            continue
        if ch.isalpha() or ch == "_":
            start = index
            start_line = line
            while index < length and (text[index].isalnum() or text[index] == "_"):
                index += 1
            name = text[start:index]
            while index < length and text[index] in " \t\r":
                index += 1
            if index >= length or text[index] != "(":
                continue
            index += 1
            args = []
            depth = 1
            while index < length and depth > 0:
                c = text[index]
                if c == "\n":
                    line += 1
                    index += 1
                elif c in " \t\r":
                    index += 1
                elif c == "#":
                    newline = text.find("\n", index)
                    if newline == -1:
                        index = length
                        break
                    index = newline
                elif c == ")":
                    depth -= 1
                    index += 1
                elif c == "(":
                    depth += 1
                    index += 1
                elif c == '"':
                    index += 1
                    buf = []
                    while index < length and text[index] != '"':
                        if text[index] == "\\" and index + 1 < length:
                            nxt = text[index + 1]
                            if nxt == "\n":
                                line += 1
                            buf.append(nxt)
                            index += 2
                        else:
                            if text[index] == "\n":
                                line += 1
                            buf.append(text[index])
                            index += 1
                    if index < length and text[index] == '"':
                        index += 1
                    args.append("".join(buf))
                else:
                    tok_start = index
                    while index < length and text[index] not in " \t\r\n()#\"":
                        index += 1
                    args.append(text[tok_start:index])
            commands.append(CMakeCommand(name.lower(), tuple(args), start_line, line, ((start_line, line),)))
        else:
            index += 1
    return commands


def substitute_vars(arg, variables):
    return CMAKE_VAR_REF.sub(lambda m: variables.get(m.group(1), m.group(0)), arg)


def expand_cmake_commands(raw_commands):
    expanded = []
    variables = {}
    def_depth = 0
    index = 0
    while index < len(raw_commands):
        cmd = raw_commands[index]
        if cmd.name in ("function", "macro"):
            def_depth += 1
            index += 1
            continue
        if cmd.name in ("endfunction", "endmacro"):
            def_depth = max(0, def_depth - 1)
            index += 1
            continue
        if def_depth > 0:
            index += 1
            continue
        if cmd.name == "set" and len(cmd.args) == 2:
            if cmd.args[0] != "test_env":
                variables[cmd.args[0]] = substitute_vars(cmd.args[1], variables)
            expanded.append(cmd)
            index += 1
            continue
        if cmd.name == "foreach":
            depth = 1
            body = []
            cursor = index + 1
            while cursor < len(raw_commands) and depth > 0:
                inner = raw_commands[cursor]
                if inner.name == "foreach":
                    depth += 1
                    body.append(inner)
                elif inner.name == "endforeach":
                    depth -= 1
                    if depth > 0:
                        body.append(inner)
                else:
                    body.append(inner)
                cursor += 1
            items = []
            loop_var = None
            if len(cmd.args) >= 4 and cmd.args[1] == "IN" and cmd.args[2] == "ITEMS":
                loop_var = cmd.args[0]
                items = [substitute_vars(a, variables) for a in cmd.args[3:]]
            elif len(cmd.args) >= 2 and cmd.args[1] not in ("IN", "RANGE", "ZIP_LISTS"):
                loop_var = cmd.args[0]
                items = [substitute_vars(a, variables) for a in cmd.args[1:]]
            if loop_var and items:
                for item in items:
                    scoped = dict(variables)
                    scoped[loop_var] = item
                    for bcmd in body:
                        if bcmd.name == "set" and len(bcmd.args) == 2 and bcmd.args[0] != "test_env":
                            scoped[bcmd.args[0]] = substitute_vars(bcmd.args[1], scoped)
                        new_args = tuple(substitute_vars(a, scoped) for a in bcmd.args)
                        spans = tuple(dict.fromkeys(bcmd.trigger_spans + cmd.trigger_spans))
                        expanded.append(CMakeCommand(bcmd.name, new_args, bcmd.start_line, bcmd.end_line, spans))
            else:
                for bcmd in body:
                    new_args = tuple(substitute_vars(a, variables) for a in bcmd.args)
                    expanded.append(CMakeCommand(bcmd.name, new_args, bcmd.start_line, bcmd.end_line, bcmd.trigger_spans))
            index = cursor
            continue
        new_args = tuple(substitute_vars(a, variables) for a in cmd.args)
        expanded.append(CMakeCommand(cmd.name, new_args, cmd.start_line, cmd.end_line, cmd.trigger_spans))
        index += 1
    return expanded


def normalize_cmake_source_path(arg):
    cleaned = CMAKE_SOURCE_PREFIX.sub("", arg).replace("\\", "/")
    if cleaned.startswith("./"):
        cleaned = cleaned[2:]
    return cleaned


def is_test_source_cpp(path):
    p = Path(path)
    if p.suffix != ".cpp":
        return False
    parts = p.parts
    if len(parts) < 3 or parts[:2] != ("tests", "src"):
        return False
    if "helpers" in parts[2:-1]:
        return False
    stem = p.stem
    if not stem.endswith(("_test", "_tests")) and ("_child" in stem or "_helper" in stem):
        return False
    return True


def parse_tests_cmake(text):
    commands = expand_cmake_commands(tokenize_cmake_commands(text))
    referenced_sources = set()
    targets = {}
    env_property_sets = []

    def ensure_target(name):
        if name not in targets:
            targets[name] = TestTarget(name)
        return targets[name]

    for cmd in commands:
        for arg in cmd.args:
            normalized = normalize_cmake_source_path(arg)
            if normalized.endswith(".cpp"):
                referenced_sources.add(normalized)

        if cmd.name == "dai_add_test" and len(cmd.args) >= 2:
            target = ensure_target(cmd.args[0])
            target.via_dai_add_test = True
            target.add_spans.extend(cmd.trigger_spans)
            referenced_sources.add(normalize_cmake_source_path(cmd.args[1]))
        elif cmd.name == "add_test" and "NAME" in cmd.args:
            name_idx = cmd.args.index("NAME")
            if name_idx + 1 < len(cmd.args):
                target = ensure_target(cmd.args[name_idx + 1])
                target.add_spans.extend(cmd.trigger_spans)
        elif cmd.name == "dai_set_test_labels" and len(cmd.args) >= 1:
            target = ensure_target(cmd.args[0])
            target.label_spans.extend(cmd.trigger_spans)
            for label in cmd.args[1:]:
                if label == "rvc2_all":
                    target.labels.update(("rvc2_all", "rvc2", "poe", "usb"))
                else:
                    target.labels.add(label)
        elif cmd.name == "set_tests_properties" and "PROPERTIES" in cmd.args:
            prop_idx = cmd.args.index("PROPERTIES")
            target_names = cmd.args[:prop_idx]
            pairs = cmd.args[prop_idx + 1:]
            for pair_idx in range(0, len(pairs) - 1, 2):
                key = pairs[pair_idx]
                value = pairs[pair_idx + 1]
                for target_name in target_names:
                    target = ensure_target(target_name)
                    if key == "LABELS":
                        target.label_spans.extend(cmd.trigger_spans)
                        for label in re.split(r"[;\s]+", value):
                            if label:
                                target.labels.add(label)
                    elif key == "ENVIRONMENT":
                        target.env_spans.extend(cmd.trigger_spans)
                        target.env_values.append((cmd.start_line, value))
                        env_property_sets.append(
                            (
                                cmd.start_line,
                                cmd.trigger_spans,
                                target_name,
                                value,
                                "set_tests_properties(... PROPERTIES ENVIRONMENT ...)",
                            )
                        )
        elif cmd.name == "set_property" and len(cmd.args) >= 4 and cmd.args[0] == "TEST" and "PROPERTY" in cmd.args:
            prop_idx = cmd.args.index("PROPERTY")
            if prop_idx + 1 < len(cmd.args):
                prop_name = cmd.args[prop_idx + 1]
                prop_values = cmd.args[prop_idx + 2:]
                prefix_tokens = cmd.args[1:prop_idx]
                has_append = any(token in ("APPEND", "APPEND_STRING") for token in prefix_tokens)
                target_names = []
                for token in prefix_tokens:
                    if token in ("APPEND", "APPEND_STRING", "DIRECTORY"):
                        break
                    target_names.append(token)
                joined = ";".join(prop_values)
                for target_name in target_names:
                    target = ensure_target(target_name)
                    if prop_name == "ENVIRONMENT":
                        target.env_spans.extend(cmd.trigger_spans)
                        target.env_values.append((cmd.start_line, joined))
                        if not has_append:
                            env_property_sets.append(
                                (
                                    cmd.start_line,
                                    cmd.trigger_spans,
                                    target_name,
                                    joined,
                                    "set_property(TEST ... PROPERTY ENVIRONMENT ...)",
                                )
                            )
                    elif prop_name == "LABELS":
                        target.label_spans.extend(cmd.trigger_spans)
                        for label in re.split(r"[;\s]+", joined):
                            if label:
                                target.labels.add(label)

    return referenced_sources, targets, env_property_sets


def spans_touch_changed(spans, changed):
    if changed is None:
        return True
    return any(line in changed for start, end in spans for line in range(start, end + 1))


def check_ctest_hygiene(root, candidate_files, changed_map, audit_all, merge_base=None):
    problems = []
    cmake_rel = "tests/CMakeLists.txt"
    cmake_path = root / cmake_rel
    if not cmake_path.is_file():
        return problems

    cmake_text = cmake_path.read_text(encoding="utf-8", errors="replace")
    referenced_sources, targets, env_property_sets = parse_tests_cmake(cmake_text)
    uncommented_cmake = "\n".join(line.split("#", 1)[0] for line in cmake_text.splitlines())

    for path in sorted(candidate_files):
        if not is_test_source_cpp(path):
            continue
        if not (root / path).is_file():
            continue
        rel_under_tests = Path(path).relative_to("tests").as_posix()
        in_glob = any("*" in source and PurePosixPath("/", rel_under_tests).match(f"/{source}") for source in referenced_sources)
        if rel_under_tests not in referenced_sources and rel_under_tests not in uncommented_cmake and not in_glob:
            problems.append(
                Problem(
                    path,
                    1,
                    1,
                    "ctest-registration",
                    f"test source '{path}' is not referenced in {cmake_rel}",
                )
            )

    if not audit_all and cmake_rel not in changed_map:
        return problems
    cmake_changed = None if audit_all else changed_map[cmake_rel]

    base_targets = None
    base_env_set_counts = None
    if not audit_all and merge_base is not None:
        base_cmake_text = git_show_file(root, merge_base, cmake_rel)
        if base_cmake_text is not None:
            _, base_targets, base_env_property_sets = parse_tests_cmake(base_cmake_text)
            base_env_set_counts = Counter(
                (target_name, value, setter) for _, _, target_name, value, setter in base_env_property_sets
            )
        else:
            base_targets = {}
            base_env_set_counts = Counter()

    for target in targets.values():
        base_target = base_targets.get(target.name) if base_targets is not None else None
        labels_changed = base_targets is not None and (base_target is None or target.labels != base_target.labels)
        env_changed = base_targets is not None and (
            base_target is None
            or [val for _, val in target.env_values] != [val for _, val in base_target.env_values]
        )
        added_via_dai = base_targets is not None and (
            target.via_dai_add_test and (base_target is None or not base_target.via_dai_add_test)
        )

        flashing_lines = [line for line, val in target.env_values if "DEPTHAI_ALLOW_FACTORY_FLASHING" in val]
        if "onhost" in target.labels and flashing_lines:
            all_spans = target.add_spans + target.label_spans + target.env_spans
            if spans_touch_changed(all_spans, cmake_changed) or labels_changed or env_changed:
                problems.append(
                    Problem(
                        cmake_rel,
                        flashing_lines[0],
                        1,
                        "ctest-onhost-flashing",
                        f"target '{target.name}' is labeled 'onhost' while setting DEPTHAI_ALLOW_FACTORY_FLASHING",
                    )
                )

        if target.via_dai_add_test and (
            spans_touch_changed(target.add_spans + target.label_spans, cmake_changed)
            or labels_changed
            or added_via_dai
        ):
            report_line = target.add_spans[0][0] if target.add_spans else 1
            if not (target.labels & SCHEDULE_LABELS):
                problems.append(
                    Problem(
                        cmake_rel,
                        report_line,
                        1,
                        "ctest-labels",
                        f"target '{target.name}' has no CI schedule label (add one of: ci, ci_nightly, ci_weekly, manual)",
                    )
                )
            elif "manual" not in target.labels and not (target.labels & TARGET_LABELS):
                problems.append(
                    Problem(
                        cmake_rel,
                        report_line,
                        1,
                        "ctest-labels",
                        f"target '{target.name}' has schedule label(s) but no execution target label (e.g. onhost, ondevice, rvc2, rvc4)",
                    )
                )

    remaining_base_env_sets = Counter(base_env_set_counts) if base_env_set_counts is not None else None
    for line, spans, target_name, value, setter in env_property_sets:
        if not spans_touch_changed(spans, cmake_changed):
            if remaining_base_env_sets is None:
                continue
            env_key = (target_name, value, setter)
            if remaining_base_env_sets[env_key] > 0:
                remaining_base_env_sets[env_key] -= 1
                continue
        target = targets.get(target_name)
        overwrites_test_env = (target is not None and target.via_dai_add_test) or "${test_env}" not in value
        if overwrites_test_env:
            problems.append(
                Problem(
                    cmake_rel,
                    line,
                    1,
                    "ctest-env-clobber",
                    f"target '{target_name}' uses {setter} which overwrites test_env; "
                    f"use set_property(TEST {target_name} APPEND PROPERTY ENVIRONMENT ...) instead",
                )
            )

    return problems


def is_model_manifest(path):
    parts = Path(path).parts
    return len(parts) == 5 and parts[:3] == ("examples", "python", "models") and parts[4] == "model.yml"


def archive_stem(filename):
    for suffix in (".tar.gz", ".tar.xz", ".tar.bz2", ".tar", ".tgz", ".zip"):
        if filename.endswith(suffix):
            return filename[:-len(suffix)]
    return Path(filename).stem


def manifest_matchers(manifest_path):
    model_name = manifest_path.parent.name
    text = manifest_path.read_text(encoding="utf-8", errors="replace")
    file_names = MODEL_FILE_NAME.findall(text)
    substrings = set(file_names)
    substrings.add(f"models/{model_name}")
    patterns = [
        re.compile(rf"models\s*/\s*['\"]{re.escape(model_name)}['\"]"),
        re.compile(rf"--name\s+['\"]?{re.escape(model_name)}(?:['\"]|\s|$)"),
    ]
    if "unpack_archive" in text:
        for fn in file_names:
            stem = archive_stem(fn)
            if stem:
                substrings.add(f"models/{stem}")
                patterns.append(re.compile(rf"models\s*/\s*['\"]{re.escape(stem)}['\"]"))
    if not file_names:
        patterns.append(re.compile(rf"(?<![A-Za-z0-9_-]){re.escape(model_name)}(?![A-Za-z0-9_-])"))
    return substrings, patterns


def load_reference_corpus(root):
    corpus = []
    for folder in ("examples", "tests"):
        base = root / folder
        if not base.is_dir():
            continue
        for file_path in sorted(base.rglob("*")):
            if not file_path.is_file() or file_path.suffix.lower() in BINARY_SUFFIXES:
                continue
            rel = file_path.relative_to(root).as_posix()
            if rel.startswith(("examples/python/models/", "examples/python/downloader/")):
                continue
            if rel == "examples/python/install_requirements.py":
                continue
            try:
                corpus.append(file_path.read_text(encoding="utf-8", errors="ignore"))
            except OSError:
                continue
    return corpus


def check_model_manifests(root, candidate_files):
    manifests = [path for path in sorted(candidate_files) if is_model_manifest(path) and (root / path).is_file()]
    if not manifests:
        return []
    corpus = load_reference_corpus(root)
    problems = []
    for path in manifests:
        substrings, patterns = manifest_matchers(root / path)
        referenced = any(
            any(token in content for token in substrings) or any(pattern.search(content) for pattern in patterns)
            for content in corpus
        )
        if not referenced:
            problems.append(
                Problem(
                    path,
                    1,
                    1,
                    "dead-model-manifest",
                    f"model manifest '{path}' is not referenced by any file under examples/ or tests/",
                )
            )
    return problems


def is_gha_yaml(path):
    p = Path(path)
    if p.suffix not in {".yml", ".yaml"}:
        return False
    parts = p.parts
    if len(parts) == 3 and parts[:2] == (".github", "workflows"):
        return True
    if len(parts) >= 4 and parts[:2] == (".github", "actions") and p.name in {"action.yml", "action.yaml"}:
        return True
    return False


def strip_yaml_comment(text):
    in_single = False
    in_double = False
    escaped = False
    for idx, ch in enumerate(text):
        if escaped:
            escaped = False
            continue
        if in_double and ch == "\\":
            escaped = True
            continue
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif ch == "#" and not in_single and not in_double and (idx == 0 or text[idx - 1].isspace()):
            return text[:idx].rstrip()
    return text.rstrip()


def yaml_indent_width(line):
    expanded = line.expandtabs(2)
    return len(expanded) - len(expanded.lstrip(" "))


def find_gha_run_injections(text):
    lines = text.splitlines()
    findings = []
    index = 0
    while index < len(lines):
        line = lines[index]
        match = YAML_KEY_LINE.match(line)
        if not match:
            index += 1
            continue
        key_indent = len(match.group(1).expandtabs(2)) + len(match.group(2).expandtabs(2))
        key = match.group(3)
        raw_rest = match.group(4)
        rest = strip_yaml_comment(raw_rest.strip())
        block_match = YAML_BLOCK_SCALAR.match(rest) if rest else None

        if block_match is not None or (key == "run" and rest == ""):
            explicit_indent = None
            if block_match is not None:
                digits = block_match.group(2) or block_match.group(3)
                if digits:
                    explicit_indent = key_indent + int(digits)
            index += 1
            block_indent = explicit_indent
            block_lines = []
            while index < len(lines):
                bl = lines[index]
                if not bl.strip():
                    block_lines.append((index + 1, bl))
                    index += 1
                    continue
                cur_indent = yaml_indent_width(bl)
                if block_indent is None:
                    if cur_indent <= key_indent:
                        break
                    block_indent = cur_indent
                elif cur_indent < block_indent:
                    break
                block_lines.append((index + 1, bl))
                index += 1
            if key == "run" and block_lines:
                scanned_lines = (
                    block_lines
                    if block_match is not None
                    else [(line_no, strip_yaml_comment(text_line)) for line_no, text_line in block_lines]
                )
                joined = "\n".join(text_line for _, text_line in scanned_lines)
                line_offsets = []
                offset = 0
                for line_no, text_line in scanned_lines:
                    line_offsets.append((offset, offset + len(text_line), line_no))
                    offset += len(text_line) + 1
                for expr_match in GHA_EXPR.finditer(joined):
                    ctx = UNSAFE_GHA_CONTEXT.search(expr_match.group(1))
                    if ctx is None:
                        continue
                    pos = expr_match.start()
                    line_no = scanned_lines[0][0]
                    col = 1
                    for start_off, end_off, lno in line_offsets:
                        if start_off <= pos <= end_off:
                            line_no = lno
                            col = pos - start_off + 1
                            break
                    findings.append((line_no, col, ctx.group(0)))
        else:
            if key == "run":
                rest_col_offset = match.start(4)
                uncommented_rest = strip_yaml_comment(raw_rest)
                for expr_match in GHA_EXPR.finditer(uncommented_rest):
                    ctx = UNSAFE_GHA_CONTEXT.search(expr_match.group(1))
                    if ctx is not None:
                        findings.append((index + 1, rest_col_offset + expr_match.start() + 1, ctx.group(0)))
                index += 1
                while index < len(lines):
                    cont = lines[index]
                    if not cont.strip():
                        break
                    cur_indent = yaml_indent_width(cont)
                    if cur_indent <= key_indent or YAML_KEY_LINE.match(cont) or cont.lstrip().startswith("-"):
                        break
                    uncommented_cont = strip_yaml_comment(cont)
                    for expr_match in GHA_EXPR.finditer(uncommented_cont):
                        ctx = UNSAFE_GHA_CONTEXT.search(expr_match.group(1))
                        if ctx is not None:
                            findings.append((index + 1, expr_match.start() + 1, ctx.group(0)))
                    index += 1
            else:
                index += 1
    return findings


def check_gha_expression_injections(root, candidate_files, changed_map, audit_all):
    problems = []
    for path in sorted(candidate_files):
        if not is_gha_yaml(path):
            continue
        file_path = root / path
        if not file_path.is_file():
            continue
        changed = None if audit_all else changed_map.get(path)
        text = file_path.read_text(encoding="utf-8", errors="replace")
        for line, col, expr in find_gha_run_injections(text):
            if changed is not None and line not in changed:
                continue
            problems.append(
                Problem(
                    path,
                    line,
                    col,
                    "gha-expression-injection",
                    f"direct '${{{{ {expr} }}}}' interpolation inside run: block; bind it via env: and reference the environment variable instead",
                )
            )
    return problems


def is_ci_or_scripts_sh(path):
    return (path.startswith("ci/") or path.startswith("scripts/")) and path.endswith(".sh")


def has_shell_errexit(text):
    lines = text.splitlines()
    if lines and SHEBANG_ERREXIT.match(lines[0]):
        return True
    for line in lines:
        if not line or line[0].isspace() or line.startswith("#"):
            continue
        if SHELL_ERREXIT.match(line):
            return True
    return False


def check_shell_scripts(root, candidate_sh_files):
    problems = []
    for path in sorted(candidate_sh_files):
        if not is_ci_or_scripts_sh(path):
            continue
        file_path = root / path
        if not file_path.is_file():
            continue
        text = file_path.read_text(encoding="utf-8", errors="replace")
        if not has_shell_errexit(text):
            problems.append(
                Problem(
                    path,
                    1,
                    1,
                    "shell-errexit",
                    f"shell script '{path}' must enable fail-fast mode (e.g. 'set -euo pipefail' or 'set -e')",
                )
            )
    return problems


def _strip_cpp_comments_per_line(text):
    result = []
    in_block = False
    for raw in text.splitlines():
        out = []
        idx = 0
        length = len(raw)
        in_str = False
        while idx < length:
            if in_block:
                end = raw.find("*/", idx)
                if end == -1:
                    idx = length
                    break
                in_block = False
                idx = end + 2
                continue
            ch = raw[idx]
            if in_str:
                out.append(ch)
                if ch == "\\" and idx + 1 < length:
                    out.append(raw[idx + 1])
                    idx += 2
                    continue
                if ch == '"':
                    in_str = False
                idx += 1
                continue
            if ch == '"':
                in_str = True
                out.append(ch)
                idx += 1
                continue
            if ch == "/" and idx + 1 < length and raw[idx + 1] == "/":
                break
            if ch == "/" and idx + 1 < length and raw[idx + 1] == "*":
                in_block = True
                idx += 2
                continue
            out.append(ch)
            idx += 1
        result.append("".join(out))
    return result


def parse_python_tests_cmake(text):
    registered = set()
    for cmd in tokenize_cmake_commands(text):
        lower = cmd.name.lower()
        if lower == "set" and cmd.args and cmd.args[0] == "PYBIND11_TEST_FILES":
            entries = cmd.args[1:]
        elif lower == "list" and len(cmd.args) >= 3 and cmd.args[0].upper() == "APPEND" and cmd.args[1] == "PYBIND11_TEST_FILES":
            entries = cmd.args[2:]
        else:
            continue
        for item in entries:
            name = PurePosixPath(item).name
            if name.endswith(".cpp"):
                registered.add(name[:-4] + ".py")
                registered.add(name)
            elif name.endswith(".py"):
                registered.add(name)
    return registered


def is_python_binding_test(path):
    parts = PurePosixPath(path).parts
    if len(parts) != 4 or parts[:3] != ("bindings", "python", "tests"):
        return False
    name = parts[3]
    if name == "conftest.py" or not name.endswith(".py"):
        return False
    return name.endswith("_test.py") or name.startswith("test_")


def _normalize_test_lines_for_clones(path, text):
    is_cpp = PurePosixPath(path).suffix.lower() in {".cpp", ".cc", ".cxx", ".hpp", ".h"}
    stripped_lines = _strip_cpp_comments_per_line(text) if is_cpp else [line.split("#", 1)[0] for line in text.splitlines()]
    normalized = []
    for line_no, code in enumerate(stripped_lines, 1):
        cleaned = code.strip()
        if not cleaned:
            continue
        if is_cpp and cleaned.startswith(("#include", "#pragma", "using ", "namespace ")):
            continue
        if not is_cpp and cleaned.startswith(("import ", "from ")):
            continue
        collapsed = re.sub(r"\s+", " ", cleaned)
        if collapsed in TRIVIAL_CLONE_LINES:
            continue
        normalized.append((line_no, collapsed))
    return normalized


def _is_clone_candidate_test(path):
    posix = PurePosixPath(path).as_posix()
    suffix = PurePosixPath(posix).suffix.lower()
    if posix.startswith("tests/src/") and suffix == ".cpp":
        return True
    if posix.startswith("bindings/python/tests/") and suffix == ".py":
        return PurePosixPath(posix).name != "conftest.py"
    return False


def _is_sleep_call_ast(node):
    if not isinstance(node, ast.Call):
        return False
    func = node.func
    if isinstance(func, ast.Attribute) and func.attr == "sleep":
        return isinstance(func.value, ast.Name) and func.value.id == "time"
    return False


def check_test_hygiene(root, candidate_files, changed_map, audit_all):
    problems = []

    py_cmake_rel = "bindings/python/tests/CMakeLists.txt"
    py_cmake_path = root / py_cmake_rel
    if py_cmake_path.is_file():
        registered_py = parse_python_tests_cmake(py_cmake_path.read_text(encoding="utf-8", errors="replace"))
        for path in sorted(candidate_files):
            if not is_python_binding_test(path):
                continue
            if not (root / path).is_file():
                continue
            name = PurePosixPath(path).name
            if name not in registered_py:
                problems.append(
                    Problem(
                        path,
                        1,
                        1,
                        "pytest-registration",
                        f"Python test '{path}' is not listed in PYBIND11_TEST_FILES in {py_cmake_rel}",
                    )
                )

    for path in sorted(candidate_files):
        file_path = root / path
        if not file_path.is_file():
            continue
        posix = PurePosixPath(path).as_posix()
        suffix = PurePosixPath(posix).suffix.lower()
        changed = None if audit_all else changed_map.get(path)
        if not audit_all and changed is not None and not changed:
            continue

        if posix.startswith("tests/src/") and suffix in {".cpp", ".cc", ".cxx", ".hpp", ".h"}:
            raw_text = file_path.read_text(encoding="utf-8", errors="replace")
            raw_lines = raw_text.splitlines()
            code_lines = _strip_cpp_comments_per_line(raw_text)
            is_onhost = posix.startswith("tests/src/onhost_tests/")
            for line_no, code in enumerate(code_lines, 1):
                if changed is not None and line_no not in changed:
                    continue
                sanitized = CPP_STRING_LITERAL_RE.sub('""', code)
                taut = CPP_TAUTOLOGY_RE.search(sanitized)
                if taut is not None:
                    problems.append(
                        Problem(
                            path,
                            line_no,
                            taut.start() + 1,
                            "test-tautology",
                            f"tautological assertion '{taut.group(0)}' does not verify real behaviour",
                        )
                    )
                if is_onhost and not audit_all:
                    sleep_match = CPP_SLEEP_RE.search(sanitized)
                    if sleep_match is not None and ALLOW_SLEEP_MARKER not in raw_lines[line_no - 1]:
                        problems.append(
                            Problem(
                                path,
                                line_no,
                                sleep_match.start() + 1,
                                "test-host-sleep",
                                f"avoid wall-clock sleep in onhost test (use condition variables/barriers, or annotate with '{ALLOW_SLEEP_MARKER}')",
                            )
                        )
        elif posix.startswith("bindings/python/tests/") and suffix == ".py":
            raw_text = file_path.read_text(encoding="utf-8", errors="replace")
            raw_lines = raw_text.splitlines()
            try:
                tree = ast.parse(raw_text)
            except SyntaxError:
                continue
            for node in ast.walk(tree):
                line_no = getattr(node, "lineno", None)
                if line_no is None or (changed is not None and line_no not in changed):
                    continue
                if isinstance(node, ast.Assert):
                    test = node.test
                    is_true = isinstance(test, ast.Constant) and test.value is True
                    is_not_false = (
                        isinstance(test, ast.UnaryOp)
                        and isinstance(test.op, ast.Not)
                        and isinstance(test.operand, ast.Constant)
                        and test.operand.value is False
                    )
                    if is_true or is_not_false:
                        problems.append(
                            Problem(
                                path,
                                line_no,
                                getattr(node, "col_offset", 0) + 1,
                                "test-tautology",
                                "tautological 'assert True' / 'assert not False' does not verify real behaviour",
                            )
                        )
                elif not audit_all and _is_sleep_call_ast(node):
                    if line_no <= len(raw_lines) and ALLOW_SLEEP_MARKER not in raw_lines[line_no - 1]:
                        problems.append(
                            Problem(
                                path,
                                line_no,
                                getattr(node, "col_offset", 0) + 1,
                                "test-host-sleep",
                                f"avoid time.sleep in Python unit test (use threading.Event/Barrier, or annotate with '{ALLOW_SLEEP_MARKER}')",
                            )
                        )

    clone_candidates = sorted(p for p in candidate_files if _is_clone_candidate_test(p) and (root / p).is_file())
    if clone_candidates:
        all_test_files = sorted(p for p in all_repo_files(root) if _is_clone_candidate_test(p) and (root / p).is_file())
        window_index = {}
        parsed_cache = {}
        for other in all_test_files:
            norm = _normalize_test_lines_for_clones(other, (root / other).read_text(encoding="utf-8", errors="replace"))
            parsed_cache[other] = norm
            for idx in range(len(norm) - CLONE_WINDOW + 1):
                window = tuple(line for _, line in norm[idx:idx + CLONE_WINDOW])
                if sum(len(line.replace(" ", "")) for line in window) < CLONE_MIN_CHARS:
                    continue
                entries = window_index.setdefault(window, [])
                if len(entries) < 2 and all(existing_path != other for existing_path, _ in entries):
                    entries.append((other, norm[idx][0]))

        for path in clone_candidates:
            changed = None if audit_all else changed_map.get(path)
            norm = parsed_cache.get(path)
            if norm is None:
                norm = _normalize_test_lines_for_clones(path, (root / path).read_text(encoding="utf-8", errors="replace"))
            for idx in range(len(norm) - CLONE_WINDOW + 1):
                slice_items = norm[idx:idx + CLONE_WINDOW]
                if changed is not None:
                    touched = sum(1 for line_no, _ in slice_items if line_no in changed)
                    if touched < CLONE_MIN_CHANGED_LINES:
                        continue
                window = tuple(line for _, line in slice_items)
                if sum(len(line.replace(" ", "")) for line in window) < CLONE_MIN_CHARS:
                    continue
                entries = window_index.get(window, ())
                match = next(((other_path, other_line) for other_path, other_line in entries if other_path != path), None)
                if match is not None:
                    problems.append(
                        Problem(
                            path,
                            slice_items[0][0],
                            1,
                            "test-copy-paste-clone",
                            f"{CLONE_WINDOW}+ line block duplicated verbatim from {match[0]}:{match[1]}; extract a shared helper or parameterized harness",
                        )
                    )
                    break

    return problems


def find_problems(root, base="origin/develop", audit_all=False):
    merge_base = None
    if audit_all:
        all_files = set(all_repo_files(root))
        changed_map = {}
        new_sh_files = all_files
    else:
        merge_base = git(root, "merge-base", base, "HEAD").strip()
        changed_map = changed_lines(root, base)
        added, modified = changed_file_statuses(root, base)
        all_files = added | modified | set(changed_map.keys())
        new_sh_files = added

    problems = []
    problems.extend(check_ctest_hygiene(root, all_files, changed_map, audit_all, merge_base=merge_base))
    problems.extend(check_model_manifests(root, all_files))
    problems.extend(check_gha_expression_injections(root, all_files, changed_map, audit_all))
    problems.extend(check_shell_scripts(root, new_sh_files))
    problems.extend(check_test_hygiene(root, all_files, changed_map, audit_all))
    problems.sort(key=lambda p: (p.path, p.line, p.column, p.rule))
    return problems


def escape_data(text):
    return text.replace("%", "%25").replace("\r", "%0D").replace("\n", "%0A")


def escape_property(text):
    return escape_data(text).replace(":", "%3A").replace(",", "%2C")


def main(argv=None, root=ROOT):
    parser = argparse.ArgumentParser(
        description=(
            "Check repository hygiene guardrails (CTest registration/labels, dead model manifests, "
            "GitHub Actions expression injections, and shell script fail-fast flags). "
            "Exit code: 0 no problems, 1 problems, 2 the check could not run."
        )
    )
    parser.add_argument("--base", default="origin/develop", help="branch or commit to compare with (default: origin/develop)")
    parser.add_argument("--all", action="store_true", dest="audit_all", help="audit the entire repository instead of only changes since --base")
    args = parser.parse_args(argv)

    try:
        problems = find_problems(root, base=args.base, audit_all=args.audit_all)
    except subprocess.CalledProcessError as error:
        print(f"check_repo_hygiene: git failed: {error.stderr.decode('utf-8', 'replace').strip()}", file=sys.stderr)
        return 2
    except ValueError as error:
        print(f"check_repo_hygiene: {error}", file=sys.stderr)
        return 2

    annotate = os.environ.get("GITHUB_ACTIONS") == "true"
    for problem in problems:
        print(f"{problem.path}:{problem.line}:{problem.column}: [{problem.rule}] {problem.message}")
        if annotate:
            location = f"file={escape_property(problem.path)},line={problem.line},col={problem.column}"
            title = f"Repo hygiene ({escape_property(problem.rule)})"
            print(f"::error {location},title={title}::{escape_data(problem.message)}")

    if problems:
        print(f"\n{len(problems)} repository hygiene problem(s) found.", file=sys.stderr)
        return 1
    print("No repository hygiene problems found.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
