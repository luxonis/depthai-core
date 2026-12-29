#!/usr/bin/env python3
"""Two-layer PR-diff mutation testing for depthai-core.

Layer 1 (Counterfactual PR Check):
  Reverts only the changed production files to the base ref while keeping the PR's
  new/modified tests, rebuilds touched targets, and runs the touched tests. At least
  one test must fail against the base production code (0% equivalent-mutant noise).

Layer 2 (Diff-Scoped Mutant Testing):
  Mutates only changed, non-arid production lines (optionally intersected with line
  coverage) across C++ (compile-once tree-sitter-cpp mutant schemata), Rust
  (cargo-mutants --in-diff), and Python (AST diff mutator). Caps reported survivors
  at <= 1 per line and <= 7 per PR to eliminate alert fatigue.

Exit codes:
  0  checks passed (or advisory mode)
  1  baseline tests failed, Layer 1 failed, or Layer 2 fell below gate
  2  invalid arguments or missing prerequisites
"""

import argparse
import ast
from concurrent.futures import ThreadPoolExecutor, as_completed
from contextlib import contextmanager
from dataclasses import asdict, dataclass, field
import glob
import json
import os
from pathlib import Path, PurePosixPath
import re
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time

from tree_sitter import Language, Parser
import tree_sitter_cpp

ROOT = Path(__file__).resolve().parents[1]
CPP_PARSER = Parser(Language(tree_sitter_cpp.language()))

CPP_SUFFIXES = frozenset({".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx"})
PYTHON_SUFFIXES = frozenset({".py"})
RUST_SUFFIXES = frozenset({".rs"})

SKIPPED_PREFIXES = (
    "3rdparty/",
    "external/",
    "shared/",
    "examples/",
    "generated/",
    "docs/",
    "device/rvc4/src/vendor/",
    "src/bspatch/",
    "include/depthai/utility/span.hpp",
    "include/depthai/utility/spimpl.h",
)
PROD_CPP_PREFIXES = ("include/", "src/", "device/rvc4/src/", "bindings/python/src/")
PROD_PYTHON_PREFIXES = ("ci/", "bindings/python/src/", "scripts/")
TEST_PREFIXES = ("tests/", "bindings/python/tests/", "ci/tests/")

HUNK_RE = re.compile(r"^@@ -\S+ \+(\d+)(?:,(\d+))? @@")
GIT_ESCAPES = {"a": 7, "b": 8, "t": 9, "n": 10, "v": 11, "f": 12, "r": 13, '"': 34, "\\": 92}
LINE_BREAK_BYTES_RE = re.compile(rb"\r\n|\n|\r")
CMAKE_VAR_REF_RE = re.compile(r"\$\{([A-Za-z_][A-Za-z0-9_]*)\}")
CMAKE_BRACKET_OPEN_RE = re.compile(r"\[(=*)\[")
GCC_CLANG_ERR_RE = re.compile(r"((?:[A-Za-z]:)?[^\s:(]+):(\d+)(?::\d+)?:\s*(?:fatal\s+)?error:")
MSVC_ERR_RE = re.compile(r"((?:[A-Za-z]:)?[^\r\n(:]+)\((\d+)(?:,\d+)?\)\s*:\s*(?:fatal\s+)?error\s+[A-Z]+\d*:")

ARID_CPP_ANCESTORS = frozenset({
    "array_declarator",
    "attribute_specifier",
    "comment",
    "enumerator",
    "preproc_def",
    "preproc_elif",
    "preproc_function_def",
    "preproc_if",
    "preproc_include",
    "static_assert_declaration",
    "template_argument_list",
    "template_parameter_list",
})

ARID_CPP_CALL_RE = re.compile(
    r"(?:^|::|->|\.)(?:"
    r"logger|spdlog|SPDLOG_|DAI_LOG|DAI_CHECK|assert|printf|fprintf|snprintf|sprintf|"
    r"reserve|shrink_to_fit|trace|debug|info|warn|error|critical|log|cout|cerr|clog"
    r")\b"
)
STRINGY_CPP_IDENT_RE = re.compile(
    r"(?:std::string|to_string|\.str\s*\(|\"|'|\b(?:name|msg|message|str|path|prefix|suffix|text|err|error|label|key|fmt|desc|reason|url|uri)\b)",
    re.IGNORECASE,
)
INT_LITERAL_RE = re.compile(r"^(\d+)([uUlL]*)$")

RELATIONAL_SWAPS = {"<": "<=", "<=": "<", ">": ">=", ">=": ">", "==": "!=", "!=": "=="}
LOGICAL_SWAPS = {"&&": "||", "||": "&&"}
ARITHMETIC_SWAPS = {"+": "-", "-": "+", "*": "/", "/": "*"}

SCHEMATA_GUARD = "DAI_MUTATION_SCHEMATA_HELPER"
SCHEMATA_HELPER = (
    "\n#ifndef DAI_MUTATION_SCHEMATA_HELPER\n"
    "#define DAI_MUTATION_SCHEMATA_HELPER\n"
    "#include <cstdlib>\n"
    "namespace dai_mutation_schemata {\n"
    "inline int activeMutant() noexcept {\n"
    "    static const int id = []() noexcept -> int {\n"
    "        const char* env = std::getenv(\"DAI_MUTANT_ID\");\n"
    "        return env ? std::atoi(env) : 0;\n"
    "    }();\n"
    "    return id;\n"
    "}\n"
    "}\n"
    "#endif\n"
)


@dataclass(frozen=True)
class Mutant:
    id: int
    path: str
    line: int
    operator: str
    original: str
    mutated: str
    start_byte: int = 0
    end_byte: int = 0
    kind: str = "expr"


@dataclass
class MutantOutcome:
    mutant: Mutant
    status: str
    duration_s: float = 0.0
    killed_by: str = ""


@dataclass
class Layer1Result:
    status: str
    reason: str
    duration_s: float = 0.0
    failed_command: str = ""


@dataclass
class Report:
    base: str
    head: str
    layer1: Layer1Result | None = None
    outcomes: list[MutantOutcome] = field(default_factory=list)
    uncovered_lines: dict[str, list[int]] = field(default_factory=dict)
    skipped_notes: list[str] = field(default_factory=list)
    baseline_s: float = 0.0
    compile_s: float = 0.0

    def evaluated_outcomes(self) -> list[MutantOutcome]:
        return [item for item in self.outcomes if item.status in ("killed", "timeout", "survived")]

    def killed_count(self) -> int:
        return sum(1 for item in self.outcomes if item.status in ("killed", "timeout"))

    def survived(self) -> list[MutantOutcome]:
        return [item for item in self.outcomes if item.status == "survived"]

    def score_pct(self) -> float | None:
        evaluated = self.evaluated_outcomes()
        if not evaluated:
            return None
        return 100.0 * sum(1 for item in evaluated if item.status != "survived") / len(evaluated)


@contextmanager
def _guard_sigterm():
    if not hasattr(signal, "SIGTERM") or threading.current_thread() is not threading.main_thread():
        yield
        return

    def _handle_sigterm(_signum, _frame):
        raise KeyboardInterrupt("Received SIGTERM")

    previous = signal.signal(signal.SIGTERM, _handle_sigterm)
    try:
        yield
    finally:
        signal.signal(signal.SIGTERM, previous)


def git(root, *args, check=True):
    result = subprocess.run(["git", "-C", str(root), *args], capture_output=True, check=check)
    return result.stdout.decode("utf-8", "replace")


def git_show_bytes(root, rev, path):
    result = subprocess.run(["git", "-C", str(root), "show", f"{rev}:{path}"], capture_output=True, check=False)
    if result.returncode != 0:
        return None
    return result.stdout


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
    return out.decode("utf-8", "surrogateescape")


def _clean_diff_header_path(raw_target: str, prefix: str) -> str | None:
    if raw_target == "/dev/null":
        return None
    if raw_target.startswith('"') and raw_target.endswith('"'):
        target = unquote_path(raw_target[1:-1])
    else:
        target = raw_target.removesuffix("\t")
    if target.startswith(prefix):
        target = target[len(prefix):]
    return PurePosixPath(target).as_posix()


def parse_diff_lines(diff_text):
    changed = {}
    current = None
    for raw_line in diff_text.splitlines():
        if raw_line.startswith("+++ "):
            current = _clean_diff_header_path(raw_line[4:], "b/")
            if current is not None:
                changed.setdefault(current, set())
            continue
        if current is None:
            continue
        match = HUNK_RE.match(raw_line)
        if not match:
            continue
        start = int(match.group(1))
        count = 1 if match.group(2) is None else int(match.group(2))
        for line_no in range(start, start + count):
            changed[current].add(line_no)
    return {path: lines for path, lines in changed.items() if lines}


def _collect_touched_paths(root, merge_base, head=None) -> set[str]:
    args = ["diff", "--name-status", "--find-renames", "-z", merge_base]
    if head:
        args.append(head)
    raw = git(root, *args)
    tokens = [tok for tok in raw.split("\0") if tok]
    touched = set()
    idx = 0
    while idx < len(tokens):
        status = tokens[idx]
        if status.startswith(("R", "C")):
            if idx + 2 < len(tokens):
                touched.add(PurePosixPath(tokens[idx + 1]).as_posix())
                touched.add(PurePosixPath(tokens[idx + 2]).as_posix())
            idx += 3
        else:
            if idx + 1 < len(tokens):
                touched.add(PurePosixPath(tokens[idx + 1]).as_posix())
            idx += 2
    if head is None:
        untracked = git(root, "ls-files", "--others", "--exclude-standard", "-z")
        for path in untracked.split("\0"):
            if path:
                touched.add(PurePosixPath(path).as_posix())
    return touched


def get_diff_info(root, base, head=None):
    merge_base = git(root, "merge-base", base, head or "HEAD").strip()
    args = ["diff", "--unified=0", "--no-color", "--no-ext-diff", "--diff-filter=AMR", merge_base]
    if head:
        args.append(head)
    diff_text = git(root, *args)
    added_lines = parse_diff_lines(diff_text)
    touched_paths = _collect_touched_paths(root, merge_base, head)
    if head is None:
        for path in touched_paths:
            if path not in added_lines and (root / path).is_file():
                base_bytes = git_show_bytes(root, merge_base, path)
                if base_bytes is None:
                    line_count = len((root / path).read_bytes().splitlines())
                    if line_count > 0:
                        added_lines[path] = set(range(1, line_count + 1))
    return merge_base, added_lines, touched_paths


def get_diff_lines(root, base, head=None):
    merge_base, added_lines, _ = get_diff_info(root, base, head)
    return merge_base, added_lines


def is_skipped_path(path):
    posix = PurePosixPath(path).as_posix()
    if any(part.startswith(".") for part in PurePosixPath(posix).parts):
        return True
    return any(posix == prefix or posix.startswith(prefix) for prefix in SKIPPED_PREFIXES)


def is_test_path(path):
    posix = PurePosixPath(path).as_posix()
    return any(posix.startswith(prefix) for prefix in TEST_PREFIXES)


def classify_path(path):
    posix = PurePosixPath(path).as_posix()
    if is_skipped_path(posix):
        return "skipped"
    if is_test_path(posix):
        return "test"
    suffix = PurePosixPath(posix).suffix.lower()
    if suffix in CPP_SUFFIXES and any(posix.startswith(p) for p in PROD_CPP_PREFIXES):
        return "cpp"
    if suffix in RUST_SUFFIXES and posix.startswith("rust/"):
        return "rust"
    if suffix in PYTHON_SUFFIXES and any(posix.startswith(p) for p in PROD_PYTHON_PREFIXES):
        return "python"
    return "other"


def _expand_llvm_segments(segments) -> set[int]:
    covered = set()
    for idx, seg in enumerate(segments):
        if len(seg) < 4:
            continue
        start_line = int(seg[0])
        count = int(seg[2])
        has_count = bool(seg[3])
        if not has_count or count <= 0:
            continue
        if idx + 1 < len(segments) and len(segments[idx + 1]) >= 2:
            next_line = int(segments[idx + 1][0])
            next_col = int(segments[idx + 1][1])
            end_line = next_line if next_col > 1 else max(start_line, next_line - 1)
        else:
            end_line = start_line
        covered.update(range(start_line, end_line + 1))
    return covered


def load_coverage_map(coverage_path, root):
    if not coverage_path:
        return None
    data = json.loads(Path(coverage_path).read_text(encoding="utf-8"))
    covered = {}
    if isinstance(data, dict) and "files" in data and isinstance(data["files"], list):
        for entry in data["files"]:
            file_path = _normalize_cov_path(entry.get("file", ""), root)
            lines = {int(item["line_number"]) for item in entry.get("lines", []) if int(item.get("count", 0)) > 0}
            covered.setdefault(file_path, set()).update(lines)
        return covered
    if isinstance(data, dict) and "data" in data and isinstance(data["data"], list):
        for block in data["data"]:
            for entry in block.get("files", []):
                file_path = _normalize_cov_path(entry.get("filename", ""), root)
                covered.setdefault(file_path, set()).update(_expand_llvm_segments(entry.get("segments", [])))
        return covered
    if isinstance(data, dict):
        for raw_path, raw_lines in data.items():
            file_path = _normalize_cov_path(raw_path, root)
            covered[file_path] = {int(n) for n in raw_lines}
        return covered
    raise ValueError(f"Unsupported coverage JSON schema in {coverage_path}")


def _normalize_cov_path(raw_path: str, root: Path) -> str:
    candidate = Path(raw_path)
    if candidate.is_absolute():
        try:
            return candidate.resolve().relative_to(root.resolve()).as_posix()
        except ValueError:
            return candidate.as_posix()
    return PurePosixPath(raw_path).as_posix()


def filter_covered_lines(changed_lines, coverage_map):
    if coverage_map is None:
        return dict(changed_lines), {}
    mutatable = {}
    uncovered = {}
    for path, lines in changed_lines.items():
        if path not in coverage_map:
            mutatable[path] = set(lines)
            continue
        hit = lines & coverage_map[path]
        missed = sorted(lines - coverage_map[path])
        if hit:
            mutatable[path] = hit
        if missed:
            uncovered[path] = missed
    return mutatable, uncovered


def _node_text(source: bytes, node) -> str:
    return source[node.start_byte:node.end_byte].decode("utf-8", "replace")


def _walk_preorder(node):
    stack = [node]
    while stack:
        current = stack.pop()
        yield current
        stack.extend(reversed(current.children))


def _has_constexpr_specifier(source: bytes, node) -> bool:
    for child in node.children:
        if child.type in ("storage_class_specifier", "type_qualifier", "constexpr"):
            if _node_text(source, child).strip() in ("constexpr", "consteval"):
                return True
        if child.type == "declaration_specifiers":
            text = _node_text(source, child)
            if "constexpr" in text or "consteval" in text:
                return True
    return False


def _is_in_for_init_or_update(node) -> bool:
    current = node
    while current.parent is not None:
        parent = current.parent
        if parent.type == "for_statement":
            init_node = parent.child_by_field_name("initializer")
            update_node = parent.child_by_field_name("update")
            if current in (init_node, update_node):
                return True
        current = parent
    return False


def _is_in_case_label(node) -> bool:
    current = node
    while current.parent is not None:
        parent = current.parent
        if parent.type == "case_statement":
            value_node = parent.child_by_field_name("value")
            if value_node is not None and current == value_node:
                return True
        current = parent
    return False


def _is_arid_cpp_node(source: bytes, node) -> bool:
    if _is_in_for_init_or_update(node) or _is_in_case_label(node):
        return True
    current = node
    while current is not None:
        if current.type in ARID_CPP_ANCESTORS:
            return True
        if current.type in ("function_definition", "declaration", "field_declaration") and _has_constexpr_specifier(source, current):
            return True
        if current.type == "call_expression":
            fn_node = current.child_by_field_name("function")
            if fn_node is not None and ARID_CPP_CALL_RE.search(_node_text(source, fn_node)):
                return True
        if current.type == "binary_expression":
            op_node = current.child_by_field_name("operator")
            left_node = current.child_by_field_name("left")
            if op_node is not None and left_node is not None and _node_text(source, op_node) == "<<" and ARID_CPP_CALL_RE.search(_node_text(source, left_node)):
                return True
        current = current.parent
    return False


def _is_inside_lambda_or_function_body(node) -> bool:
    current = node.parent
    while current is not None:
        if current.type in ("compound_statement", "lambda_expression"):
            return True
        current = current.parent
    return False


def _cpp_int_replacement(text: str) -> str | None:
    match = INT_LITERAL_RE.match(text)
    if not match:
        return None
    value = int(match.group(1))
    suffix = match.group(2)
    if value == 0:
        return f"1{suffix}"
    if value == 1:
        return f"0{suffix}"
    return f"{value - 1}{suffix}"


def _is_safe_int_literal(node) -> bool:
    parent = node.parent
    if parent is None:
        return False
    if parent.type in ("subscript_argument_list", "return_statement"):
        return True
    if parent.type == "binary_expression":
        op_node = parent.child_by_field_name("operator")
        if op_node is not None and op_node.text in (b"+", b"-", b"*", b"/", b"%", b"<", b"<=", b">", b">="):
            return True
    return False


def find_cpp_mutants(path, source_bytes, changed_lines, start_id=1):
    tree = CPP_PARSER.parse(source_bytes)
    mutants = []
    next_id = start_id
    for node in _walk_preorder(tree.root_node):
        start_line = node.start_point[0] + 1
        end_line = node.end_point[0] + 1
        if not any(line in changed_lines for line in range(start_line, end_line + 1)):
            continue
        if not _is_inside_lambda_or_function_body(node) or _is_arid_cpp_node(source_bytes, node):
            continue

        if node.type == "expression_statement" and start_line in changed_lines:
            named = [child for child in node.children if child.is_named]
            if len(named) == 1 and named[0].type == "call_expression":
                text = _node_text(source_bytes, node).strip()
                if not ARID_CPP_CALL_RE.search(text):
                    mutants.append(Mutant(
                        id=next_id,
                        path=path,
                        line=start_line,
                        operator="remove_void_call",
                        original=text,
                        mutated="/* omitted */",
                        start_byte=node.start_byte,
                        end_byte=node.end_byte,
                        kind="stmt_skip",
                    ))
                    next_id += 1
            continue

        if node.type == "binary_expression":
            op_node = node.child_by_field_name("operator")
            left = node.child_by_field_name("left")
            right = node.child_by_field_name("right")
            if op_node is None or left is None or right is None:
                continue
            op_line = op_node.start_point[0] + 1
            if op_line not in changed_lines:
                continue
            op_text = _node_text(source_bytes, op_node)
            full_text = _node_text(source_bytes, node)
            if op_text in RELATIONAL_SWAPS:
                new_op = RELATIONAL_SWAPS[op_text]
                mutants.append(Mutant(
                    id=next_id,
                    path=path,
                    line=op_line,
                    operator="relational",
                    original=op_text,
                    mutated=new_op,
                    start_byte=node.start_byte,
                    end_byte=node.end_byte,
                    kind=f"binop:{op_node.start_byte}:{op_node.end_byte}:{new_op}",
                ))
                next_id += 1
            elif op_text in LOGICAL_SWAPS:
                new_op = LOGICAL_SWAPS[op_text]
                mutants.append(Mutant(
                    id=next_id,
                    path=path,
                    line=op_line,
                    operator="logical",
                    original=op_text,
                    mutated=new_op,
                    start_byte=node.start_byte,
                    end_byte=node.end_byte,
                    kind=f"binop:{op_node.start_byte}:{op_node.end_byte}:{new_op}",
                ))
                next_id += 1
            elif op_text in ARITHMETIC_SWAPS:
                if op_text == "+" and STRINGY_CPP_IDENT_RE.search(full_text):
                    continue
                new_op = ARITHMETIC_SWAPS[op_text]
                mutants.append(Mutant(
                    id=next_id,
                    path=path,
                    line=op_line,
                    operator="arithmetic",
                    original=op_text,
                    mutated=new_op,
                    start_byte=node.start_byte,
                    end_byte=node.end_byte,
                    kind=f"binop:{op_node.start_byte}:{op_node.end_byte}:{new_op}",
                ))
                next_id += 1
            continue

        if node.type == "unary_expression" and start_line in changed_lines:
            op_node = node.child_by_field_name("operator")
            arg_node = node.child_by_field_name("argument")
            if op_node is None or arg_node is None:
                continue
            op_text = _node_text(source_bytes, op_node)
            if op_text == "!":
                mutants.append(Mutant(
                    id=next_id,
                    path=path,
                    line=start_line,
                    operator="logical",
                    original=_node_text(source_bytes, node),
                    mutated=f"static_cast<bool>({_node_text(source_bytes, arg_node)})",
                    start_byte=node.start_byte,
                    end_byte=node.end_byte,
                    kind=f"unary_not:{arg_node.start_byte}:{arg_node.end_byte}",
                ))
                next_id += 1
            elif op_text == "-":
                mutants.append(Mutant(
                    id=next_id,
                    path=path,
                    line=start_line,
                    operator="arithmetic",
                    original=_node_text(source_bytes, node),
                    mutated=f"+({_node_text(source_bytes, arg_node)})",
                    start_byte=node.start_byte,
                    end_byte=node.end_byte,
                    kind=f"unary_neg:{arg_node.start_byte}:{arg_node.end_byte}",
                ))
                next_id += 1
            continue

        if node.type in ("true", "false") and start_line in changed_lines:
            orig = _node_text(source_bytes, node)
            flipped = "false" if orig == "true" else "true"
            mutants.append(Mutant(
                id=next_id,
                path=path,
                line=start_line,
                operator="constant_return",
                original=orig,
                mutated=flipped,
                start_byte=node.start_byte,
                end_byte=node.end_byte,
                kind=f"literal:{flipped}",
            ))
            next_id += 1
            continue

        if node.type == "number_literal" and start_line in changed_lines and _is_safe_int_literal(node):
            orig = _node_text(source_bytes, node)
            replaced = _cpp_int_replacement(orig)
            if replaced is not None:
                mutants.append(Mutant(
                    id=next_id,
                    path=path,
                    line=start_line,
                    operator="constant_return",
                    original=orig,
                    mutated=replaced,
                    start_byte=node.start_byte,
                    end_byte=node.end_byte,
                    kind=f"literal:{replaced}",
                ))
                next_id += 1
    return mutants


def _helper_insertion_offset(source_bytes: bytes) -> int:
    tree = CPP_PARSER.parse(source_bytes)
    offset = 0
    for child in tree.root_node.children:
        if child.type in ("preproc_include", "preproc_pragma", "comment"):
            offset = child.end_byte
            continue
        if child.type == "preproc_call" and b"pragma" in source_bytes[child.start_byte:child.end_byte]:
            offset = child.end_byte
            continue
        break
    return offset


def _dedupe_exact_spans(mutants: list[Mutant]) -> list[Mutant]:
    chosen = []
    seen_spans = set()
    for mutant in sorted(mutants, key=lambda m: (m.start_byte, -(m.end_byte - m.start_byte), m.id)):
        span = (mutant.start_byte, mutant.end_byte)
        if span in seen_spans:
            continue
        seen_spans.add(span)
        chosen.append(mutant)
    return chosen


def _render_region(source_bytes: bytes, start_byte: int, end_byte: int, children) -> bytes:
    pieces = []
    cursor = start_byte
    for child, grandchildren in children:
        pieces.append(source_bytes[cursor:child.start_byte])
        pieces.append(_render_cpp_node(source_bytes, child, grandchildren))
        cursor = child.end_byte
    pieces.append(source_bytes[cursor:end_byte])
    return b"".join(pieces)


def _render_cpp_node(source_bytes: bytes, mutant: Mutant, grandchildren) -> bytes:
    orig_with_children = _render_region(source_bytes, mutant.start_byte, mutant.end_byte, grandchildren).decode("utf-8", "replace")
    if mutant.kind == "stmt_skip":
        return f"{{ if (::dai_mutation_schemata::activeMutant() != {mutant.id}) {{ {orig_with_children} }} }}".encode("utf-8")
    if mutant.kind.startswith("binop:"):
        _, op_start_s, op_end_s, new_op = mutant.kind.split(":", 3)
        op_start, op_end = int(op_start_s), int(op_end_s)
        left = source_bytes[mutant.start_byte:op_start].decode("utf-8", "replace")
        right = source_bytes[op_end:mutant.end_byte].decode("utf-8", "replace")
        mutated_expr = f"(({left}) {new_op} ({right}))"
        return f"(::dai_mutation_schemata::activeMutant() == {mutant.id} ? {mutated_expr} : ({orig_with_children}))".encode("utf-8")
    if mutant.kind.startswith("unary_not:"):
        _, arg_start_s, arg_end_s = mutant.kind.split(":", 2)
        arg = source_bytes[int(arg_start_s):int(arg_end_s)].decode("utf-8", "replace")
        return f"(::dai_mutation_schemata::activeMutant() == {mutant.id} ? static_cast<bool>({arg}) : ({orig_with_children}))".encode("utf-8")
    if mutant.kind.startswith("unary_neg:"):
        _, arg_start_s, arg_end_s = mutant.kind.split(":", 2)
        arg = source_bytes[int(arg_start_s):int(arg_end_s)].decode("utf-8", "replace")
        return f"(::dai_mutation_schemata::activeMutant() == {mutant.id} ? (+({arg})) : ({orig_with_children}))".encode("utf-8")
    if mutant.kind.startswith("literal:"):
        replaced = mutant.kind.split(":", 1)[1]
        return f"(::dai_mutation_schemata::activeMutant() == {mutant.id} ? ({replaced}) : ({orig_with_children}))".encode("utf-8")
    raise ValueError(f"Unknown mutant kind: {mutant.kind}")


def _build_containment_forest(mutants: list[Mutant]) -> tuple[list, list[Mutant]]:
    roots = []
    stack = []
    accepted = []
    for mutant in _dedupe_exact_spans(mutants):
        while stack and stack[-1][0].end_byte <= mutant.start_byte:
            stack.pop()
        if stack and mutant.end_byte > stack[-1][0].end_byte:
            continue
        entry = (mutant, [])
        if stack:
            stack[-1][1].append(entry)
        else:
            roots.append(entry)
        stack.append(entry)
        accepted.append(mutant)
    return roots, accepted


def apply_cpp_schemata(source_bytes, mutants):
    if not mutants:
        return source_bytes, []
    roots, selected = _build_containment_forest(mutants)
    insert_at = _helper_insertion_offset(source_bytes)
    pieces = []
    cursor = 0
    helper_inserted = False
    for mutant, grandchildren in roots:
        if not helper_inserted and insert_at <= mutant.start_byte:
            pieces.append(source_bytes[cursor:insert_at])
            pieces.append(SCHEMATA_HELPER.encode("utf-8"))
            cursor = insert_at
            helper_inserted = True
        pieces.append(source_bytes[cursor:mutant.start_byte])
        pieces.append(_render_cpp_node(source_bytes, mutant, grandchildren))
        cursor = mutant.end_byte
    if not helper_inserted:
        pieces.append(source_bytes[cursor:insert_at])
        pieces.append(SCHEMATA_HELPER.encode("utf-8"))
        cursor = insert_at
    pieces.append(source_bytes[cursor:])
    return b"".join(pieces), selected


def _py_compare_swap(op) -> tuple[str, str] | None:
    mapping = {
        ast.Lt: ("<", "<="),
        ast.LtE: ("<=", "<"),
        ast.Gt: (">", ">="),
        ast.GtE: (">=", ">"),
        ast.Eq: ("==", "!="),
        ast.NotEq: ("!=", "=="),
    }
    return mapping.get(type(op))


def _py_binop_swap(op) -> tuple[str, str] | None:
    mapping = {
        ast.Add: ("+", "-"),
        ast.Sub: ("-", "+"),
        ast.Mult: ("*", "/"),
        ast.Div: ("/", "*"),
    }
    return mapping.get(type(op))


def _line_byte_offsets(source_bytes: bytes) -> list[int]:
    offsets = [0]
    for match in LINE_BREAK_BYTES_RE.finditer(source_bytes):
        offsets.append(match.end())
    return offsets


def _ast_span_bytes(offsets: list[int], node) -> tuple[int, int]:
    start = offsets[node.lineno - 1] + node.col_offset
    end = offsets[node.end_lineno - 1] + node.end_col_offset
    return start, end


def _is_arid_py_call(call_node) -> bool:
    func = call_node.func
    name = ""
    if isinstance(func, ast.Name):
        name = func.id
    elif isinstance(func, ast.Attribute):
        name = func.attr
    return name in {"print", "debug", "info", "warning", "warn", "error", "critical", "log"}


def find_python_mutants(path, source_input, changed_lines, start_id=1):
    source_bytes = source_input.encode("utf-8") if isinstance(source_input, str) else source_input
    tree = ast.parse(source_bytes)
    offsets = _line_byte_offsets(source_bytes)
    mutants = []
    next_id = start_id
    for node in ast.walk(tree):
        lineno = getattr(node, "lineno", None)
        if lineno is None or lineno not in changed_lines:
            continue
        if not hasattr(node, "end_lineno") or node.end_lineno is None:
            continue
        start, end = _ast_span_bytes(offsets, node)
        segment = source_bytes[start:end].decode("utf-8", "replace")

        if isinstance(node, ast.Expr) and isinstance(node.value, ast.Call) and not _is_arid_py_call(node.value):
            mutants.append(Mutant(
                id=next_id,
                path=path,
                line=lineno,
                operator="remove_void_call",
                original=segment.strip(),
                mutated="pass",
                start_byte=start,
                end_byte=end,
                kind="py_replace:pass",
            ))
            next_id += 1
            continue

        if isinstance(node, ast.Compare) and len(node.ops) == 1 and len(node.comparators) == 1:
            swap = _py_compare_swap(node.ops[0])
            if swap is not None:
                old_op, new_op = swap
                left_s, left_e = _ast_span_bytes(offsets, node.left)
                right_s, right_e = _ast_span_bytes(offsets, node.comparators[0])
                left_txt = source_bytes[left_s:left_e].decode("utf-8", "replace")
                right_txt = source_bytes[right_s:right_e].decode("utf-8", "replace")
                mutated = f"(({left_txt}) {new_op} ({right_txt}))"
                mutants.append(Mutant(
                    id=next_id,
                    path=path,
                    line=lineno,
                    operator="relational",
                    original=old_op,
                    mutated=new_op,
                    start_byte=start,
                    end_byte=end,
                    kind=f"py_replace:{mutated}",
                ))
                next_id += 1
            continue

        if isinstance(node, ast.BoolOp) and len(node.values) == 2:
            old_op, new_op = ("and", "or") if isinstance(node.op, ast.And) else ("or", "and")
            v0_s, v0_e = _ast_span_bytes(offsets, node.values[0])
            v1_s, v1_e = _ast_span_bytes(offsets, node.values[1])
            v0_txt = source_bytes[v0_s:v0_e].decode("utf-8", "replace")
            v1_txt = source_bytes[v1_s:v1_e].decode("utf-8", "replace")
            mutated = f"(({v0_txt}) {new_op} ({v1_txt}))"
            mutants.append(Mutant(
                id=next_id,
                path=path,
                line=lineno,
                operator="logical",
                original=old_op,
                mutated=new_op,
                start_byte=start,
                end_byte=end,
                kind=f"py_replace:{mutated}",
            ))
            next_id += 1
            continue

        if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.Not):
            arg_s, arg_e = _ast_span_bytes(offsets, node.operand)
            arg_txt = source_bytes[arg_s:arg_e].decode("utf-8", "replace")
            mutated = f"bool({arg_txt})"
            mutants.append(Mutant(
                id=next_id,
                path=path,
                line=lineno,
                operator="logical",
                original=segment,
                mutated=mutated,
                start_byte=start,
                end_byte=end,
                kind=f"py_replace:{mutated}",
            ))
            next_id += 1
            continue

        if isinstance(node, ast.BinOp):
            swap = _py_binop_swap(node.op)
            if swap is not None:
                old_op, new_op = swap
                if old_op == "+" and (
                    (isinstance(node.left, ast.Constant) and isinstance(node.left.value, str))
                    or (isinstance(node.right, ast.Constant) and isinstance(node.right.value, str))
                ):
                    continue
                l_s, l_e = _ast_span_bytes(offsets, node.left)
                r_s, r_e = _ast_span_bytes(offsets, node.right)
                l_txt = source_bytes[l_s:l_e].decode("utf-8", "replace")
                r_txt = source_bytes[r_s:r_e].decode("utf-8", "replace")
                mutated = f"(({l_txt}) {new_op} ({r_txt}))"
                mutants.append(Mutant(
                    id=next_id,
                    path=path,
                    line=lineno,
                    operator="arithmetic",
                    original=old_op,
                    mutated=new_op,
                    start_byte=start,
                    end_byte=end,
                    kind=f"py_replace:{mutated}",
                ))
                next_id += 1
            continue

        if isinstance(node, ast.Constant) and isinstance(node.value, bool):
            flipped = "False" if node.value else "True"
            mutants.append(Mutant(
                id=next_id,
                path=path,
                line=lineno,
                operator="constant_return",
                original=str(node.value),
                mutated=flipped,
                start_byte=start,
                end_byte=end,
                kind=f"py_replace:{flipped}",
            ))
            next_id += 1
    return sorted(mutants, key=lambda m: (m.line, m.start_byte))


def apply_single_python_mutant(source_input, mutant):
    replacement = mutant.kind.split(":", 1)[1]
    if isinstance(source_input, bytes):
        return source_input[:mutant.start_byte] + replacement.encode("utf-8") + source_input[mutant.end_byte:]
    source_bytes = source_input.encode("utf-8")
    mutated = source_bytes[:mutant.start_byte] + replacement.encode("utf-8") + source_bytes[mutant.end_byte:]
    return mutated.decode("utf-8", "replace")


def _skip_cmake_comment(text: str, idx: int) -> int:
    length = len(text)
    bracket = CMAKE_BRACKET_OPEN_RE.match(text, idx + 1)
    if bracket is not None:
        closing = "]" + bracket.group(1) + "]"
        end = text.find(closing, bracket.end())
        return length if end == -1 else end + len(closing)
    nl = text.find("\n", idx)
    return length if nl == -1 else nl


def _tokenize_cmake(text: str) -> list[tuple[str, list[str]]]:
    cmds = []
    idx = 0
    length = len(text)
    while idx < length:
        ch = text[idx]
        if ch in " \t\r\n":
            idx += 1
            continue
        if ch == "#":
            idx = _skip_cmake_comment(text, idx)
            continue
        if ch.isalpha() or ch == "_":
            start = idx
            while idx < length and (text[idx].isalnum() or text[idx] == "_"):
                idx += 1
            name = text[start:idx].lower()
            while idx < length and text[idx] in " \t\r":
                idx += 1
            if idx >= length or text[idx] != "(":
                continue
            idx += 1
            args = []
            depth = 1
            while idx < length and depth > 0:
                c = text[idx]
                if c in " \t\r\n":
                    idx += 1
                elif c == "#":
                    idx = _skip_cmake_comment(text, idx)
                elif c == ")":
                    depth -= 1
                    idx += 1
                elif c == "(":
                    depth += 1
                    idx += 1
                elif c == '"':
                    idx += 1
                    buf = []
                    while idx < length and text[idx] != '"':
                        if text[idx] == "\\" and idx + 1 < length:
                            buf.append(text[idx + 1])
                            idx += 2
                        else:
                            buf.append(text[idx])
                            idx += 1
                    if idx < length and text[idx] == '"':
                        idx += 1
                    args.append("".join(buf))
                else:
                    tok_start = idx
                    while idx < length and text[idx] not in " \t\r\n()#\"":
                        idx += 1
                    args.append(text[tok_start:idx])
            cmds.append((name, args))
        else:
            idx += 1
    return cmds


def _sub_cmake_vars(value: str, variables: dict[str, list[str]]) -> str:
    return CMAKE_VAR_REF_RE.sub(
        lambda m: ";".join(variables[m.group(1)]) if m.group(1) in variables else m.group(0),
        value,
    )


def _normalize_repo_source(root: Path, raw_path: str, base_dir: Path | None = None) -> str:
    cleaned = raw_path.replace("\\", "/")
    candidate = Path(cleaned)
    if not candidate.is_absolute() and base_dir is not None:
        candidate = base_dir / candidate
    try:
        return candidate.resolve().relative_to(root.resolve()).as_posix()
    except ValueError:
        return PurePosixPath(cleaned).as_posix()


def _source_map_from_cmake_file_api(root: Path, build_dir: Path) -> dict[str, list[str]]:
    reply_dir = build_dir / ".cmake" / "api" / "v1" / "reply"
    if not reply_dir.is_dir():
        return {}
    mapping = {}
    for target_file in sorted(reply_dir.glob("target-*.json")):
        try:
            payload = json.loads(target_file.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        if payload.get("type") != "EXECUTABLE":
            continue
        target_name = payload.get("name")
        if not target_name:
            continue
        for src in payload.get("sources", []):
            raw = src.get("path")
            if not raw:
                continue
            rel = _normalize_repo_source(root, raw, root)
            mapping.setdefault(rel, [])
            if target_name not in mapping[rel]:
                mapping[rel].append(target_name)
    return mapping


def _source_map_from_build_ninja(root: Path, build_dir: Path) -> dict[str, list[str]]:
    ninja_file = build_dir / "build.ninja"
    if not ninja_file.is_file():
        return {}
    mapping = {}
    rule_re = re.compile(r"^build\s+tests/CMakeFiles/([^\s/]+)\.dir/[^:]+:\s*CXX_COMPILER__[^\s]+\s+([^\s|$]+)", re.MULTILINE)
    text = ninja_file.read_text(encoding="utf-8", errors="replace")
    for match in rule_re.finditer(text):
        target_name = match.group(1)
        raw_src = match.group(2).replace("$ ", " ").replace("$:", ":")
        rel = _normalize_repo_source(root, raw_src, build_dir)
        mapping.setdefault(rel, [])
        if target_name not in mapping[rel]:
            mapping[rel].append(target_name)
    return mapping


def _expand_cmake_block(commands: list[tuple[str, list[str]]], variables: dict[str, list[str]], tests_dir: Path) -> list[tuple[str, list[str]]]:
    expanded = []
    idx = 0
    while idx < len(commands):
        name, args = commands[idx]
        if name in ("function", "macro"):
            end_name = "endfunction" if name == "function" else "endmacro"
            depth = 1
            idx += 1
            while idx < len(commands) and depth > 0:
                if commands[idx][0] == name:
                    depth += 1
                elif commands[idx][0] == end_name:
                    depth -= 1
                idx += 1
            continue
        if name == "set" and args:
            var_name = args[0]
            vals = []
            for raw in args[1:]:
                sub = _sub_cmake_vars(raw, variables)
                vals.extend(piece for piece in sub.split(";") if piece)
            variables[var_name] = vals
            idx += 1
            continue
        if name == "file" and len(args) >= 3 and args[0].upper() in ("GLOB", "GLOB_RECURSE"):
            recursive = args[0].upper() == "GLOB_RECURSE"
            var_name = args[1]
            patterns = [a for a in args[2:] if a not in ("CONFIGURE_DEPENDS", "LIST_DIRECTORIES", "true", "false")]
            matched = []
            for pattern in patterns:
                sub = _sub_cmake_vars(pattern, variables)
                pat_path = Path(sub) if Path(sub).is_absolute() else (tests_dir / sub)
                matched.extend(sorted(Path(p).as_posix() for p in glob.glob(str(pat_path), recursive=recursive)))
            variables[var_name] = matched
            idx += 1
            continue
        if name == "get_filename_component" and len(args) >= 3:
            var_name = args[0]
            raw_path = _sub_cmake_vars(args[1], variables)
            mode = args[2].upper()
            if mode == "NAME_WE":
                variables[var_name] = [Path(raw_path).stem]
            elif mode == "NAME":
                variables[var_name] = [Path(raw_path).name]
            idx += 1
            continue
        if name == "foreach" and args:
            depth = 1
            body = []
            cursor = idx + 1
            while cursor < len(commands) and depth > 0:
                if commands[cursor][0] == "foreach":
                    depth += 1
                    body.append(commands[cursor])
                elif commands[cursor][0] == "endforeach":
                    depth -= 1
                    if depth > 0:
                        body.append(commands[cursor])
                else:
                    body.append(commands[cursor])
                cursor += 1
            loop_var = args[0]
            items = []
            if len(args) >= 3 and args[1] == "IN" and args[2] == "LISTS":
                for list_var in args[3:]:
                    items.extend(variables.get(list_var, []))
            elif len(args) >= 3 and args[1] == "IN" and args[2] == "ITEMS":
                items = [_sub_cmake_vars(a, variables) for a in args[3:]]
            else:
                for raw in args[1:]:
                    sub = _sub_cmake_vars(raw, variables)
                    items.extend(piece for piece in sub.split(";") if piece)
            prev = variables.get(loop_var)
            for item in items:
                variables[loop_var] = [item]
                expanded.extend(_expand_cmake_block(body, variables, tests_dir))
            if prev is None:
                variables.pop(loop_var, None)
            else:
                variables[loop_var] = prev
            idx = cursor
            continue
        expanded.append((name, [_sub_cmake_vars(a, variables) for a in args]))
        idx += 1
    return expanded


def _source_map_from_tests_cmake(root: Path) -> dict[str, list[str]]:
    root = Path(root).resolve()
    tests_dir = root / "tests"
    cmake_path = tests_dir / "CMakeLists.txt"
    if not cmake_path.is_file():
        return {}
    variables = {
        "CMAKE_CURRENT_SOURCE_DIR": [tests_dir.as_posix()],
        "CMAKE_CURRENT_LIST_DIR": [tests_dir.as_posix()],
        "CMAKE_SOURCE_DIR": [root.as_posix()],
    }
    raw_commands = _tokenize_cmake(cmake_path.read_text(encoding="utf-8", errors="replace"))
    mapping = {}
    for name, args in _expand_cmake_block(raw_commands, variables, tests_dir):
        if name not in ("dai_add_test", "add_executable", "target_sources") or len(args) < 2:
            continue
        target_name = args[0]
        for token in args[1:]:
            if not any(token.endswith(sfx) for sfx in CPP_SUFFIXES):
                continue
            rel = _normalize_repo_source(root, token, tests_dir)
            mapping.setdefault(rel, [])
            if target_name not in mapping[rel]:
                mapping[rel].append(target_name)
    return mapping


def discover_cmake_targets_detailed(root, changed_test_paths, build_dir=None):
    root = Path(root).resolve()
    cpp_tests = sorted(
        PurePosixPath(p).as_posix()
        for p in changed_test_paths
        if PurePosixPath(p).as_posix().startswith("tests/") and PurePosixPath(p).suffix.lower() in CPP_SUFFIXES
    )
    if not cpp_tests:
        return [], []
    source_map = {}
    if build_dir is not None:
        source_map = _source_map_from_cmake_file_api(root, Path(build_dir))
        if not source_map:
            source_map = _source_map_from_build_ninja(root, Path(build_dir))
    if not source_map:
        source_map = _source_map_from_tests_cmake(root)
    else:
        fallback_map = _source_map_from_tests_cmake(root)
        for src, tgts in fallback_map.items():
            source_map.setdefault(src, tgts)

    targets = []
    unmapped = []
    for test_path in cpp_tests:
        found = source_map.get(test_path, [])
        if not found:
            unmapped.append(test_path)
            continue
        for target_name in found:
            if target_name not in targets:
                targets.append(target_name)
    return targets, unmapped


def discover_cmake_targets(root, changed_test_paths, build_dir=None):
    targets, _ = discover_cmake_targets_detailed(root, changed_test_paths, build_dir=build_dir)
    return targets


def discover_python_test_commands(root, changed_paths, python_bin):
    commands = []
    ci_tests = sorted(p for p in changed_paths if p.startswith("ci/tests/test_") and p.endswith(".py") and (root / p).is_file())
    if not ci_tests:
        for path in changed_paths:
            if path.startswith("ci/") and path.endswith(".py") and not path.startswith("ci/tests/"):
                stem = PurePosixPath(path).stem
                candidate_stem = stem[len("check_"):] if stem.startswith("check_") else stem
                candidate = f"ci/tests/test_{candidate_stem}.py"
                if (root / candidate).is_file() and candidate not in ci_tests:
                    ci_tests.append(candidate)
    for test_file in ci_tests:
        name = PurePosixPath(test_file).name
        commands.append([python_bin, "-m", "unittest", "discover", "-s", "ci/tests", "-p", name, "-f"])

    py_tests = sorted(p for p in changed_paths if p.startswith("bindings/python/tests/") and p.endswith(".py") and (root / p).is_file())
    if py_tests:
        commands.append([python_bin, "-m", "pytest", "-x", *py_tests])
    return commands


def _ctest_registered_names(build_dir: Path) -> set[str]:
    names = set()
    add_test_re = re.compile(r"""add_test\s*\(\s*(?:\[=\[([^\]]+)\]=\]|"([^"]+)"|([^\s)]+))""")
    subdirs_re = re.compile(r"""subdirs\s*\(\s*"?([^"\s)]+)"?\s*\)""")
    queue = [build_dir / "CTestTestfile.cmake", build_dir / "tests" / "CTestTestfile.cmake"]
    seen = set()
    while queue:
        candidate = queue.pop(0)
        if candidate in seen or not candidate.is_file():
            continue
        seen.add(candidate)
        text = candidate.read_text(encoding="utf-8", errors="replace")
        for match in add_test_re.finditer(text):
            name = match.group(1) or match.group(2) or match.group(3)
            if name and name != "NAME":
                names.add(name)
        for match in subdirs_re.finditer(text):
            queue.append(candidate.parent / match.group(1) / "CTestTestfile.cmake")
    return names


def build_cpp_commands(build_dir, targets, explicit_test_cmds):
    commands = [shlex.split(cmd) for cmd in explicit_test_cmds]
    if build_dir is None:
        return commands
    build_path = Path(build_dir)
    ctest_names = _ctest_registered_names(build_path)
    for target in targets:
        if target in ctest_names:
            commands.append(["ctest", "--test-dir", str(build_path), "-R", f"^{re.escape(target)}$", "--output-on-failure", "--no-tests=error"])
            continue
        direct_bin = build_path / "tests" / target
        if direct_bin.is_file() and os.access(direct_bin, os.X_OK):
            commands.append([str(direct_bin)])
        else:
            commands.append(["ctest", "--test-dir", str(build_path), "-R", f"^{re.escape(target)}$", "--output-on-failure", "--no-tests=error"])
    return commands


def _terminate_process_tree(proc) -> None:
    if os.name == "nt":
        subprocess.run(["taskkill", "/F", "/T", "/PID", str(proc.pid)], capture_output=True, check=False)
        return
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except ProcessLookupError:
        return
    try:
        proc.wait(timeout=0.5)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            return


def _is_ctest_skipped_output(cmd: list[str], output: str) -> bool:
    if not cmd or Path(cmd[0]).name not in ("ctest", "ctest.exe"):
        return False
    return "***Skipped" in output or "The following tests did not run:" in output


def run_command_list(commands, cwd, env_extra=None, timeout_s=None):
    start = time.monotonic()
    with tempfile.TemporaryDirectory(prefix="dai-mut-env-") as isolated_dir:
        tmp_dir = Path(isolated_dir) / "tmp"
        pycache_dir = Path(isolated_dir) / "pycache"
        tmp_dir.mkdir()
        pycache_dir.mkdir()
        env = os.environ.copy()
        env["PYTHONDONTWRITEBYTECODE"] = "1"
        env["PYTHONPYCACHEPREFIX"] = str(pycache_dir)
        env["TMPDIR"] = str(tmp_dir)
        env["TMP"] = str(tmp_dir)
        env["TEMP"] = str(tmp_dir)
        if env_extra:
            env.update(env_extra)

        popen_kwargs = {}
        if os.name == "nt":
            popen_kwargs["creationflags"] = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
        else:
            popen_kwargs["start_new_session"] = True

        for cmd in commands:
            proc = subprocess.Popen(
                cmd,
                cwd=str(cwd),
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                encoding="utf-8",
                errors="replace",
                **popen_kwargs,
            )
            try:
                stdout, stderr = proc.communicate(timeout=timeout_s)
            except subprocess.TimeoutExpired:
                _terminate_process_tree(proc)
                try:
                    proc.communicate(timeout=2.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.communicate()
                return "timeout", time.monotonic() - start, " ".join(cmd), ""
            output = ((stdout or "") + "\n" + (stderr or "")).strip()
            if proc.returncode != 0:
                return "failed", time.monotonic() - start, " ".join(cmd), output
            if _is_ctest_skipped_output(cmd, output):
                return "skipped", time.monotonic() - start, " ".join(cmd), output
    return "passed", time.monotonic() - start, "", ""


def rebuild_targets(root, build_dir, targets, jobs, build_cmd=None, require_build=False):
    if build_cmd:
        cmd = shlex.split(build_cmd)
    elif build_dir and targets:
        cmd = ["cmake", "--build", str(build_dir), "--target", *targets, "--parallel", str(jobs)]
    elif build_dir and require_build:
        cmd = ["cmake", "--build", str(build_dir), "--parallel", str(jobs)]
    elif require_build:
        return False, 0.0, "no C++ build directory or --build-cmd provided"
    else:
        return True, 0.0, ""
    start = time.monotonic()
    proc = subprocess.run(cmd, cwd=str(root), capture_output=True, encoding="utf-8", errors="replace", check=False)
    elapsed = time.monotonic() - start
    output = ((proc.stdout or "") + "\n" + (proc.stderr or "")).strip()
    return proc.returncode == 0, elapsed, output


def _python_module_names_for_path(rel_path: str) -> set[str]:
    posix = PurePosixPath(rel_path)
    if posix.suffix.lower() != ".py":
        return set()
    names = {posix.stem}
    no_suffix = posix.with_suffix("")
    dotted = ".".join(no_suffix.parts)
    if dotted:
        names.add(dotted)
    if len(no_suffix.parts) > 1:
        names.add(".".join(no_suffix.parts[1:]))
    return names


def run_layer1_counterfactual(root, base_rev, prod_paths, test_commands, build_dir, targets, jobs, build_cmd=None, timeout_s=120.0):
    if not prod_paths:
        return Layer1Result("skipped", "No production files changed in diff")
    if not test_commands:
        return Layer1Result("skipped", "No test commands discovered or provided")

    needs_cpp_build = any(classify_path(p) == "cpp" for p in prod_paths)
    if needs_cpp_build and not build_cmd and not build_dir:
        return Layer1Result("skipped", "C++ production files changed without --build-dir or --build-cmd")

    backups = {}
    absent_at_head = []
    added_module_names = set()
    start = time.monotonic()
    with _guard_sigterm():
        try:
            for rel in prod_paths:
                abs_path = root / rel
                if abs_path.is_file():
                    backups[rel] = (abs_path.read_bytes(), abs_path.stat().st_mode)
                else:
                    absent_at_head.append(rel)
                base_bytes = git_show_bytes(root, base_rev, rel)
                if base_bytes is None:
                    added_module_names.update(_python_module_names_for_path(rel))
                    if abs_path.is_file():
                        abs_path.unlink()
                else:
                    abs_path.parent.mkdir(parents=True, exist_ok=True)
                    abs_path.write_bytes(base_bytes)

            ok, _, build_output = rebuild_targets(root, build_dir, targets, jobs, build_cmd, require_build=needs_cpp_build)
            if not ok:
                return Layer1Result(
                    status="not_applicable",
                    reason="PR tests do not compile against base production code (new API or signature change)",
                    duration_s=time.monotonic() - start,
                    failed_command=build_output.splitlines()[-1] if build_output else "",
                )

            status, _, failed_cmd, failed_output = run_command_list(test_commands, root, timeout_s=timeout_s)
            elapsed = time.monotonic() - start
            if status == "skipped":
                return Layer1Result(
                    status="skipped",
                    reason="Selected tests were skipped against base production code (not measured)",
                    duration_s=elapsed,
                    failed_command=failed_cmd,
                )
            if status == "failed" and any(f"No module named '{mod}'" in failed_output for mod in added_module_names):
                return Layer1Result(
                    status="not_applicable",
                    reason="PR adds a Python module not present in base production code",
                    duration_s=elapsed,
                    failed_command=failed_cmd,
                )
            if status in ("failed", "timeout"):
                return Layer1Result(
                    status="passed",
                    reason="PR tests failed against base production code (change verified)",
                    duration_s=elapsed,
                    failed_command=failed_cmd,
                )
            return Layer1Result(
                status="failed",
                reason="All PR tests still passed against base production code (behavior change unverified)",
                duration_s=elapsed,
            )
        finally:
            for rel in absent_at_head:
                abs_path = root / rel
                if abs_path.is_file():
                    abs_path.unlink()
            for rel, (content, mode) in backups.items():
                abs_path = root / rel
                abs_path.parent.mkdir(parents=True, exist_ok=True)
                abs_path.write_bytes(content)
                os.chmod(abs_path, mode)
            rebuild_targets(root, build_dir, targets, jobs, build_cmd, require_build=needs_cpp_build)


def _parse_compiler_error_lines(build_output: str, candidate_paths: list[str], helper_line_shifts: dict[str, tuple[int, int]] | int) -> set[tuple[str, int]]:
    bad_locations = set()
    matches = []
    for regex in (GCC_CLANG_ERR_RE, MSVC_ERR_RE):
        for match in regex.finditer(build_output):
            matches.append((match.group(1), int(match.group(2))))

    for raw_path, err_line in matches:
        posix = PurePosixPath(raw_path.strip().replace("\\", "/")).as_posix()
        for rel in candidate_paths:
            if posix == rel or posix.endswith("/" + rel):
                if isinstance(helper_line_shifts, int):
                    orig_line = max(1, err_line - helper_line_shifts)
                else:
                    insert_line, shift = helper_line_shifts.get(rel, (0, 0))
                    orig_line = max(1, err_line - shift) if err_line > insert_line else err_line
                bad_locations.add((rel, orig_line))
    return bad_locations


def run_layer2_cpp(root, cpp_diff, test_commands, build_dir, targets, jobs, build_cmd, baseline_s, min_timeout, next_id=1):
    if not cpp_diff or not test_commands:
        return [], 0.0, next_id
    if not build_cmd and not build_dir:
        return [], 0.0, next_id

    per_file_found = {}
    file_originals = {}
    helper_shifts = {}
    helper_lines = SCHEMATA_HELPER.count("\n")
    cursor_id = next_id
    for rel, lines in sorted(cpp_diff.items()):
        abs_path = root / rel
        if not abs_path.is_file():
            continue
        raw = abs_path.read_bytes()
        found = find_cpp_mutants(rel, raw, lines, start_id=cursor_id)
        if not found:
            continue
        insert_at = _helper_insertion_offset(raw)
        insert_line = raw[:insert_at].count(b"\n") + 1
        file_originals[rel] = (raw, abs_path.stat().st_mode)
        per_file_found[rel] = found
        helper_shifts[rel] = (insert_line, helper_lines)
        cursor_id = max(m.id for m in found) + 1

    if not per_file_found:
        return [], 0.0, cursor_id

    def compile_set(excluded_ids: set[int]) -> tuple[bool, list[Mutant], float, str]:
        active = []
        schemata = {}
        for rel, found in per_file_found.items():
            kept = [m for m in found if m.id not in excluded_ids]
            if not kept:
                continue
            rewritten, selected = apply_cpp_schemata(file_originals[rel][0], kept)
            if selected:
                schemata[rel] = rewritten
                active.extend(selected)
        if not active:
            return False, [], 0.0, ""
        with _guard_sigterm():
            try:
                for rel, content in schemata.items():
                    (root / rel).write_bytes(content)
                ok, dur, out = rebuild_targets(root, build_dir, targets, jobs, build_cmd, require_build=True)
                return ok, active, dur, out
            finally:
                for rel, (content, mode) in file_originals.items():
                    (root / rel).write_bytes(content)
                    os.chmod(root / rel, mode)

    compile_s = 0.0
    excluded_ids = set()
    excluded_outcomes = []
    ok, active_mutants, dur, build_output = compile_set(excluded_ids)
    compile_s += dur

    while not ok:
        bad_locs = _parse_compiler_error_lines(build_output, list(per_file_found.keys()), helper_shifts)
        new_bad = [m for m in active_mutants if (m.path, m.line) in bad_locs and m.id not in excluded_ids]
        if not new_bad:
            break
        for bad_m in new_bad:
            excluded_ids.add(bad_m.id)
            excluded_outcomes.append(MutantOutcome(bad_m, "compile_error", 0.0, "excluded after schemata compile error"))
        remaining = [m for found in per_file_found.values() for m in found if m.id not in excluded_ids]
        if not remaining:
            active_mutants = []
            break
        ok, active_mutants, dur_retry, build_output = compile_set(excluded_ids)
        compile_s += dur_retry

    if not ok:
        rebuild_targets(root, build_dir, targets, jobs, build_cmd, require_build=True)
        outcomes = list(excluded_outcomes)
        for found in per_file_found.values():
            for mutant in found:
                if mutant.id not in excluded_ids:
                    outcomes.append(MutantOutcome(mutant, "compile_error", 0.0, build_output[-240:]))
        outcomes.sort(key=lambda item: item.mutant.id)
        return outcomes, compile_s, cursor_id

    timeout_s = max(min_timeout, 3.0 * baseline_s)
    outcomes = list(excluded_outcomes)

    def evaluate(mutant: Mutant) -> MutantOutcome:
        status, eval_dur, failed_cmd, _ = run_command_list(
            test_commands,
            root,
            env_extra={"DAI_MUTANT_ID": str(mutant.id)},
            timeout_s=timeout_s,
        )
        if status == "timeout":
            return MutantOutcome(mutant, "timeout", eval_dur, failed_cmd)
        if status == "failed":
            return MutantOutcome(mutant, "killed", eval_dur, failed_cmd)
        if status == "skipped":
            return MutantOutcome(mutant, "skipped", eval_dur, failed_cmd)
        return MutantOutcome(mutant, "survived", eval_dur)

    with ThreadPoolExecutor(max_workers=max(1, jobs)) as pool:
        futures = [pool.submit(evaluate, mutant) for mutant in active_mutants]
        outcomes.extend(fut.result() for fut in as_completed(futures))

    rebuild_targets(root, build_dir, targets, jobs, build_cmd, require_build=True)
    outcomes.sort(key=lambda item: item.mutant.id)
    return outcomes, compile_s, cursor_id


def run_layer2_python(root, py_diff, test_commands, baseline_s, min_timeout, next_id=1):
    if not py_diff or not test_commands:
        return [], next_id
    outcomes = []
    cursor_id = next_id
    timeout_s = max(min_timeout, 3.0 * baseline_s)
    for rel, lines in sorted(py_diff.items()):
        abs_path = root / rel
        if not abs_path.is_file():
            continue
        original_bytes = abs_path.read_bytes()
        original_mode = abs_path.stat().st_mode
        mutants = find_python_mutants(rel, original_bytes, lines, start_id=cursor_id)
        if not mutants:
            continue
        cursor_id = max(m.id for m in mutants) + 1
        with _guard_sigterm():
            try:
                for mutant in mutants:
                    mutated_bytes = apply_single_python_mutant(original_bytes, mutant)
                    try:
                        compile(mutated_bytes, rel, "exec")
                    except SyntaxError as exc:
                        outcomes.append(MutantOutcome(mutant, "compile_error", 0.0, str(exc)))
                        continue
                    abs_path.write_bytes(mutated_bytes)
                    status, dur, failed_cmd, _ = run_command_list(test_commands, root, timeout_s=timeout_s)
                    if status == "timeout":
                        outcomes.append(MutantOutcome(mutant, "timeout", dur, failed_cmd))
                    elif status == "failed":
                        outcomes.append(MutantOutcome(mutant, "killed", dur, failed_cmd))
                    elif status == "skipped":
                        outcomes.append(MutantOutcome(mutant, "skipped", dur, failed_cmd))
                    else:
                        outcomes.append(MutantOutcome(mutant, "survived", dur))
            finally:
                abs_path.write_bytes(original_bytes)
                os.chmod(abs_path, original_mode)
    return outcomes, cursor_id


def run_layer2_rust(root, base_rev, head_rev, rust_diff, jobs, next_id=1):
    if not rust_diff:
        return [], [], next_id
    manifest = root / "rust" / "imgproc" / "Cargo.toml"
    if not manifest.is_file():
        return [], ["Rust diff found but rust/imgproc/Cargo.toml is missing"], next_id
    if shutil.which("cargo-mutants") is None:
        return [], ["cargo-mutants not installed; skipped Rust diff mutation testing"], next_id

    args = ["diff", "--no-color", "--no-ext-diff", base_rev]
    if head_rev:
        args.append(head_rev)
    args.extend(["--", "rust/"])
    diff_text = git(root, *args)
    with tempfile.TemporaryDirectory(prefix="dai-rust-mutants-") as tmp_dir:
        tmp = Path(tmp_dir)
        diff_file = tmp / "pr.diff"
        diff_file.write_text(diff_text, encoding="utf-8")
        out_dir = tmp / "out"
        subprocess.run(
            [
                "cargo",
                "mutants",
                "--manifest-path",
                str(manifest),
                "--in-diff",
                str(diff_file),
                "--jobs",
                str(max(1, jobs)),
                "--output",
                str(out_dir),
                "--no-times",
            ],
            cwd=str(root),
            capture_output=True,
            encoding="utf-8",
            errors="replace",
            check=False,
        )
        outcomes_file = out_dir / "mutants.out" / "outcomes.json"
        if not outcomes_file.is_file():
            return [], ["cargo-mutants did not produce outcomes.json"], next_id
        raw_outcomes = json.loads(outcomes_file.read_text(encoding="utf-8"))
        outcomes = []
        cursor_id = next_id
        for entry in raw_outcomes.get("outcomes", []):
            scenario = entry.get("scenario", {})
            mutant_info = scenario.get("Mutant")
            if not isinstance(mutant_info, dict):
                continue
            summary = entry.get("summary", "")
            status_map = {
                "CaughtMutant": "killed",
                "MissedMutant": "survived",
                "Timeout": "timeout",
                "Unviable": "compile_error",
            }
            mapped = status_map.get(summary)
            if mapped is None:
                continue
            rel_file = f"rust/imgproc/{mutant_info.get('file', '')}"
            line = int((mutant_info.get("span") or {}).get("start", {}).get("line", 1))
            mutant = Mutant(
                id=cursor_id,
                path=rel_file,
                line=line,
                operator="rust_mutant",
                original=(mutant_info.get("function") or {}).get("function_name", ""),
                mutated=str(mutant_info.get("replacement", "")),
                kind="rust",
            )
            outcomes.append(MutantOutcome(mutant, mapped))
            cursor_id += 1
        return outcomes, [], cursor_id


def cap_survivors(survivors, max_per_line=1, max_total=7):
    selected = []
    per_line = {}
    for item in sorted(survivors, key=lambda s: (s.mutant.path, s.mutant.line, s.mutant.id)):
        key = (item.mutant.path, item.mutant.line)
        if per_line.get(key, 0) >= max_per_line:
            continue
        per_line[key] = per_line.get(key, 0) + 1
        selected.append(item)
        if len(selected) >= max_total:
            break
    return selected


def format_text_report(report, max_per_line, max_total):
    lines = [f"Mutation report ({report.base}..{report.head}):"]
    if report.layer1 is not None:
        lines.append(f"  Layer 1 (counterfactual): {report.layer1.status.upper()} ({report.layer1.duration_s:.2f}s) - {report.layer1.reason}")
    evaluated = report.evaluated_outcomes()
    killed = report.killed_count()
    survived = report.survived()
    compile_errors = [o for o in report.outcomes if o.status == "compile_error"]
    score = report.score_pct()
    score_text = f"{score:.1f}%" if score is not None else "n/a"
    lines.append(
        f"  Layer 2 (diff mutants): {killed}/{len(evaluated)} killed ({score_text}), "
        f"{len(survived)} survived, {len(compile_errors)} unviable "
        f"[baseline {report.baseline_s:.2f}s, schemata compile {report.compile_s:.2f}s]"
    )
    if report.uncovered_lines:
        uncovered_count = sum(len(v) for v in report.uncovered_lines.values())
        lines.append(f"  Uncovered diff lines (skipped from mutation): {uncovered_count}")
        for path, line_nos in sorted(report.uncovered_lines.items()):
            lines.append(f"    {path}: lines {', '.join(str(n) for n in line_nos[:12])}")
    capped = cap_survivors(survived, max_per_line=max_per_line, max_total=max_total)
    if capped:
        lines.append(f"  Surviving mutants (showing {len(capped)} of {len(survived)}, cap {max_per_line}/line, {max_total}/PR):")
        for item in capped:
            m = item.mutant
            lines.append(f"    {m.path}:{m.line} [{m.operator}] {m.original!r} -> {m.mutated!r}")
    lines.extend(f"  Note: {note}" for note in report.skipped_notes)
    return "\n".join(lines)


def format_github_annotations(report, max_per_line, max_total):
    lines = []
    if report.layer1 is not None and report.layer1.status == "failed":
        lines.append(f"::warning title=Layer 1 counterfactual check failed::{report.layer1.reason}")
    for item in cap_survivors(report.survived(), max_per_line=max_per_line, max_total=max_total):
        m = item.mutant
        lines.append(
            f"::warning file={m.path},line={m.line},title=Surviving mutant ({m.operator})::"
            f"Tests still passed when mutating {m.original!r} -> {m.mutated!r}"
        )
    return "\n".join(lines)


def format_json_report(report, max_per_line, max_total):
    capped = cap_survivors(report.survived(), max_per_line=max_per_line, max_total=max_total)
    score = report.score_pct()
    payload = {
        "base": report.base,
        "head": report.head,
        "baseline_s": round(report.baseline_s, 3),
        "compile_s": round(report.compile_s, 3),
        "layer1": asdict(report.layer1) if report.layer1 is not None else None,
        "summary": {
            "total": len(report.outcomes),
            "evaluated": len(report.evaluated_outcomes()),
            "killed": report.killed_count(),
            "survived": len(report.survived()),
            "score_pct": round(score, 2) if score is not None else None,
        },
        "uncovered_lines": report.uncovered_lines,
        "reported_survivors": [asdict(item.mutant) for item in capped],
        "notes": report.skipped_notes,
    }
    return json.dumps(payload, indent=2)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="Two-layer PR-diff mutation testing for depthai-core.")
    parser.add_argument("--root", type=Path, default=ROOT, help="Repository root directory.")
    parser.add_argument("--base", default="origin/develop", help="Base git ref for diffing.")
    parser.add_argument("--layer", choices=("both", "1", "2"), default="both", help="Which mutation layer(s) to execute.")
    parser.add_argument("--build-dir", type=Path, default=None, help="CMake build directory for C++ rebuilds and test binaries.")
    parser.add_argument("--build-cmd", default=None, help="Optional custom build command overriding cmake --build.")
    parser.add_argument("--target", action="append", default=[], help="Explicit CMake target(s) to build and run.")
    parser.add_argument("--test-cmd", action="append", default=[], help="Explicit test command(s) to run.")
    parser.add_argument("--python", default=sys.executable, help="Python executable for Python test commands.")
    parser.add_argument("--coverage-json", type=Path, default=None, help="Optional gcov/llvm-cov JSON to skip uncovered diff lines.")
    parser.add_argument("--jobs", type=int, default=min(4, os.cpu_count() or 2), help="Parallel workers for build and mutant runs.")
    parser.add_argument("--min-timeout", type=float, default=5.0, help="Minimum per-mutant timeout in seconds.")
    parser.add_argument("--max-per-line", type=int, default=1, help="Cap reported surviving mutants per source line.")
    parser.add_argument("--max-total", type=int, default=7, help="Cap reported surviving mutants per PR.")
    parser.add_argument("--min-score", type=float, default=80.0, help="Minimum Layer 2 kill rate when --enforce is set.")
    parser.add_argument("--enforce", action="store_true", help="Exit 1 if Layer 1 fails or Layer 2 falls below --min-score.")
    parser.add_argument("--format", choices=("text", "json", "github"), default="text", help="Output format.")
    return parser.parse_args(argv)


def _partition_diff(added_lines, touched_paths):
    cpp_diff, py_diff, rust_diff = {}, {}, {}
    for path, lines in added_lines.items():
        kind = classify_path(path)
        if kind == "cpp":
            cpp_diff[path] = lines
        elif kind == "python":
            py_diff[path] = lines
        elif kind == "rust":
            rust_diff[path] = lines

    prod_paths = []
    test_paths = []
    for path in sorted(touched_paths):
        kind = classify_path(path)
        if kind in ("cpp", "python", "rust"):
            prod_paths.append(path)
        elif kind == "test":
            test_paths.append(path)
    return cpp_diff, py_diff, rust_diff, prod_paths, test_paths


def _emit(report: Report, args) -> None:
    if args.format == "json":
        print(format_json_report(report, args.max_per_line, args.max_total))
    elif args.format == "github":
        output = format_github_annotations(report, args.max_per_line, args.max_total)
        if output:
            print(output)
    else:
        print(format_text_report(report, args.max_per_line, args.max_total))


def main(argv=None):
    args = parse_args(argv)
    root = args.root.resolve()
    build_dir = args.build_dir.resolve() if args.build_dir else None
    try:
        merge_base, added_lines, touched_paths = get_diff_info(root, args.base)
    except subprocess.CalledProcessError as exc:
        print(f"error: could not compute git diff against {args.base}: {exc}", file=sys.stderr)
        return 2

    coverage_map = load_coverage_map(args.coverage_json, root) if args.coverage_json else None
    raw_cpp_diff, raw_py_diff, rust_diff, prod_paths, test_paths = _partition_diff(added_lines, touched_paths)
    cpp_diff, cpp_uncovered = filter_covered_lines(raw_cpp_diff, coverage_map)
    py_diff, py_uncovered = filter_covered_lines(raw_py_diff, coverage_map)
    uncovered = {**cpp_uncovered, **py_uncovered}

    report = Report(base=merge_base[:12], head="WORKTREE", uncovered_lines=uncovered)
    if not prod_paths:
        report.skipped_notes.append("No production code changed in diff.")
        _emit(report, args)
        return 0

    if args.target:
        targets, unmapped_tests = list(args.target), []
    else:
        targets, unmapped_tests = discover_cmake_targets_detailed(root, test_paths, build_dir=build_dir)
    if unmapped_tests:
        report.skipped_notes.append(f"Unmapped changed C++ test source(s): {', '.join(unmapped_tests)}")

    has_cpp_prod = any(classify_path(p) == "cpp" for p in prod_paths)
    can_build_cpp = bool(args.build_cmd or build_dir)
    if has_cpp_prod and can_build_cpp:
        ok, _, build_output = rebuild_targets(root, build_dir, targets, args.jobs, args.build_cmd, require_build=True)
        if not ok:
            print(f"error: head C++ build failed:\n{build_output}", file=sys.stderr)
            return 1
    elif has_cpp_prod:
        report.skipped_notes.append("C++ production diff detected without --build-dir or --build-cmd; C++ checks not measured.")

    explicit_commands = [shlex.split(cmd) for cmd in args.test_cmd]
    cpp_commands = build_cpp_commands(build_dir, targets, [])
    py_commands = discover_python_test_commands(root, list(touched_paths), args.python)
    all_commands = explicit_commands + cpp_commands + py_commands
    effective_cpp_commands = explicit_commands + cpp_commands
    effective_py_commands = explicit_commands + py_commands

    if all_commands:
        base_status, base_dur, failed_cmd, output = run_command_list(all_commands, root)
        report.baseline_s = base_dur
        if base_status == "skipped":
            report.skipped_notes.append(f"Baseline test was skipped (not measured): {failed_cmd}")
            _emit(report, args)
            return 0
        if base_status != "passed":
            print(f"error: baseline test failed ({failed_cmd}):\n{output}", file=sys.stderr)
            return 1
    else:
        report.skipped_notes.append("No host test commands discovered; pass --build-dir/--target or --test-cmd.")

    if args.layer in ("both", "1"):
        report.layer1 = run_layer1_counterfactual(
            root=root,
            base_rev=merge_base,
            prod_paths=prod_paths,
            test_commands=all_commands,
            build_dir=build_dir,
            targets=targets,
            jobs=args.jobs,
            build_cmd=args.build_cmd,
            timeout_s=max(30.0, 4.0 * report.baseline_s),
        )

    if args.layer in ("both", "2"):
        next_id = 1
        if cpp_diff and effective_cpp_commands and can_build_cpp:
            cpp_outcomes, compile_s, next_id = run_layer2_cpp(
                root=root,
                cpp_diff=cpp_diff,
                test_commands=effective_cpp_commands,
                build_dir=build_dir,
                targets=targets,
                jobs=args.jobs,
                build_cmd=args.build_cmd,
                baseline_s=report.baseline_s,
                min_timeout=args.min_timeout,
                next_id=next_id,
            )
            report.compile_s = compile_s
            report.outcomes.extend(cpp_outcomes)
        elif cpp_diff and not effective_cpp_commands:
            report.skipped_notes.append("C++ diff detected without C++ test commands; pass --build-dir and --target/--test-cmd.")

        if py_diff and effective_py_commands:
            py_outcomes, next_id = run_layer2_python(
                root=root,
                py_diff=py_diff,
                test_commands=effective_py_commands,
                baseline_s=report.baseline_s,
                min_timeout=args.min_timeout,
                next_id=next_id,
            )
            report.outcomes.extend(py_outcomes)

        if rust_diff:
            rust_outcomes, rust_notes, next_id = run_layer2_rust(
                root=root,
                base_rev=merge_base,
                head_rev=None,
                rust_diff=rust_diff,
                jobs=args.jobs,
                next_id=next_id,
            )
            report.outcomes.extend(rust_outcomes)
            report.skipped_notes.extend(rust_notes)

    _emit(report, args)

    if args.enforce:
        if report.layer1 is not None and report.layer1.status == "failed":
            return 1
        evaluated = report.evaluated_outcomes()
        if report.outcomes and not evaluated:
            return 1
        score = report.score_pct()
        if score is not None and score < args.min_score:
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
