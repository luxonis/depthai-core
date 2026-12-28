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
from dataclasses import asdict, dataclass, field
import json
import os
from pathlib import Path, PurePosixPath
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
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

    def killed_count(self):
        return sum(1 for item in self.outcomes if item.status in ("killed", "timeout"))

    def survived(self):
        return [item for item in self.outcomes if item.status == "survived"]

    def score_pct(self):
        evaluated = [item for item in self.outcomes if item.status in ("killed", "timeout", "survived")]
        if not evaluated:
            return 100.0
        return 100.0 * sum(1 for item in evaluated if item.status != "survived") / len(evaluated)


def git(root, *args, check=True):
    result = subprocess.run(["git", "-C", str(root), *args], capture_output=True, check=check)
    return result.stdout.decode("utf-8", "replace")


def git_show_bytes(root, rev, path):
    result = subprocess.run(["git", "-C", str(root), "show", f"{rev}:{path}"], capture_output=True)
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


def parse_diff_lines(diff_text):
    changed = {}
    current = None
    for raw_line in diff_text.splitlines():
        if raw_line.startswith("+++ "):
            target = raw_line[4:]
            if target == "/dev/null":
                current = None
                continue
            if target.startswith('"') and target.endswith('"'):
                target = unquote_path(target[1:-1])
            if target.startswith("b/"):
                target = target[2:]
            current = PurePosixPath(target).as_posix()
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


def get_diff_lines(root, base, head=None):
    merge_base = git(root, "merge-base", base, head or "HEAD").strip()
    args = ["diff", "--unified=0", "--no-color", "--no-ext-diff", "--diff-filter=AMR", merge_base]
    if head:
        args.append(head)
    diff_text = git(root, *args)
    return merge_base, parse_diff_lines(diff_text)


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
                lines = set()
                for seg in entry.get("segments", []):
                    if len(seg) >= 3 and int(seg[2]) > 0:
                        lines.add(int(seg[0]))
                covered.setdefault(file_path, set()).update(lines)
        return covered
    if isinstance(data, dict):
        for raw_path, raw_lines in data.items():
            file_path = _normalize_cov_path(raw_path, root)
            covered[file_path] = {int(n) for n in raw_lines}
        return covered
    raise ValueError(f"Unsupported coverage JSON schema in {coverage_path}")


def _normalize_cov_path(raw_path, root):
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


def _node_text(source, node):
    return source[node.start_byte:node.end_byte].decode("utf-8", "replace")


def _walk_preorder(node):
    stack = [node]
    while stack:
        current = stack.pop()
        yield current
        stack.extend(reversed(current.children))


def _has_constexpr_specifier(source, node):
    for child in node.children:
        if child.type in ("storage_class_specifier", "type_qualifier", "constexpr"):
            if _node_text(source, child).strip() in ("constexpr", "consteval"):
                return True
        if child.type == "declaration_specifiers":
            if "constexpr" in _node_text(source, child) or "consteval" in _node_text(source, child):
                return True
    return False


def _is_in_for_init_or_update(node):
    current = node
    while current.parent is not None:
        parent = current.parent
        if parent.type == "for_statement":
            init_node = parent.child_by_field_name("initializer")
            update_node = parent.child_by_field_name("update")
            if current == init_node or current == update_node:
                return True
        current = parent
    return False


def _is_in_case_label(node):
    current = node
    while current.parent is not None:
        parent = current.parent
        if parent.type == "case_statement":
            value_node = parent.child_by_field_name("value")
            if value_node is not None and current == value_node:
                return True
        current = parent
    return False


def _is_arid_cpp_node(source, node):
    if _is_in_for_init_or_update(node) or _is_in_case_label(node):
        return True
    current = node
    while current is not None:
        if current.type in ARID_CPP_ANCESTORS:
            return True
        if current.type in ("function_definition", "declaration", "field_declaration"):
            if _has_constexpr_specifier(source, current):
                return True
        if current.type == "call_expression":
            fn_node = current.child_by_field_name("function")
            if fn_node is not None and ARID_CPP_CALL_RE.search(_node_text(source, fn_node)):
                return True
        if current.type == "binary_expression":
            op_node = current.child_by_field_name("operator")
            if op_node is not None and _node_text(source, op_node) == "<<":
                left_node = current.child_by_field_name("left")
                if left_node is not None and ARID_CPP_CALL_RE.search(_node_text(source, left_node)):
                    return True
        current = current.parent
    return False


def _is_inside_lambda_or_function_body(node):
    current = node.parent
    while current is not None:
        if current.type in ("compound_statement", "lambda_expression"):
            return True
        current = current.parent
    return False


def _cpp_int_replacement(text):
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


def _is_safe_int_literal(node):
    parent = node.parent
    if parent is None:
        return False
    if parent.type == "subscript_argument_list":
        return True
    if parent.type == "return_statement":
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
        if not _is_inside_lambda_or_function_body(node):
            continue
        if _is_arid_cpp_node(source_bytes, node):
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


def _helper_insertion_offset(source_bytes):
    tree = CPP_PARSER.parse(source_bytes)
    offset = 0
    for child in tree.root_node.children:
        if child.type in ("preproc_include", "preproc_pragma", "comment"):
            offset = child.end_byte
            continue
        if child.type == "preproc_call":
            if b"pragma" in source_bytes[child.start_byte:child.end_byte]:
                offset = child.end_byte
                continue
        break
    return offset


def _dedupe_exact_spans(mutants):
    chosen = []
    seen_spans = set()
    for mutant in sorted(mutants, key=lambda m: (m.start_byte, -(m.end_byte - m.start_byte), m.id)):
        span = (mutant.start_byte, mutant.end_byte)
        if span in seen_spans:
            continue
        seen_spans.add(span)
        chosen.append(mutant)
    return chosen


def _render_region(source_bytes, start_byte, end_byte, children):
    pieces = []
    cursor = start_byte
    for child, grandchildren in children:
        pieces.append(source_bytes[cursor:child.start_byte])
        pieces.append(_render_cpp_node(source_bytes, child, grandchildren))
        cursor = child.end_byte
    pieces.append(source_bytes[cursor:end_byte])
    return b"".join(pieces)


def _render_cpp_node(source_bytes, mutant, grandchildren):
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


def _build_containment_forest(mutants):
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


def _py_compare_swap(op):
    mapping = {
        ast.Lt: ("<", "<="),
        ast.LtE: ("<=", "<"),
        ast.Gt: (">", ">="),
        ast.GtE: (">=", ">"),
        ast.Eq: ("==", "!="),
        ast.NotEq: ("!=", "=="),
    }
    return mapping.get(type(op))


def _py_binop_swap(op):
    mapping = {
        ast.Add: ("+", "-"),
        ast.Sub: ("-", "+"),
        ast.Mult: ("*", "/"),
        ast.Div: ("/", "*"),
    }
    return mapping.get(type(op))


def _line_offsets(source_text):
    offsets = [0]
    for line in source_text.splitlines(keepends=True):
        offsets.append(offsets[-1] + len(line))
    return offsets


def _ast_span_bytes(source_text, offsets, node):
    start = offsets[node.lineno - 1] + node.col_offset
    end = offsets[node.end_lineno - 1] + node.end_col_offset
    return start, end


def _is_arid_py_call(call_node):
    func = call_node.func
    name = ""
    if isinstance(func, ast.Name):
        name = func.id
    elif isinstance(func, ast.Attribute):
        name = func.attr
    return name in {"print", "debug", "info", "warning", "warn", "error", "critical", "log"}


def find_python_mutants(path, source_text, changed_lines, start_id=1):
    tree = ast.parse(source_text)
    offsets = _line_offsets(source_text)
    mutants = []
    next_id = start_id
    for node in ast.walk(tree):
        lineno = getattr(node, "lineno", None)
        if lineno is None or lineno not in changed_lines:
            continue
        if not hasattr(node, "end_lineno") or node.end_lineno is None:
            continue
        start, end = _ast_span_bytes(source_text, offsets, node)
        segment = source_text[start:end]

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
                left_start, left_end = _ast_span_bytes(source_text, offsets, node.left)
                right_start, right_end = _ast_span_bytes(source_text, offsets, node.comparators[0])
                mutated = f"{source_text[left_start:left_end]} {new_op} {source_text[right_start:right_end]}"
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
            v0_s, v0_e = _ast_span_bytes(source_text, offsets, node.values[0])
            v1_s, v1_e = _ast_span_bytes(source_text, offsets, node.values[1])
            mutated = f"({source_text[v0_s:v0_e]} {new_op} {source_text[v1_s:v1_e]})"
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
            arg_s, arg_e = _ast_span_bytes(source_text, offsets, node.operand)
            mutated = f"bool({source_text[arg_s:arg_e]})"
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
                if old_op == "+" and (isinstance(node.left, ast.Constant) and isinstance(node.left.value, str) or isinstance(node.right, ast.Constant) and isinstance(node.right.value, str)):
                    continue
                l_s, l_e = _ast_span_bytes(source_text, offsets, node.left)
                r_s, r_e = _ast_span_bytes(source_text, offsets, node.right)
                mutated = f"({source_text[l_s:l_e]} {new_op} {source_text[r_s:r_e]})"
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


def apply_single_python_mutant(source_text, mutant):
    replacement = mutant.kind.split(":", 1)[1]
    return source_text[:mutant.start_byte] + replacement + source_text[mutant.end_byte:]


def discover_cmake_targets(root, changed_test_paths):
    cmake_path = root / "tests" / "CMakeLists.txt"
    if not cmake_path.is_file() or not changed_test_paths:
        return []
    text = cmake_path.read_text(encoding="utf-8", errors="replace")
    wanted = {PurePosixPath(p).relative_to("tests").as_posix() for p in changed_test_paths if p.startswith("tests/")}
    if not wanted:
        return []
    targets = []
    call_re = re.compile(r"\b(?:dai_add_test|add_executable)\s*\(([^)]+)\)", re.DOTALL)
    for match in call_re.finditer(text):
        tokens = re.findall(r'"[^"]*"|[^\s]+', match.group(1))
        if not tokens:
            continue
        target_name = tokens[0].strip('"')
        cleaned = [tok.strip('"').replace("${CMAKE_CURRENT_SOURCE_DIR}/", "") for tok in tokens[1:]]
        if any(src in wanted for src in cleaned):
            if target_name not in targets:
                targets.append(target_name)
    return targets


def discover_python_test_commands(root, changed_paths, python_bin):
    commands = []
    ci_tests = sorted(p for p in changed_paths if p.startswith("ci/tests/test_") and p.endswith(".py"))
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

    py_tests = sorted(p for p in changed_paths if p.startswith("bindings/python/tests/") and p.endswith(".py"))
    if py_tests:
        commands.append([python_bin, "-m", "pytest", "-x", *py_tests])
    return commands


def build_cpp_commands(build_dir, targets, explicit_test_cmds):
    commands = [shlex.split(cmd) for cmd in explicit_test_cmds]
    if build_dir is None:
        return commands
    for target in targets:
        direct_bin = build_dir / "tests" / target
        if direct_bin.is_file() and os.access(direct_bin, os.X_OK):
            commands.append([str(direct_bin)])
        else:
            commands.append(["ctest", "--test-dir", str(build_dir), "-R", f"^{re.escape(target)}$", "--output-on-failure"])
    return commands


def run_command_list(commands, cwd, env_extra=None, timeout_s=None):
    env = os.environ.copy()
    if env_extra:
        env.update(env_extra)
    start = time.monotonic()
    for cmd in commands:
        try:
            proc = subprocess.run(cmd, cwd=str(cwd), env=env, capture_output=True, encoding="utf-8", errors="replace", timeout=timeout_s)
        except subprocess.TimeoutExpired:
            return "timeout", time.monotonic() - start, " ".join(cmd), ""
        if proc.returncode != 0:
            output = ((proc.stdout or "") + "\n" + (proc.stderr or "")).strip()
            return "failed", time.monotonic() - start, " ".join(cmd), output
    return "passed", time.monotonic() - start, "", ""


def rebuild_targets(build_dir, targets, jobs, build_cmd=None):
    if build_cmd:
        cmd = shlex.split(build_cmd)
    elif build_dir and targets:
        cmd = ["cmake", "--build", str(build_dir), "--target", *targets, "--parallel", str(jobs)]
    else:
        return True, 0.0, ""
    start = time.monotonic()
    proc = subprocess.run(cmd, capture_output=True, encoding="utf-8", errors="replace")
    elapsed = time.monotonic() - start
    output = ((proc.stdout or "") + "\n" + (proc.stderr or "")).strip()
    return proc.returncode == 0, elapsed, output


def run_layer1_counterfactual(root, base_rev, prod_paths, test_commands, build_dir, targets, jobs, build_cmd=None, timeout_s=120.0):
    if not prod_paths:
        return Layer1Result("skipped", "No production files changed in diff")
    if not test_commands:
        return Layer1Result("skipped", "No test commands discovered or provided")

    backups = {}
    removed_new = []
    start = time.monotonic()
    try:
        for rel in prod_paths:
            abs_path = root / rel
            if abs_path.is_file():
                backups[rel] = abs_path.read_bytes()
            base_bytes = git_show_bytes(root, base_rev, rel)
            if base_bytes is None:
                if abs_path.is_file():
                    abs_path.unlink()
                    removed_new.append(rel)
            else:
                abs_path.parent.mkdir(parents=True, exist_ok=True)
                abs_path.write_bytes(base_bytes)

        ok, _, build_output = rebuild_targets(build_dir, targets, jobs, build_cmd)
        if not ok:
            return Layer1Result(
                status="not_applicable",
                reason="PR tests do not compile against base production code (new API or signature change)",
                duration_s=time.monotonic() - start,
                failed_command=build_output.splitlines()[-1] if build_output else "",
            )

        status, _, failed_cmd, _ = run_command_list(test_commands, root, timeout_s=timeout_s)
        elapsed = time.monotonic() - start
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
        for rel, content in backups.items():
            abs_path = root / rel
            abs_path.parent.mkdir(parents=True, exist_ok=True)
            abs_path.write_bytes(content)
        rebuild_targets(build_dir, targets, jobs, build_cmd)


def _parse_compiler_error_lines(build_output, candidate_paths, helper_line_shift):
    bad_locations = set()
    err_re = re.compile(r"([^\s:]+):(\d+)(?::\d+)?:\s*(?:fatal\s+)?error:")
    for match in err_re.finditer(build_output):
        raw_path, err_line = match.group(1), int(match.group(2))
        posix = PurePosixPath(raw_path.replace("\\", "/")).as_posix()
        for rel in candidate_paths:
            if posix == rel or posix.endswith("/" + rel):
                orig_line = max(1, err_line - helper_line_shift)
                bad_locations.add((rel, orig_line))
                bad_locations.add((rel, err_line))
    return bad_locations


def run_layer2_cpp(root, cpp_diff, test_commands, build_dir, targets, jobs, build_cmd, baseline_s, min_timeout, next_id=1):
    if not cpp_diff or not test_commands:
        return [], 0.0, next_id
    per_file_found = {}
    file_originals = {}
    cursor_id = next_id
    for rel, lines in sorted(cpp_diff.items()):
        abs_path = root / rel
        if not abs_path.is_file():
            continue
        raw = abs_path.read_bytes()
        found = find_cpp_mutants(rel, raw, lines, start_id=cursor_id)
        if not found:
            continue
        file_originals[rel] = raw
        per_file_found[rel] = found
        cursor_id = max(m.id for m in found) + 1

    if not per_file_found:
        return [], 0.0, cursor_id

    def compile_set(excluded_ids):
        active = []
        schemata = {}
        for rel, found in per_file_found.items():
            kept = [m for m in found if m.id not in excluded_ids]
            if not kept:
                continue
            rewritten, selected = apply_cpp_schemata(file_originals[rel], kept)
            if selected:
                schemata[rel] = rewritten
                active.extend(selected)
        if not active:
            return False, [], 0.0, ""
        try:
            for rel, content in schemata.items():
                (root / rel).write_bytes(content)
            ok, dur, out = rebuild_targets(build_dir, targets, jobs, build_cmd)
            return ok, active, dur, out
        finally:
            for rel, content in file_originals.items():
                (root / rel).write_bytes(content)

    compile_s = 0.0
    excluded_outcomes = []
    ok, active_mutants, dur, build_output = compile_set(set())
    compile_s += dur

    if not ok:
        helper_shift = SCHEMATA_HELPER.count("\n")
        bad_locs = _parse_compiler_error_lines(build_output, list(per_file_found.keys()), helper_shift)
        bad_ids = {m.id for m in active_mutants if (m.path, m.line) in bad_locs}
        if bad_ids and len(bad_ids) < len(active_mutants):
            excluded_outcomes = [MutantOutcome(m, "compile_error", 0.0, "excluded after schemata compile error") for m in active_mutants if m.id in bad_ids]
            ok, active_mutants, dur2, build_output = compile_set(bad_ids)
            compile_s += dur2

    if not ok:
        rebuild_targets(build_dir, targets, jobs, build_cmd)
        all_mutants = [m for found in per_file_found.values() for m in found]
        return [MutantOutcome(m, "compile_error", 0.0, build_output[-240:]) for m in all_mutants], compile_s, cursor_id

    timeout_s = max(min_timeout, 3.0 * baseline_s)
    outcomes = list(excluded_outcomes)

    def evaluate(mutant):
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
        return MutantOutcome(mutant, "survived", eval_dur)

    with ThreadPoolExecutor(max_workers=max(1, jobs)) as pool:
        futures = [pool.submit(evaluate, mutant) for mutant in active_mutants]
        for fut in as_completed(futures):
            outcomes.append(fut.result())

    rebuild_targets(build_dir, targets, jobs, build_cmd)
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
        original = abs_path.read_text(encoding="utf-8")
        mutants = find_python_mutants(rel, original, lines, start_id=cursor_id)
        if not mutants:
            continue
        cursor_id = max(m.id for m in mutants) + 1
        try:
            for mutant in mutants:
                abs_path.write_text(apply_single_python_mutant(original, mutant), encoding="utf-8")
                status, dur, failed_cmd, _ = run_command_list(test_commands, root, timeout_s=timeout_s)
                if status == "timeout":
                    outcomes.append(MutantOutcome(mutant, "timeout", dur, failed_cmd))
                elif status == "failed":
                    outcomes.append(MutantOutcome(mutant, "killed", dur, failed_cmd))
                else:
                    outcomes.append(MutantOutcome(mutant, "survived", dur))
        finally:
            abs_path.write_text(original, encoding="utf-8")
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
            line = int(mutant_info.get("span", {}).get("start", {}).get("line", 1))
            mutant = Mutant(
                id=cursor_id,
                path=rel_file,
                line=line,
                operator="rust_mutant",
                original=mutant_info.get("function", {}).get("function_name", ""),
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
    evaluated = [o for o in report.outcomes if o.status in ("killed", "timeout", "survived")]
    killed = report.killed_count()
    survived = report.survived()
    compile_errors = [o for o in report.outcomes if o.status == "compile_error"]
    lines.append(
        f"  Layer 2 (diff mutants): {killed}/{len(evaluated)} killed ({report.score_pct():.1f}%), "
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
    for note in report.skipped_notes:
        lines.append(f"  Note: {note}")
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
    payload = {
        "base": report.base,
        "head": report.head,
        "baseline_s": round(report.baseline_s, 3),
        "compile_s": round(report.compile_s, 3),
        "layer1": asdict(report.layer1) if report.layer1 is not None else None,
        "summary": {
            "total": len(report.outcomes),
            "killed": report.killed_count(),
            "survived": len(report.survived()),
            "score_pct": round(report.score_pct(), 2),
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


def main(argv=None):
    args = parse_args(argv)
    root = args.root.resolve()
    try:
        merge_base, diff_lines = get_diff_lines(root, args.base)
    except subprocess.CalledProcessError as exc:
        print(f"error: could not compute git diff against {args.base}: {exc}", file=sys.stderr)
        return 2

    coverage_map = load_coverage_map(args.coverage_json, root) if args.coverage_json else None
    cpp_diff, py_diff, rust_diff, test_paths = {}, {}, {}, []
    for path, lines in diff_lines.items():
        kind = classify_path(path)
        if kind == "cpp":
            cpp_diff[path] = lines
        elif kind == "python":
            py_diff[path] = lines
        elif kind == "rust":
            rust_diff[path] = lines
        elif kind == "test":
            test_paths.append(path)

    cpp_diff, cpp_uncovered = filter_covered_lines(cpp_diff, coverage_map)
    py_diff, py_uncovered = filter_covered_lines(py_diff, coverage_map)
    uncovered = {**cpp_uncovered, **py_uncovered}

    targets = list(args.target) or discover_cmake_targets(root, test_paths)
    explicit_commands = [shlex.split(cmd) for cmd in args.test_cmd]
    cpp_commands = build_cpp_commands(args.build_dir.resolve() if args.build_dir else None, targets, [])
    py_commands = discover_python_test_commands(root, list(diff_lines.keys()), args.python)
    all_commands = explicit_commands + cpp_commands + py_commands
    effective_cpp_commands = cpp_commands or explicit_commands
    effective_py_commands = py_commands or explicit_commands

    report = Report(base=merge_base[:12], head="WORKTREE", uncovered_lines=uncovered)

    if not (cpp_diff or py_diff or rust_diff):
        report.skipped_notes.append("No production code lines changed in diff.")
        _emit(report, args)
        return 0

    if all_commands:
        base_status, base_dur, failed_cmd, output = run_command_list(all_commands, root)
        report.baseline_s = base_dur
        if base_status != "passed":
            print(f"error: baseline test failed ({failed_cmd}):\n{output}", file=sys.stderr)
            return 1
    else:
        report.skipped_notes.append("No host test commands discovered; pass --build-dir/--target or --test-cmd.")

    if args.layer in ("both", "1"):
        prod_paths = sorted(set(cpp_diff) | set(py_diff) | set(rust_diff))
        report.layer1 = run_layer1_counterfactual(
            root=root,
            base_rev=merge_base,
            prod_paths=prod_paths,
            test_commands=all_commands,
            build_dir=args.build_dir.resolve() if args.build_dir else None,
            targets=targets,
            jobs=args.jobs,
            build_cmd=args.build_cmd,
            timeout_s=max(30.0, 4.0 * report.baseline_s),
        )

    if args.layer in ("both", "2"):
        next_id = 1
        if cpp_diff and effective_cpp_commands:
            cpp_outcomes, compile_s, next_id = run_layer2_cpp(
                root=root,
                cpp_diff=cpp_diff,
                test_commands=effective_cpp_commands,
                build_dir=args.build_dir.resolve() if args.build_dir else None,
                targets=targets,
                jobs=args.jobs,
                build_cmd=args.build_cmd,
                baseline_s=report.baseline_s,
                min_timeout=args.min_timeout,
                next_id=next_id,
            )
            report.compile_s = compile_s
            report.outcomes.extend(cpp_outcomes)
        elif cpp_diff:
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
        evaluated = [o for o in report.outcomes if o.status in ("killed", "timeout", "survived")]
        if evaluated and report.score_pct() < args.min_score:
            return 1
    return 0


def _emit(report, args):
    if args.format == "json":
        print(format_json_report(report, args.max_per_line, args.max_total))
    elif args.format == "github":
        output = format_github_annotations(report, args.max_per_line, args.max_total)
        if output:
            print(output)
    else:
        print(format_text_report(report, args.max_per_line, args.max_total))


if __name__ == "__main__":
    sys.exit(main())
