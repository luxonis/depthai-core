#!/usr/bin/env python3
import argparse
from dataclasses import dataclass
import json
import os
from pathlib import Path
import re
import subprocess
import sys

from check_comments import PARSER, changed_lines, escape_data, escape_property, in_public_declaration_scope, listed_files, walk

ROOT = Path(__file__).resolve().parents[1]
EXCEPTIONS = "ci/design_exceptions.json"

CPP_SUFFIXES = {".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx", ".inl", ".ipp"}
CHECKED_PREFIXES = ("include/", "src/", "device/rvc4/src/")
SKIPPED_PREFIXES = (
    "device/rvc4/src/vendor/",
    "src/bspatch/",
    "include/depthai/utility/span.hpp",
    "include/depthai/utility/spimpl.h",
)

NUMBER_TYPE = re.compile(r"^(std::)?((un)?signed\s+)?(char|short|int|long|long\s+int|long\s+long|float|double|size_t|u?int(8|16|32|64)_t)$")
TIME_NAME = re.compile(
    r"(?i:timeout|delay|duration|interval|period|latency)"
    r"|(Ms|Us|Ns|Sec|Secs|Seconds|Millis|Msec|Usec|Milliseconds|Microseconds|Nanoseconds|_ms|_us|_ns|_s)$"
    r"|^(ms|us|ns|sec|secs|seconds|millis|milliseconds|microseconds|nanoseconds)$"
)
CALLBACK_NAME = re.compile(r"^(?=[a-z_])(cb|fn|func|functor|callback\w*|handler|listener|\w+Callback|\w+Handler|\w+Listener|\w+Fn)$")
CALLBACK_REGISTRAR = re.compile(r"^(add|set|remove|register|unregister|clear|has|get|make|create|on)[A-Z_]")
LOCK = re.compile(r"\b(lock_guard|unique_lock|scoped_lock|shared_lock)\b")
DEFERRED = re.compile(r"\bdefer_lock\b")

MESSAGES = {
    "time-as-number": (
        "Take time as a std::chrono duration, so the unit is part of the type: "
        "`std::chrono::milliseconds timeout` (example: MessageQueue::waitAny in include/depthai/pipeline/MessageQueue.hpp). "
        "pybind11/chrono.h converts it to and from a Python timedelta or float seconds."
    ),
    "catch-all-without-rethrow": (
        "Catch the exception types that this code can handle. In a catch(...) block, rethrow with `throw;` after the cleanup, "
        "or keep the error with `std::current_exception()` and rethrow it on the caller's thread "
        "(example: the start loop in PipelineImpl::start in src/pipeline/Pipeline.cpp). "
        "Only destructors and main() can catch every exception without a rethrow. noexcept does not make it right: "
        "an error outside the try then ends the process."
    ),
    "callback-under-lock": (
        "Call the callback after the lock is released: copy the callbacks while the lock is held, "
        "end the lock scope (or call unlock()), then call the copies "
        "(example: the log callbacks in DeviceBase::init2 in src/device/DeviceBase.cpp). "
        "A callback that calls back into this object (for example to remove itself) then cannot deadlock."
    ),
}


@dataclass(frozen=True)
class Problem:
    path: str
    line: int
    column: int
    rule: str
    function: str
    lines: tuple

    @property
    def key(self):
        return f"{self.path}|{self.function}|{self.rule}"


def text(node):
    return node.text.decode("utf-8", "replace") if node is not None else ""


def row(node):
    return node.start_point[0] + 1


def rows(node):
    return range(node.start_point[0] + 1, node.end_point[0] + 2)


def enclosing(node, types):
    parent = node.parent
    while parent is not None and parent.type not in types:
        parent = parent.parent
    return parent


def function_declarator(definition):
    declarator = definition.child_by_field_name("declarator")
    while declarator is not None and declarator.type != "function_declarator":
        declarator = declarator.child_by_field_name("declarator")
    return declarator


def qualified_name(declarator):
    name = re.sub(r"\s+", "", text(declarator.child_by_field_name("declarator")))
    scope = enclosing(declarator, {"class_specifier", "struct_specifier"})
    if scope is not None and "::" not in name and scope.child_by_field_name("name") is not None:
        name = f"{text(scope.child_by_field_name('name'))}::{name}"
    return name or "<unnamed>"


def function_name(node):
    definition = node if node.type == "function_definition" else enclosing(node, {"function_definition"})
    if definition is None:
        return "<file scope>"
    declarator = function_declarator(definition)
    return qualified_name(declarator) if declarator is not None else "<unnamed>"


def time_parameters(root):
    for node in walk(root):
        if node.type != "function_declarator":
            continue
        name = text(node.child_by_field_name("declarator"))
        declaration = enclosing(node, {"field_declaration", "declaration", "function_definition"})
        if name.startswith("operator") or declaration is None or not in_public_declaration_scope(declaration):
            continue
        parameters = node.child_by_field_name("parameters")
        for parameter in parameters.children if parameters is not None else []:
            if parameter.type not in {"parameter_declaration", "optional_parameter_declaration"}:
                continue
            declarator = parameter.child_by_field_name("declarator")
            if declarator is None or declarator.type != "identifier":
                continue
            kind = re.sub(r"\s+", " ", text(parameter.child_by_field_name("type")))
            if NUMBER_TYPE.match(kind) and TIME_NAME.search(text(declarator)):
                yield parameter, qualified_name(node), rows(parameter)


def allows_catch_all(definition):
    if definition is None:
        return True
    if definition.type == "lambda_expression":
        return False
    declarator = function_declarator(definition)
    if declarator is None:
        return False
    name = text(declarator.child_by_field_name("declarator"))
    return name == "main" or name.split("::")[-1].startswith("~")


def catch_alls(root):
    for node in walk(root):
        if node.type != "catch_clause":
            continue
        if re.sub(r"\s", "", text(node.child_by_field_name("parameters"))) != "(...)":
            continue
        body = text(node.child_by_field_name("body"))
        if re.search(r"\bthrow\b", body) or "current_exception" in body:
            continue
        if allows_catch_all(enclosing(node, {"function_definition", "lambda_expression"})):
            continue
        yield node, function_name(node), (row(node),)


def declares_lock(statement):
    if statement.type != "declaration":
        return False
    kind = text(statement.child_by_field_name("type"))
    if LOCK.search(kind):
        return True
    if kind != "auto":
        return False
    for declarator in statement.children_by_field_name("declarator"):
        value = declarator.child_by_field_name("value") if declarator.type == "init_declarator" else None
        constructor = value.child_by_field_name("function") or value.child_by_field_name("type") if value is not None else None
        if constructor is not None and LOCK.search(text(constructor)):
            return True
    return False


def held_lock(call, source):
    child = call
    scope = call.parent
    while scope is not None and scope.type not in {"function_definition", "lambda_expression"}:
        if scope.type == "compound_statement":
            for statement in scope.children:
                if statement.start_byte >= child.start_byte:
                    break
                if declares_lock(statement):
                    between = source[statement.end_byte:call.start_byte].decode("utf-8", "replace")
                    changes = re.findall(r"\.\s*(unlock|lock)\s*\(\s*\)", between)
                    held = changes[-1] == "lock" if changes else not DEFERRED.search(text(statement))
                    if held:
                        return statement
        child = scope
        scope = scope.parent
    return None


def callback_calls(root, source):
    for node in walk(root):
        if node.type != "call_expression":
            continue
        callee = node.child_by_field_name("function")
        while callee is not None and callee.type in {"parenthesized_expression", "pointer_expression"}:
            callee = callee.named_children[0] if callee.type == "parenthesized_expression" else callee.child_by_field_name("argument")
        if callee is None or callee.type not in {"identifier", "field_expression"}:
            continue
        name = re.split(r"\.|->", text(callee))[-1].strip()
        stored_in_map = callee.type == "field_expression" and name == "second"
        if not stored_in_map and (not CALLBACK_NAME.match(name) or CALLBACK_REGISTRAR.match(name)):
            continue
        lock = held_lock(node, source)
        if lock is not None:
            yield node, function_name(node), (row(node), row(lock))


RULES = {
    "time-as-number": (lambda path: path.startswith("include/") and path.endswith(".hpp"), lambda root, source: time_parameters(root)),
    "catch-all-without-rethrow": (lambda path: True, lambda root, source: catch_alls(root)),
    "callback-under-lock": (lambda path: True, callback_calls),
}


def checked(path):
    return (
        Path(path).suffix in CPP_SUFFIXES
        and path.startswith(CHECKED_PREFIXES)
        and not path.startswith(SKIPPED_PREFIXES)
        and not any(part.startswith(".") for part in Path(path).parts)
    )


def problems_in(path, source):
    tree = PARSER.parse(source)
    found = []
    for rule, (applies, find) in RULES.items():
        if not applies(path):
            continue
        for node, function, lines in find(tree.root_node, source):
            found.append(Problem(path, row(node), node.start_point[1] + 1, rule, function, tuple(lines)))
    return found


def find_problems(root, targets, exceptions):
    problems = []
    checked_paths = set()
    used = set()
    for path, lines in sorted(targets.items()):
        file = root / path
        if not checked(path) or not file.is_file():
            continue
        checked_paths.add(path)
        for problem in problems_in(path, file.read_bytes()):
            if problem.key in exceptions:
                used.add(problem.key)
                continue
            if lines is not None and not lines.intersection(problem.lines):
                continue
            problems.append(problem)
    unused = sorted(
        key for key in exceptions if key not in used and (key.split("|")[0] in checked_paths or not (root / key.split("|")[0]).is_file())
    )
    return sorted(problems, key=lambda problem: (problem.path, problem.line, problem.rule)), len(checked_paths), unused


def in_paths(root, path, paths):
    for listed in paths:
        relative = Path(listed).resolve().relative_to(root.resolve()).as_posix()
        if relative == "." or path == relative or path.startswith(relative + "/"):
            return True
    return False


def load_exceptions(root):
    file = root / EXCEPTIONS
    if not file.is_file():
        return {}
    exceptions = json.loads(file.read_text())
    if not isinstance(exceptions, dict) or any(not isinstance(reason, str) or not reason.strip() for reason in exceptions.values()):
        raise ValueError(f"{EXCEPTIONS} must map 'path|function|rule' to a non-empty reason")
    return exceptions


def main(argv=None, root=ROOT):
    parser = argparse.ArgumentParser(
        description=(
            "Report C++ design problems: time as a plain number in the public API, catch(...) without a rethrow, "
            "and a callback called while a lock is held. Without paths, check only the lines that changed since the "
            "merge base with --base, with uncommitted and untracked files. "
            "Exit code: 0 no problems, 1 problems, 2 the check could not run."
        )
    )
    parser.add_argument("--base", default="origin/develop", help="branch or commit to compare with (default: origin/develop)")
    parser.add_argument("paths", nargs="*", help="check all lines of these files or folders, not only the changed lines")
    args = parser.parse_args(argv)
    try:
        exceptions = load_exceptions(root)
        targets = listed_files(root, args.paths) if args.paths else changed_lines(root, args.base)
    except subprocess.CalledProcessError as error:
        print(f"check_design: git failed: {error.stderr.decode('utf-8', 'replace').strip()}", file=sys.stderr)
        return 2
    except ValueError as error:
        print(f"check_design: {error}", file=sys.stderr)
        return 2
    if args.paths and not targets:
        print(f"check_design: no files match: {' '.join(args.paths)}", file=sys.stderr)
        return 2
    problems, count, unused = find_problems(root, targets, exceptions)
    if args.paths:
        unused = [key for key in unused if in_paths(root, key.split("|")[0], args.paths)]
    annotate = os.environ.get("GITHUB_ACTIONS") == "true"
    for key in unused:
        message = f"{EXCEPTIONS}: the key {key} matches no problem. Remove it."
        print(f"check_design: {'error' if args.paths else 'warning'}: {message}", file=sys.stderr)
        if annotate:
            print(f"::{'error' if args.paths else 'warning'} file={escape_property(EXCEPTIONS)},title=Design lint::{escape_data(message)}")
    for problem in problems:
        message = MESSAGES[problem.rule]
        print(f"{problem.path}:{problem.line}:{problem.column}: {problem.rule} in {problem.function}: {message}")
        if annotate:
            location = f"file={escape_property(problem.path)},line={problem.line},col={problem.column}"
            print(f"::error {location},title=Design lint ({problem.rule})::{escape_data(message)}")
    if problems:
        print(
            f"\n{len(problems)} design problems in {count} checked files.\n"
            f"Fix the code as each message says. If the code must stay, add its key and the reason to {EXCEPTIONS}:\n"
            + "\n".join(f'  "{problem.key}": "<reason>"' for problem in problems),
            file=sys.stderr,
        )
        return 1
    if args.paths and unused:
        return 1
    print(f"No design problems ({count} files checked).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
