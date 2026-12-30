#!/usr/bin/env python3
import argparse
from dataclasses import dataclass
import io
import os
from pathlib import Path
import re
import subprocess
import sys
import tokenize

from tree_sitter import Language, Parser
import tree_sitter_cpp

ROOT = Path(__file__).resolve().parents[1]
PARSER = Parser(Language(tree_sitter_cpp.language()))

CPP_SUFFIXES = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx", ".inl", ".ipp"}
PYTHON_SUFFIXES = {".py"}
CMAKE_ENDINGS = ("CMakeLists.txt", ".cmake", ".cmake.in")
SKIPPED_FOLDERS = {"3rdparty", "external"}
SKIPPED_PREFIXES = (
    "cmake/CMakeRC.cmake",
    "cmake/ClangFormat.cmake",
    "cmake/ports/",
    "cmake/sanitizers/",
    "cmake/vcpkg.cmake",
    "device/rvc4/src/vendor/",
    "generated/",
    "shaders/bin2h.cmake",
    "shared/",
    "src/bspatch/",
    "tests/include/subprocess/",
    "include/depthai/utility/span.hpp",
    "include/depthai/utility/spimpl.h",
)
UNCHECKED_KINDS = {"todo"}
ALLOWED_KINDS = {"api doc", "directive", "legal", "namespace end"} | UNCHECKED_KINDS
MESSAGES = {
    "comment": "comment not allowed",
    "doc": "doc comment not allowed here: only public and protected declarations in include/**/*.hpp can have one",
    "todo": "TODO comment not allowed",
    "trailing": "trailing comment not allowed",
}

DECLARATIONS = {
    "alias_declaration",
    "class_specifier",
    "concept_definition",
    "declaration",
    "enum_specifier",
    "enumerator",
    "field_declaration",
    "friend_declaration",
    "function_definition",
    "namespace_definition",
    "preproc_def",
    "preproc_function_def",
    "struct_specifier",
    "template_declaration",
    "type_definition",
    "union_specifier",
    "using_declaration",
}
DECLARATION_SCOPES = {
    "class_specifier",
    "declaration",
    "declaration_list",
    "enum_specifier",
    "enumerator_list",
    "field_declaration",
    "field_declaration_list",
    "linkage_specification",
    "namespace_definition",
    "preproc_elif",
    "preproc_elifdef",
    "preproc_else",
    "preproc_if",
    "preproc_ifdef",
    "struct_specifier",
    "template_declaration",
    "translation_unit",
    "type_definition",
    "union_specifier",
}

DOC = re.compile(rb"^(///(?!/)|//!|/\*\*(?![*/])|/\*!)")
TRAILING_DOC = re.compile(rb"^(///<|//!<|/\*\*<|/\*!<)")
NAMESPACE_END = re.compile(rb"^//\s*namespace(\s+[\w:]+)?\s*$")
CLOSING_BRACES = re.compile(rb"^\s*(\}[\s;]*)+$")
DOXYGEN_GROUP = re.compile(r"^[@\\][{}]")
LEGAL = re.compile(r"copyright|spdx-license-identifier|licensed under|license:", re.IGNORECASE)
TODO = re.compile(r"^TODO\b", re.IGNORECASE)
TODO_CONTINUATION_HEADER = re.compile(r"^(?://|#)(\s*TODO\b(?:\([^)]*\))?[:\-\s]+)\S", re.IGNORECASE)
CODE_LIKE_CONTINUATION = re.compile(
    r"[;{}()\[\]=<>]|->|::|&&|\|\||//|/\*|[:\\]\s*$"
    r"|^(?:#|def\b|class\b|import\b|from\b|return\b|raise\b|if\b|elif\b|else\b|for\b|while\b|with\b"
    r"|try\b|except\b|finally\b|pass\b|break\b|continue\b|throw\b|catch\b|switch\b|case\b"
    r"|auto\b|const\b|static\b|void\b|int\b|bool\b|float\b|double\b|char\b|struct\b|namespace\b"
    r"|using\b|template\b|typename\b|std::)"
)
CPP_DIRECTIVE = re.compile(r"^(NOLINT|clang-format (off|on)\b|IWYU pragma:|cppcheck-suppress)")
PYTHON_DIRECTIVE = re.compile(r"^(noqa\b|type:\s*ignore|pylint:|fmt:\s*(off|on|skip)\b|isort:|pragma:|mypy:|pyright:|ruff:)")
CMAKE_DIRECTIVE = re.compile(r"^(cmake-format:\s*(off|on)\b|cmake-lint:)")
CMAKE_TOKEN = re.compile(
    r"(?P<comment>#\[(?P<equals>=*)\[.*?\](?P=equals)\]|#[^\n]*)"
    r'|\[(?P<fence>=*)\[.*?\](?P=fence)\]|"(?:\\.|[^"\\])*"|(?:\\.|[^\s()#"\\])+',
    re.DOTALL,
)
PYTHON_ENCODING = re.compile(r"^#.*coding[:=]\s*[-\w.]+")
CPP_MARKER = re.compile(r"^(//+[!<]?|/\*+[!<]?)|\*+/$")
HUNK = re.compile(r"^@@ -\S+ \+(\d+)(?:,(\d+))? @@")
UNPARSABLE = re.compile(
    rb'"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'|//[^\n]*|/\*[\s\S]*?\*/'
    rb"|\[\[[\s\S]*?\]\]|\bextern\s+template\b[^;]*;|\bDEPTHAI_(?:BEGIN|END)_SUPPRESS_DEPRECATION_WARNING\b"
)
INNER = re.compile(rb'"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'|//[^\n]*|/\*[\s\S]*?\*/')
GIT_ESCAPES = {"a": 7, "b": 8, "t": 9, "n": 10, "v": 11, "f": 12, "r": 13, '"': 34, "\\": 92}


@dataclass(frozen=True)
class Comment:
    line: int
    end_line: int
    column: int
    kind: str
    text: str


@dataclass(frozen=True)
class Problem:
    path: str
    line: int
    column: int
    kind: str


def walk(node):
    stack = [node]
    while stack:
        node = stack.pop()
        yield node
        stack.extend(reversed(node.children))


def own_line(node, lines):
    row, column = node.start_point
    return not lines[row][:column].strip()


def ends_line(node, lines):
    row, column = node.end_point
    return not lines[row][column:].strip()


def follows_closing_braces(node, lines):
    row, column = node.start_point
    return bool(CLOSING_BRACES.match(lines[row][:column]))


def cpp_body(node):
    return CPP_MARKER.sub("", node.text.decode("utf-8", "replace").strip()).strip()


def is_cpp_todo(node):
    return node.start_point.row == node.end_point.row and bool(TODO.match(cpp_body(node)))


def is_hash_todo(comment):
    return comment.startswith("#") and bool(TODO.match(comment[1:].strip()))


def is_todo_continuation(head_text, line_text, prefix):
    header = TODO_CONTINUATION_HEADER.match(head_text)
    if header is None or not line_text.startswith(prefix):
        return False
    after_prefix = line_text[len(prefix):]
    indent = len(after_prefix) - len(after_prefix.lstrip(" "))
    body = after_prefix.strip()
    if not body or indent < len(header.group(1)):
        return False
    if TODO.match(body) or CODE_LIKE_CONTINUATION.search(body):
        return False
    return True


def cpp_blocks(comments, lines):
    blocks = []
    for node in comments:
        if blocks:
            head = blocks[-1][0]
            previous = blocks[-1][-1]
            can_merge = (
                own_line(previous, lines)
                and own_line(node, lines)
                and not CPP_DIRECTIVE.match(cpp_body(previous))
                and not CPP_DIRECTIVE.match(cpp_body(node))
                and previous.text.startswith(b"//")
                and node.text.startswith(b"//")
                and node.start_point.row == previous.end_point.row + 1
                and node.start_point.column == previous.start_point.column
                and bool(DOC.match(node.text)) == bool(DOC.match(previous.text))
            )
            if can_merge:
                head_is_todo = is_cpp_todo(head)
                node_is_todo = is_cpp_todo(node)
                if head_is_todo:
                    if (
                        not node_is_todo
                        and not DOC.match(head.text)
                        and is_todo_continuation(
                            head.text.decode("utf-8", "replace"),
                            node.text.decode("utf-8", "replace"),
                            "//",
                        )
                    ):
                        blocks[-1].append(node)
                        continue
                elif not node_is_todo:
                    blocks[-1].append(node)
                    continue
        blocks.append([node])
    return blocks


def member_access(body, member):
    access = "private" if body.parent is not None and body.parent.type == "class_specifier" else "public"
    for sibling in body.named_children:
        if sibling.start_byte >= member.start_byte:
            break
        if sibling.type == "access_specifier":
            access = sibling.text.decode()
    return access


def in_public_declaration_scope(node):
    child, parent = node, node.parent
    while parent is not None:
        if parent.type not in DECLARATION_SCOPES:
            return False
        if parent.type == "field_declaration_list" and member_access(parent, child) == "private":
            return False
        child, parent = parent, parent.parent
    return True


def next_declaration(node):
    sibling = node.next_named_sibling
    while sibling is not None and sibling.type == "comment":
        sibling = sibling.next_named_sibling
    return sibling


def follows(node, types):
    previous = node.prev_named_sibling
    return previous is not None and previous.type in types and previous.end_point.row == node.start_point.row


def cpp_kind(block, lines, reference):
    text = "\n".join(node.text.decode("utf-8", "replace") for node in block)
    first, last = block[0], block[-1]
    if LEGAL.search(text):
        return "legal"
    if all(CPP_DIRECTIVE.match(cpp_body(node)) for node in block):
        return "directive"
    if is_cpp_todo(first):
        return "todo"
    if not own_line(first, lines):
        if NAMESPACE_END.match(first.text) and (follows(first, {"namespace_definition"}) or follows_closing_braces(first, lines)):
            return "namespace end"
        if reference and TRAILING_DOC.match(first.text) and follows(first, DECLARATIONS) and in_public_declaration_scope(first):
            return "api doc"
        if ends_line(last, lines):
            return "trailing"
    elif reference and DOC.match(first.text) and not TRAILING_DOC.match(first.text):
        if DOXYGEN_GROUP.match(cpp_body(first)):
            return "api doc"
        declaration = next_declaration(last)
        if declaration is not None and declaration.type in DECLARATIONS and in_public_declaration_scope(first):
            return "api doc"
    return "doc" if DOC.match(first.text) else "comment"


def blank(text):
    return re.sub(rb"[^\n]", b" ", text)


def blank_unparsable(match):
    text = match[0]
    if text[:1] in (b'"', b"'", b"/"):
        return text
    parts, position = [], 0
    for inner in INNER.finditer(text):
        parts.append(blank(text[position:inner.start()]))
        parts.append(inner[0] if inner[0][:1] == b"/" else blank(inner[0]))
        position = inner.end()
    parts.append(blank(text[position:]))
    return b"".join(parts)


def cpp_comments(data, reference):
    data = UNPARSABLE.sub(blank_unparsable, data)
    lines = data.split(b"\n")
    comments = [node for node in walk(PARSER.parse(data).root_node) if node.type == "comment"]
    for block in cpp_blocks(comments, lines):
        yield Comment(
            block[0].start_point.row + 1,
            block[-1].end_point.row + 1,
            block[0].start_point.column + 1,
            cpp_kind(block, lines, reference),
            "\n".join(node.text.decode("utf-8", "replace") for node in block),
        )


def python_directive(row, comment):
    if row == 1 and comment.startswith("#!"):
        return True
    if row <= 2 and PYTHON_ENCODING.match(comment):
        return True
    return bool(PYTHON_DIRECTIVE.match(comment.lstrip("#").strip()))


def cmake_directive(_, comment):
    return bool(CMAKE_DIRECTIVE.match(comment.lstrip("#").strip()))


def hash_kind(block, trailing, directive):
    text = "\n".join(comment for _, comment in block)
    if LEGAL.search(text):
        return "legal"
    if all(directive(row, comment) for row, comment in block):
        return "directive"
    if is_hash_todo(block[0][1]):
        return "todo"
    return "trailing" if trailing else "comment"


def python_tokens(source):
    for token in tokenize.generate_tokens(io.StringIO(source).readline):
        if token.type == tokenize.COMMENT:
            yield *token.start, not token.line[:token.start[1]].strip(), token.string


def cmake_tokens(source):
    for match in CMAKE_TOKEN.finditer(source):
        if match["comment"]:
            start = source.rfind("\n", 0, match.start()) + 1
            row = source.count("\n", 0, start) + 1
            yield row, match.start() - start, not source[start:match.start()].strip(), match["comment"]


def hash_comments(tokens, directive):
    blocks = []
    for row, column, starts_line, comment in tokens:
        alone = starts_line and not directive(row, comment)
        last_row = row + comment.count("\n")
        if blocks:
            previous_row, previous_column, previous_alone, block = blocks[-1]
            if alone and previous_alone and row == previous_row + 1 and column == previous_column:
                head_is_todo = is_hash_todo(block[0][1])
                comment_is_todo = is_hash_todo(comment)
                if head_is_todo:
                    if not comment_is_todo and is_todo_continuation(block[0][1], comment, "#"):
                        block.append((row, comment))
                        blocks[-1] = (last_row, column, alone, block)
                        continue
                elif not comment_is_todo:
                    block.append((row, comment))
                    blocks[-1] = (last_row, column, alone, block)
                    continue
        blocks.append((last_row, column, alone, [(row, comment)]))
    for last_row, column, alone, block in blocks:
        text = "\n".join(comment for _, comment in block)
        yield Comment(block[0][0], last_row, column + 1, hash_kind(block, not alone, directive), text)


def is_cmake(path):
    return path.endswith(CMAKE_ENDINGS)


def checked(path):
    suffix = Path(path).suffix
    folders = Path(path).parts[:-1]
    return (
        (is_cmake(path) or (suffix in CPP_SUFFIXES | PYTHON_SUFFIXES and "examples" not in folders))
        and not any(part.startswith(".") for part in Path(path).parts)
        and not SKIPPED_FOLDERS.intersection(folders)
        and not path.startswith(SKIPPED_PREFIXES)
    )


def comments(path, data):
    suffix = Path(path).suffix
    if is_cmake(path):
        return hash_comments(cmake_tokens(data.decode("utf-8", "replace")), cmake_directive)
    if suffix in PYTHON_SUFFIXES:
        return hash_comments(python_tokens(data.decode("utf-8", "replace")), python_directive)
    return cpp_comments(data, reference=path.startswith("include/") and suffix == ".hpp")


def take_removed(comment, removed):
    first_line = comment.text.split("\n")[0].rstrip()
    for index, line in enumerate(removed):
        if line.endswith(first_line):
            del removed[index]
            return True
    return False


def find_problems(root, targets, removed_lines=None):
    problems = []
    count = 0
    for path, lines in sorted(targets.items()):
        file = root / path
        if not checked(path) or not file.is_file():
            continue
        count += 1
        removed = list((removed_lines or {}).get(path, []))
        try:
            found = list(comments(path, file.read_bytes()))
        except (SyntaxError, tokenize.TokenError) as error:
            problems.append(Problem(path, 1, 1, f"cannot read the Python tokens: {error}"))
            continue
        for comment in found:
            if comment.kind in ALLOWED_KINDS:
                continue
            if lines is not None and not any(line in lines for line in range(comment.line, comment.end_line + 1)):
                continue
            if comment.kind == "trailing" and take_removed(comment, removed):
                continue
            problems.append(Problem(path, comment.line, comment.column, comment.kind))
    return problems, count


def git(root, *args):
    result = subprocess.run(["git", "-C", str(root), *args], capture_output=True, check=True)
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


def read_diff(root, base):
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
    removed_lines = {}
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
        elif not header and path is not None and line.startswith("-"):
            removed_lines.setdefault(path, []).append(line[1:].rstrip())
    for path in git(root, "ls-files", "--others", "--exclude-standard", "-z").split("\0"):
        if path:
            targets[path] = None
    return targets, removed_lines


def changed_lines(root, base):
    return read_diff(root, base)[0]


def listed_files(root, paths):
    relative = [str(Path(path).resolve().relative_to(root.resolve())) for path in paths]
    files = git(root, "ls-files", "-z", "--cached", "--others", "--exclude-standard", "--", *relative).split("\0")
    return {path: None for path in files if path}


def escape_data(text):
    return text.replace("%", "%25").replace("\r", "%0D").replace("\n", "%0A")


def escape_property(text):
    return escape_data(text).replace(":", "%3A").replace(",", "%2C")


def hint():
    allowed = [
        "Doxygen comments (///, //!, /** */, /*! */, ///<) on public and protected declarations in include/**/*.hpp",
        "the '} // namespace' comments of clang-format",
        "tool directives (NOLINT, clang-format off/on, noqa, type: ignore), license text",
    ]
    if "todo" in UNCHECKED_KINDS:
        allowed.append("TODO comments")
    if "trailing" in UNCHECKED_KINDS:
        allowed.append("comments at the end of a line of code")
    return (
        "Remove these comments. Make the code clear without them: names, functions, types, tests.\n"
        "Allowed: " + "; ".join(allowed) + "."
    )


def main(argv=None, root=ROOT):
    parser = argparse.ArgumentParser(
        description=(
            "Report comments in C, C++, Python and CMake code. Without paths, check only the lines that changed "
            "since the merge base with --base, with uncommitted and untracked files. "
            "Exit code: 0 no problems, 1 problems, 2 the check could not run."
        )
    )
    parser.add_argument("--base", default="origin/develop", help="branch or commit to compare with (default: origin/develop)")
    parser.add_argument("paths", nargs="*", help="check all lines of these files or folders, not only the changed lines")
    args = parser.parse_args(argv)
    try:
        targets, removed_lines = (listed_files(root, args.paths), {}) if args.paths else read_diff(root, args.base)
    except subprocess.CalledProcessError as error:
        print(f"check_comments: git failed: {error.stderr.decode('utf-8', 'replace').strip()}", file=sys.stderr)
        return 2
    except ValueError as error:
        print(f"check_comments: {error}", file=sys.stderr)
        return 2
    if args.paths and not targets:
        print(f"check_comments: no files match: {' '.join(args.paths)}", file=sys.stderr)
        return 2
    problems, count = find_problems(root, targets, removed_lines)
    annotate = os.environ.get("GITHUB_ACTIONS") == "true"
    for problem in problems:
        message = MESSAGES.get(problem.kind, problem.kind)
        print(f"{problem.path}:{problem.line}:{problem.column}: {message}")
        if annotate:
            location = f"file={escape_property(problem.path)},line={problem.line},col={problem.column}"
            print(f"::error {location},title=Comment lint::{escape_data(message)}")
    if problems:
        print(f"\n{len(problems)} comments not allowed in {count} checked files.\n{hint()}", file=sys.stderr)
        return 1
    print(f"No comments to remove ({count} files checked).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
