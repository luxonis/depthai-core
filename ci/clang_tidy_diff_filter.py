#!/usr/bin/env python3
import argparse
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys

CHECKED_SUFFIXES = {".cpp", ".hpp"}


def command_of(entry):
    if "arguments" in entry:
        return list(entry["arguments"])
    return shlex.split(entry["command"])


def source_path(entry):
    return os.path.realpath(os.path.join(entry["directory"], entry["file"]))


def dependencies(database, jobs):
    output = subprocess.run(
        ["clang-scan-deps-18", "-compilation-database", str(database), "-format", "make", "-j", str(jobs)],
        check=False,
        stdout=subprocess.PIPE,
        text=True,
    ).stdout
    result = {}
    for rule in output.replace("\\\n", " ").splitlines():
        paths = [os.path.realpath(path) for path in rule.partition(": ")[2].split()]
        if paths:
            result[paths[0]] = set(paths[1:])
    return result


def header_entry(entry, header):
    arguments = command_of(entry)
    result = []
    index = 0
    while index < len(arguments):
        if arguments[index] == "-include" and arguments[index + 1].endswith("cmake_pch.hxx"):
            index += 2
            continue
        result.append(header if arguments[index] == entry["file"] else arguments[index])
        index += 1
    return {"directory": entry["directory"], "file": header, "arguments": result}


def split_diff(text):
    sections = []
    for line in text.splitlines(keepends=True):
        if line.startswith("diff --git ") or not sections:
            sections.append([])
        sections[-1].append(line)
    return sections


def new_path(section):
    for line in section:
        if line.startswith("+++ b/"):
            return line[len("+++ b/") :].rstrip("\n")
    return None


def main():
    parser = argparse.ArgumentParser(
        description="Read a git diff on stdin. Write the part of it that clang-tidy can check to stdout, and a compile "
        "database with a command for each changed header (the command of a source that includes it) to OUTPUT."
    )
    parser.add_argument("build", type=Path, help="build folder with compile_commands.json")
    parser.add_argument("output", type=Path, help="folder for the new compile_commands.json")
    parser.add_argument("-j", "--jobs", type=int, default=4)
    args = parser.parse_args()

    entries = [entry for entry in json.loads((args.build / "compile_commands.json").read_text()) if os.path.exists(source_path(entry))]
    configured = {source_path(entry): entry for entry in entries}
    database = args.output / "compile_commands.json"
    args.output.mkdir(parents=True, exist_ok=True)
    database.write_text(json.dumps(entries, indent=1))
    sections = split_diff(sys.stdin.read())
    changed = [(section, new_path(section)) for section in sections]
    changed = [(section, path) for section, path in changed if path and Path(path).suffix in CHECKED_SUFFIXES]

    headers = [os.path.realpath(path) for _, path in changed if Path(path).suffix == ".hpp"]
    users = dependencies(database, args.jobs) if headers else {}
    extra = {}
    for header in headers:
        sources = [source for source, included in users.items() if header in included and source in configured]
        if sources:
            extra[header] = header_entry(configured[min(sources, key=lambda source: (len(users[source]), source))], header)

    database.write_text(json.dumps(entries + list(extra.values()), indent=1))

    for section, path in changed:
        real = os.path.realpath(path)
        if real in configured or real in extra:
            sys.stdout.write("".join(section))
        else:
            print(f"::notice file={path},title=clang-tidy::{path} is not checked: no configured source compiles it", file=sys.stderr)


if __name__ == "__main__":
    main()
