#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Flag doctest messages that unwrap a std::expected / optional / pointer.

doctest builds the message of ``REQUIRE_MESSAGE`` / ``CHECK_MESSAGE`` /
``WARN_MESSAGE`` (and the ``_FALSE`` forms) lazily, and stringifies it on a
SUCCESSFUL assert when run with ``-s``; ``INFO`` / ``UNSCOPED_INFO`` /
``CAPTURE`` are stringified whenever a later assert reports.  So in

    REQUIRE_MESSAGE(sim.has_value(), sim.error());

``sim.error()`` runs on an expected that holds a value: undefined behaviour
(SIGSEGV, and doctest's crash handler then deadlocks on its reporter mutex).
Write ``gtopt::stab::test::error_of(sim)`` (test/source/error_of.hpp).

Flagged inside those message arguments: ``.error()``, ``.value()``,
``.front()``, ``.back()`` (also through ``->``) and a unary ``*name``
dereference: ``CHECK_MESSAGE(p.empty(), p.front())`` is the same crash.  A macro
with ``check_test_patterns: ok`` in a comment on one of its lines, or on the
line just above it, is exempt (for a value proven by an earlier REQUIRE).

    tools/check_test_patterns.py [PATH ...]   # default: test/source

Exit 1 when anything is flagged, with one ``file:line: message`` each.
"""

from __future__ import annotations

import argparse
import re
import sys
from collections.abc import Iterator
from pathlib import Path
from typing import NamedTuple

#: Macros whose message (last argument) is built lazily.
MESSAGE_MACROS = re.compile(r"\b(?:REQUIRE|CHECK|WARN)(?:_FALSE)?_MESSAGE\s*\(")
#: Macros whose every argument is captured for a later report.
CAPTURE_MACROS = re.compile(r"\b(?:UNSCOPED_INFO|INFO|CAPTURE)\s*\(")
#: Unwrapping expressions inside a message.
UNWRAP = re.compile(
    r"(?:\.|->)\s*(?:error|value|front|back)\s*\(\s*\)"
    r"|(?:^|[(,?:=!&|<>+\-]|<<|\breturn\b)\s*\*\s*[A-Za-z_(]"
)
EXEMPT = "check_test_patterns: ok"


class Finding(NamedTuple):
    """One flagged message argument."""

    path: Path
    line: int
    text: str

    def __str__(self) -> str:
        return (
            f"{self.path}:{self.line}: unwrap in a lazily built doctest "
            f"message: {self.text} (use error_of(), see error_of.hpp)"
        )


def blank_comments_and_strings(src: str) -> str:
    """``src`` with comments and string / char literals blanked out.

    Newlines and lengths are kept, so offsets and line numbers still match.
    """
    out = list(src)
    i, n = 0, len(src)

    def blank(a: int, b: int) -> None:
        for k in range(a, b):
            if out[k] != "\n":
                out[k] = " "

    while i < n:
        c = src[i]
        if src.startswith("//", i):
            j = src.find("\n", i)
            j = n if j < 0 else j
            blank(i, j)
            i = j
        elif src.startswith("/*", i):
            j = src.find("*/", i + 2)
            j = n if j < 0 else j + 2
            blank(i, j)
            i = j
        elif c == "R" and src.startswith('R"', i):
            m = re.match(r'R"([^ ()\\\t\n]{0,16})\(', src[i:])
            if m is None:
                i += 1
                continue
            end = src.find(")" + m.group(1) + '"', i + m.end())
            j = n if end < 0 else end + len(m.group(1)) + 2
            blank(i + 1, j)
            i = j
        elif c in "\"'":
            if c == "'" and i > 0 and src[i - 1].isalnum():
                i += 1  # digit separator: 1'000
                continue
            j = i + 1
            while j < n and src[j] != c and src[j] != "\n":
                j += 2 if src[j] == "\\" else 1
            blank(i + 1, min(j, n))
            i = j + 1
        else:
            i += 1
    return "".join(out)


def split_args(code: str, open_paren: int) -> tuple[list[tuple[int, str]], int]:
    """Top-level arguments of the call whose ``(`` is at ``open_paren``.

    Returns ``([(offset, text), ...], index after the closing paren)``.
    """
    depth = 0
    args: list[tuple[int, str]] = []
    start = open_paren + 1
    for k in range(open_paren, len(code)):
        ch = code[k]
        if ch in "([{":
            depth += 1
        elif ch in ")]}":
            depth -= 1
            if depth == 0:
                args.append((start, code[start:k]))
                return args, k + 1
        elif ch == "," and depth == 1:
            args.append((start, code[start:k]))
            start = k + 1
    return args, len(code)


def scan_source(path: Path, src: str) -> Iterator[Finding]:
    """Every flagged message argument of one C++ source."""
    code = blank_comments_and_strings(src)
    lines = src.splitlines()
    for regex, last_only in ((MESSAGE_MACROS, True), (CAPTURE_MACROS, False)):
        for m in regex.finditer(code):
            args, _ = split_args(code, m.end() - 1)
            if last_only:
                args = args[-1:] if len(args) >= 2 else []
            for offset, text in args:
                hit = UNWRAP.search(text)
                if hit is None:
                    continue
                line = code.count("\n", 0, offset + hit.start()) + 1
                first = code.count("\n", 0, m.start()) + 1
                span = lines[
                    max(first - 2, 0) : code.count("\n", 0, offset + len(text)) + 1
                ]
                if any(EXEMPT in s for s in span):
                    continue
                yield Finding(path, line, " ".join(text.split()))


def iter_sources(paths: list[Path]) -> Iterator[Path]:
    """The C++ files named, or found under the directories named."""
    for p in paths:
        if p.is_dir():
            yield from sorted(
                f for f in p.rglob("*") if f.suffix in (".cpp", ".hpp", ".h")
            )
        else:
            yield p


def main(argv: list[str] | None = None) -> int:
    """Command-line entry point; 0 clean, 1 findings, 2 bad usage."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "paths",
        nargs="*",
        type=Path,
        default=[Path(__file__).resolve().parents[1] / "test" / "source"],
    )
    args = parser.parse_args(argv)
    findings: list[Finding] = []
    for path in iter_sources(args.paths):
        try:
            src = path.read_text(encoding="utf-8")
        except OSError as exc:
            print(f"{path}: {exc}", file=sys.stderr)
            return 2
        findings.extend(scan_source(path, src))
    for f in findings:
        print(f)
    return 1 if findings else 0


if __name__ == "__main__":
    sys.exit(main())
