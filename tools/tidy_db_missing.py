#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Print the source files that a compile DB has no entry for.

run-clang-tidy silently skips a requested file that is not in
compile_commands.json (a stale DB made a "clean" run check 7 of 20 files),
so tools/run_tidy.sh asks this script first.  A DB entry is matched the way
run-clang-tidy matches it: ``abspath(directory / file)``.

    tools/tidy_db_missing.py COMPILE_COMMANDS.json FILE ...

Prints every FILE (as ``abspath``) absent from the DB, one per line, and
exits 0; exits 2 when the DB cannot be read or is not a list of entries.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path


def db_files(db_json: Path) -> set[str]:
    """The absolute file paths of the entries of a compile DB."""
    with db_json.open(encoding="utf-8") as fh:
        entries = json.load(fh)
    if not isinstance(entries, list):
        raise ValueError(f"{db_json}: not a list of compile commands")
    out: set[str] = set()
    for e in entries:
        if not isinstance(e, dict) or not isinstance(e.get("file"), str):
            raise ValueError(f"{db_json}: an entry without a 'file': {e!r}")
        directory = e.get("directory", "")
        out.add(os.path.abspath(os.path.join(str(directory), e["file"])))
    return out


def missing(db_json: Path, files: list[str]) -> list[str]:
    """``files`` (as abspath, in order, deduplicated) absent from the DB."""
    have = db_files(db_json)
    seen: set[str] = set()
    out: list[str] = []
    for f in files:
        a = os.path.abspath(f)
        if a not in have and a not in seen:
            seen.add(a)
            out.append(a)
    return out


def main(argv: list[str] | None = None) -> int:
    """Command-line entry point."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("db", type=Path, help="compile_commands.json")
    parser.add_argument("files", nargs="*")
    args = parser.parse_args(argv)
    try:
        absent = missing(args.db, args.files)
    except (OSError, ValueError) as exc:
        print(f"tidy_db_missing: {exc}", file=sys.stderr)
        return 2
    for f in absent:
        print(f)
    return 0


if __name__ == "__main__":
    sys.exit(main())
