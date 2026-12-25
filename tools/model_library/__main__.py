# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""CLI of tools.model_library (see the package docstring)."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from . import autolayout, check, docs, split
from .paths import CATALOG


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m tools.model_library",
        description="Build and check the gtopt-dynamics model library.",
    )
    sub = parser.add_subparsers(dest="cmd", required=True)
    p_split = sub.add_parser(
        "split", help="write library files from a gtopt_dyn --dump-models output"
    )
    p_split.add_argument("dump", type=Path)
    p_layout = sub.add_parser("layout", help="place blocks without a position (dot)")
    p_layout.add_argument(
        "--force", action="store_true", help="re-place every block, hand-tuned ones too"
    )
    p_layout.add_argument("models", nargs="*", help="model names (default: all)")
    sub.add_parser("check", help="layout, drawing and meta of the library")
    sub.add_parser("docs", help="catalog, READMEs, model pages, diagrams, index")
    p_search = sub.add_parser(
        "search", help="list and filter the catalog (name, role, package, kernel, text)"
    )
    p_search.add_argument("text", nargs="?", help="substring of name / description")
    p_search.add_argument("--role", help="registry role (exciter, governor, ...)")
    p_search.add_argument("--package", help="library package (Controls/ES, ...)")
    p_search.add_argument("--kernel", help="a block kernel the model uses")
    p_search.add_argument("--target", help="machine | converter")
    args = parser.parse_args(argv)

    if args.cmd == "split":
        for path in split.split(args.dump):
            print(path)
        return 0
    if args.cmd == "layout":
        for path in docs.library_files():
            model = split.read_model_file(path)
            if args.models and model["model"] not in args.models:
                continue
            if autolayout.place(model, force=args.force):
                split.write_model_file(path, model)
                print(path)
        return 0
    if args.cmd == "check":
        found = check.check_all()
        for line in found:
            print(line, file=sys.stderr)
        return 1 if found else 0
    if args.cmd == "search":
        if not CATALOG.exists():
            print("no catalog: run `python -m tools.model_library docs` first",
                  file=sys.stderr)
            return 1
        records = json.loads(CATALOG.read_text(encoding="utf-8"))
        for rec in records:
            haystack = " ".join(
                [rec["name"], rec["psse"], rec["wecc"], rec.get("description", "")]
            ).lower()
            if args.text and args.text.lower() not in haystack:
                continue
            if args.role and rec["role"] != args.role:
                continue
            if args.package and rec["package"] != args.package:
                continue
            if args.kernel and args.kernel not in rec.get("kernels", []):
                continue
            if args.target and rec.get("target", "machine") != args.target:
                continue
            print(f"{rec['name']:<10} {rec['package']:<18} "
                  f"{rec['psse']:<14} {rec.get('description', '')}")
        return 0
    for path in docs.generate():
        print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
