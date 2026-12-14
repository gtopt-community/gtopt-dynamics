# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""CLI of tools.draw_models.

    python -m tools.draw_models model.json -o model.svg
    python -m tools.draw_models base.json derived.json --model gen_u1 -o u1.svg
    python -m tools.draw_models unit.json --model unit --expand avr1 \
        --expand-all -o unit.svg

With one model in the input files the output name defaults to
``<file-stem>.svg``; with several, ``--model`` selects one (``--list``
prints the available names).  Model instances draw as collapsed boxes;
``--expand <instance>`` (repeatable, ids of any depth like ``u$avr1``)
opens them over the submodel's own layout, ``--expand-all`` opens every
instance.  Unknown expand names are a load error listing the available
instance ids.  Input files merge into one model set (a derived model's
base may live in another input file, like the C++ loader's multi-file
loads).  Errors are load errors: they name the model and the reason,
and exit 2.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from . import ModelError, load_files, render_svg


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m tools.draw_models",
        description="Draw a models.json block diagram as SVG.",
    )
    parser.add_argument(
        "files",
        nargs="+",
        type=Path,
        help="models.json file(s): one model set, bases may span files",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        help="output SVG (default: <file-stem>.svg next to the input; "
        "'-' writes stdout)",
    )
    parser.add_argument(
        "--model",
        help="which model to draw (required when the set holds more than one)",
    )
    parser.add_argument(
        "--list",
        action="store_true",
        help="list the model names and exit",
    )
    parser.add_argument(
        "--expand",
        action="append",
        default=[],
        metavar="INSTANCE",
        help="draw this instance expanded (repeatable; ids of any depth "
        "like 'u$avr1')",
    )
    parser.add_argument(
        "--expand-all",
        action="store_true",
        help="draw every instance expanded",
    )
    args = parser.parse_args(argv)

    try:
        doc = load_files(args.files)
    except ModelError as e:
        print(f"draw_models: {e}", file=sys.stderr)
        return 2

    if args.list:
        for name in doc.names():
            print(name)
        return 0

    names = doc.names()
    if args.model:
        if args.model not in doc.models:
            print(
                f"draw_models: model {args.model!r} is not loaded "
                f"(have: {', '.join(names)})",
                file=sys.stderr,
            )
            return 2
        name = args.model
    elif len(names) == 1:
        name = names[0]
    else:
        print(
            "draw_models: the input holds more than one model; "
            f"pick one with --model (have: {', '.join(names)})",
            file=sys.stderr,
        )
        return 2

    expand = tuple(["all"] if args.expand_all else args.expand)
    try:
        svg = render_svg(doc.models[name], doc=doc, expand=expand or ())
    except ModelError as e:
        print(f"draw_models: {e}", file=sys.stderr)
        return 2
    if args.output is None or str(args.output) == "-":
        if args.output is None:
            out = args.files[0].with_suffix(".svg")
            out.write_text(svg, encoding="utf-8")
            print(out)
        else:
            sys.stdout.write(svg)
        return 0
    args.output.write_text(svg, encoding="utf-8")
    print(args.output)
    return 0


if __name__ == "__main__":
    sys.exit(main())
