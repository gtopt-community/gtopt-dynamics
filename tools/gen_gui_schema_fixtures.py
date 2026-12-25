# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Regenerate (or check) the GUI's JSON Schema test fixtures.

``gui/web/src/schema/__fixtures__/{dynamic,network}.schema.json`` are what
the GUI server answers on ``/api/schema/{document}``: ``json_schema`` of
the committed registry ``schema/registry.json`` (itself
``gtopt_dyn --dump-schema``, checked by the C++ test "Committed
schema/registry.json matches the contracts"), dumped with one-space
indent and a final newline.  The web tests (vitest) read them.

  python tools/gen_gui_schema_fixtures.py            # rewrite them
  python tools/gen_gui_schema_fixtures.py --check    # rc 1 when stale

Needs the GUI server's dependencies (gui/server: pydantic, jsonschema).
gui/server/tests/test_schema.py::test_gui_fixtures_match_registry runs the
check.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
REGISTRY = REPO / "schema" / "registry.json"
FIXTURES = REPO / "gui" / "web" / "src" / "schema" / "__fixtures__"
DOCUMENTS = ("dynamic", "network")


def render(registry: Path = REGISTRY) -> dict[str, str]:
    """File name -> text of every fixture, from ``registry``."""
    sys.path.insert(0, str(REPO / "gui" / "server"))
    try:
        # pylint: disable=import-outside-toplevel
        from stabgui.schema import json_schema, registry_from_text
    finally:
        sys.path.pop(0)
    reg = registry_from_text(registry.read_text(encoding="utf-8"), str(registry))
    return {
        f"{name}.schema.json": json.dumps(json_schema(reg.document(name)), indent=1)
        + "\n"
        for name in DOCUMENTS
    }


def stale(fixtures: Path = FIXTURES, registry: Path = REGISTRY) -> list[str]:
    """Fixture files that differ from the registry (or are missing)."""
    out = []
    for name, text in render(registry).items():
        path = fixtures / name
        if not path.exists() or path.read_text(encoding="utf-8") != text:
            out.append(name)
    return out


def main(argv: list[str] | None = None) -> int:
    """Command line entry point."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="only compare")
    ap.add_argument("--registry", type=Path, default=REGISTRY)
    ap.add_argument("--fixtures", type=Path, default=FIXTURES)
    args = ap.parse_args(argv)
    if args.check:
        bad = stale(args.fixtures, args.registry)
        for name in bad:
            print(f"stale: {args.fixtures / name}", file=sys.stderr)
        if bad:
            print(
                "regenerate: python tools/gen_gui_schema_fixtures.py",
                file=sys.stderr,
            )
        return 1 if bad else 0
    for name, text in render(args.registry).items():
        (args.fixtures / name).write_text(text, encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
