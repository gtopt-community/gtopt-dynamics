# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""The generated part of the library: catalog, model pages, diagrams.

- ``library/catalog.json``: one record per dynamic model of the schema
  registry: package, kind (``graph``: a library models.json file;
  ``native``: a hand-written DAE), names (PSS/E, WECC, OpenIPSL),
  validation label, and the coverage found in the repository (case
  side-cars using it, cases with reference traces, test files naming
  it, its library file, page and diagram);
- ``docs/library/<Package>/<model>.md`` and ``<model>.svg``: the page
  (OpenIPSL-style: diagram, signals, parameter table with units and
  defaults, PSS/E / OpenIPSL parameter mapping, validation cases,
  reference) and the block diagram drawn from the library file;
- ``docs/library/index.md``: the catalogue table with the coverage.

Everything is deterministic (sorted, no dates), so the committed copies
are checked current by a test.  The coverage scan is a text search for
the model's ``<name>_array`` key in the case side-cars and for its name
in the tests: a lookup, not a parse.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any

from .check import render
from .paths import (
    CASES,
    DOCS,
    LIBRARY,
    MODELS,
    NON_MODEL_ROLES,
    REGISTRY,
    REPO,
    TESTS,
    WECC_NAME,
    model_file,
    package_of,
    psse_name,
)
from .split import read_model_file

#: Validation labels (docs/dyn-json.md "Validation labels") as shown.
VALIDATION_TEXT = {
    "pss_e-verified": "PSS/E traces (verified)",
    "openipsl-verified": "OpenIPSL VerifiedModel (PSS/E-checked), OpenModelica run",
    "openipsl-unverified": "OpenIPSL model without the PSS/E check",
    "psd-only": "PowerSimulationsDynamics.jl only",
    "andes": "ANDES 2.0",
    "dynawo": "Dynawo (RTE)",
    "analytic": "analytic transfer function",
    "reduction-only": "exact reduction to a validated model",
    "": "no external reference yet",
}


def _openipsl_maps() -> dict[str, Any]:
    """OpenIPSL class and parameter map per side-car array (the
    exporter's tables, python/gtopt_stability_openipsl/_mapping.py)."""
    sys.path.insert(0, str(REPO / "python"))
    try:
        from gtopt_stability_openipsl import _mapping
    except ImportError:
        return {}
    finally:
        sys.path.pop(0)
    out: dict[str, Any] = {}
    for table in (_mapping.EXCITERS, _mapping.GOVERNORS, _mapping.STABILISERS):
        out.update(table)
    return out


def _registry_models(registry: Path = REGISTRY) -> list[dict[str, Any]]:
    reg = json.loads(registry.read_text(encoding="utf-8"))
    for doc in reg["documents"]:
        if doc["name"] == "dynamic":
            return [m for m in doc["models"] if m.get("role") not in NON_MODEL_ROLES]
    return []


def _texts(paths: list[Path]) -> dict[Path, str]:
    return {p: p.read_text(encoding="utf-8", errors="replace") for p in paths}


def _rel(path: Path) -> str:
    return path.relative_to(REPO).as_posix()


def catalog(registry: Path = REGISTRY) -> list[dict[str, Any]]:
    """The catalogue records, sorted by package and name."""
    sidecars = _texts(sorted(CASES.rglob("*.dyn.json")))
    tests = _texts(sorted(TESTS.glob("*.cpp")))
    oipsl = _openipsl_maps()
    records = []
    for m in _registry_models(registry):
        name = m["name"]
        package = package_of(m.get("role", ""))
        key = f'"{name}_array"'
        cases = sorted({_rel(p.parent) for p, t in sidecars.items() if key in t})
        traced = sorted(c for c in cases if (REPO / c / "reference").is_dir())
        upper = name.upper()
        test_files = sorted(
            p.name for p, t in tests.items() if key in t or f"{upper}:" in t
        )
        lib = model_file(package, name)
        omap = oipsl.get(f"{name}_array")
        definition = read_model_file(lib) if lib.exists() else None
        meta = (definition or {}).get("meta", {})
        rec = {
            "name": name,
            "package": package,
            "role": m.get("role", ""),
            "kind": "graph" if lib.exists() else "native",
            "psse": psse_name(name),
            "wecc": WECC_NAME.get(name, ""),
            "openipsl": omap.cls if omap is not None else "",
            "description": meta.get("description", m.get("description", "")),
            "validation": meta.get("validation", m.get("validation", "")),
            "authors": meta.get("authors", []),
            "references": meta.get("references", []),
            "updated": meta.get("updated", ""),
            "definition": _rel(lib) if lib.exists() else "",
            "readme": (_rel(lib).removesuffix(".json") + ".md")
            if lib.exists()
            else "",
            "page": f"docs/library/{package}/{name}.md",
            "diagram": f"docs/library/{package}/{name}.svg" if lib.exists() else "",
            "cases": cases,
            "reference_cases": traced,
            "tests": test_files,
        }
        if definition is not None:
            rec["target"] = definition.get("target", "machine")
            rec["inputs"] = [s["id"] for s in definition.get("inputs", [])]
            rec["outputs"] = [s["id"] for s in definition.get("outputs", [])]
            rec["kernels"] = sorted(
                {b["kernel"] for b in definition.get("blocks", [])}
            )
        records.append(rec)
    records.sort(key=lambda r: (r["package"], r["name"]))
    return records


def _md_cell(text: Any) -> str:
    return str(text).replace("|", "\\|").replace("\n", " ")


def _table(head: list[str], rows: list[list[Any]]) -> list[str]:
    out = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    out += ["| " + " | ".join(_md_cell(c) for c in r) + " |" for r in rows]
    return out


def _param(value: Any) -> str:
    if isinstance(value, str):
        return f"`{value}`"
    return f"{value:g}" if isinstance(value, float) else str(value)


def _up(rec: dict[str, Any]) -> str:
    """The way from the page of a model back to the repository root."""
    return "../" * rec["page"].count("/")


def page(
    rec: dict[str, Any],
    fields: list[dict[str, Any]],
    model: dict[str, Any] | None,
    omap: Any,
) -> str:
    """The markdown page of one model."""
    name = rec["name"]
    title = rec["psse"] + (f" ({rec['wecc']})" if rec["wecc"] else "")
    lines = [
        "<!-- generated by python -m tools.model_library docs: do not edit -->",
        "",
        f"# {title} — {rec['description']}",
        "",
        f"- **Library name:** `{name}` (side-car array `{name}_array`)",
        f"- **Package:** {rec['package']}",
        f"- **Kind:** {'block graph (models.json)' if model else 'native DAE model'}",
        "- **Validation:** "
        + VALIDATION_TEXT.get(rec["validation"], rec["validation"]),
    ]
    if rec["openipsl"]:
        lines.append(f"- **OpenIPSL class:** `{rec['openipsl']}`")
    if model:
        lines += [
            f"- **Reference:** {model.get('reference', '')}",
            f"- **Definition:** [`{rec['definition']}`]({_up(rec)}{rec['definition']})",
            "",
            "## Block diagram",
            "",
            f"![{name} block diagram]({name}.svg)",
            "",
            "Drawn from the library file: the topology is the model's blocks "
            "and edges, the text in each box is its kernel and parameter "
            "bindings.",
            "",
            "## Signals",
            "",
        ]
        rows = [
            ["in", s["id"], s.get("label", ""), s.get("unit", ""), s["endpoint"]]
            for s in model.get("inputs", [])
        ] + [
            ["out", s["id"], s.get("label", ""), s.get("unit", ""), s["endpoint"]]
            for s in model.get("outputs", [])
        ]
        lines += _table(["dir", "id", "label", "unit", "endpoint"], rows)
        lines += ["", "## Blocks", ""]
        rows = []
        for b in model.get("blocks", []):
            params = ", ".join(
                f"{k} = {_param(v)}" for k, v in (b.get("params") or {}).items()
            )
            lim = (
                f"[{_param(b.get('lim_min'))}, {_param(b.get('lim_max'))}] "
                f"{b.get('limit')}"
                if b.get("limit")
                else ""
            )
            rows.append([b["id"], b["kernel"], params, lim, b.get("state", "")])
        lines += _table(["block", "kernel", "parameters", "limits", "state"], rows)
    lines += ["", "## Parameters", ""]
    oname = {}
    if omap is not None:
        oname = {p.src: p.oipsl for p in omap.params if p.src}
    rows = []
    for f in fields:
        if f["name"] in ("uid", "name", "generator"):
            continue
        default = f.get("default_number", f.get("default_string", ""))
        rows.append(
            [
                f"`{f['name']}`",
                oname.get(f["name"], ""),
                f.get("unit", ""),
                "" if default is None else default,
                "yes" if f.get("required") else "",
                f.get("description", ""),
            ]
        )
    lines += _table(
        ["field", "OpenIPSL", "unit", "default", "required", "description"], rows
    )
    lines += ["", "## Validation cases", ""]
    if rec["cases"]:
        rows = [
            [f"[`{c}`]({_up(rec)}{c})", "yes" if c in rec["reference_cases"] else ""]
            for c in rec["cases"]
        ]
        lines += _table(["case", "reference trace"], rows)
    else:
        lines.append("None yet.")
    lines += ["", "## Tests", ""]
    lines.append(
        ", ".join(f"`{t}`" for t in rec["tests"]) if rec["tests"] else "None yet."
    )
    return "\n".join(lines) + "\n"


def readme(rec: dict[str, Any], model: dict[str, Any] | None) -> str:
    """The per-model README (OpenIPSL style): description, authors,
    references with links, last update and validation.  Written next to
    the library file; generated — do not edit."""
    name = rec["name"]
    lines = [
        "<!-- generated by python -m tools.model_library docs: do not edit -->",
        "",
        f"# {rec['psse']} (`{name}`)",
        "",
        rec["description"],
        "",
        "## Authors",
        "",
    ]
    lines += [f"- {a}" for a in rec.get("authors", [])] or ["- (none recorded)"]
    lines += ["", "## References and sources", ""]
    refs = rec.get("references", [])
    if refs:
        for ref in refs:
            item = ref["title"]
            if ref.get("section"):
                item += f", {ref['section']}"
            if ref.get("url"):
                item = f"[{item}]({ref['url']})"
            lines.append(f"- {item}")
    else:
        lines.append("- (none recorded)")
    lines += [
        "",
        "## Validation",
        "",
        VALIDATION_TEXT.get(rec["validation"], rec["validation"]),
        "",
    ]
    if rec.get("cases"):
        lines.append("Cases: " + ", ".join(f"`{c}`" for c in rec["cases"]) + ".")
        lines.append("")
    lines += [
        f"_Last update: {rec.get('updated', '(unknown)')}. "
        "Generated by `python -m tools.model_library docs` from the "
        "`meta` of the library file (tools/model_library/meta.py)._" ,
        "",
    ]
    return "\n".join(lines)


def index(records: list[dict[str, Any]]) -> str:
    """docs/library/index.md."""
    graphs = sum(1 for r in records if r["kind"] == "graph")
    lines = [
        "<!-- generated by python -m tools.model_library docs: do not edit -->",
        "",
        "# gtopt-dynamics model library",
        "",
        f"{len(records)} dynamic models; {graphs} are block graphs defined "
        "as data (library/models), the rest native DAE models.  Format: "
        "[models-json.md](../models-json.md).  Coverage: side-car cases "
        "using the model, cases with a reference trace, test files naming it.",
        "",
    ]
    rows = []
    for r in records:
        rows.append(
            [
                r["package"],
                f"[{r['psse']}]({r['package']}/{r['name']}.md)",
                r["kind"],
                r["validation"] or "—",
                len(r["cases"]),
                len(r["reference_cases"]),
                len(r["tests"]),
            ]
        )
    lines += _table(
        ["package", "model", "kind", "validation", "cases", "traces", "tests"], rows
    )
    return "\n".join(lines) + "\n"


def generate(
    docs: Path = DOCS, library: Path = LIBRARY, registry: Path = REGISTRY
) -> list[Path]:
    """Write the catalog, every page and diagram and the index; returns
    the files written."""
    records = catalog(registry)
    fields = {m["name"]: m.get("fields", []) for m in _registry_models(registry)}
    oipsl = _openipsl_maps()
    written = []
    cat = library / "catalog.json"
    cat.parent.mkdir(parents=True, exist_ok=True)
    cat.write_text(
        json.dumps(records, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    written.append(cat)
    for rec in records:
        model = None
        if rec["definition"]:
            model = read_model_file(REPO / rec["definition"])
        out = docs / rec["package"] / f"{rec['name']}.md"
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(
            page(
                rec,
                fields.get(rec["name"], []),
                model,
                oipsl.get(f"{rec['name']}_array"),
            ),
            encoding="utf-8",
        )
        written.append(out)
        if model is not None:
            svg = out.with_suffix(".svg")
            svg.write_text(render(model), encoding="utf-8")
            written.append(svg)
            rd = REPO / rec["readme"]
            rd.write_text(readme(rec, model), encoding="utf-8")
            written.append(rd)
    idx = docs / "index.md"
    idx.write_text(index(records), encoding="utf-8")
    written.append(idx)
    return written


def library_files() -> list[Path]:
    """Every library model file."""
    return sorted(MODELS.rglob("*.json"))
