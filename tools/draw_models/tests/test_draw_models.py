# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Tests of tools.draw_models: the icon registry, the derivation /
layout resolution (mirroring the C++ loader), and the SVG rendering,
including the committed reference SVG of the example models."""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO))

from tools.draw_models import (  # noqa: E402
    ICONS,
    MAX_DERIVATION_DEPTH,
    NAMED_COLORS,
    ModelError,
    load_files,
    render_svg,
)

EXAMPLES = REPO / "examples" / "models"

REQUIRED_ICONS = {
    "machine_round", "machine_salient", "machine_cls", "turbine_steam",
    "turbine_hydro", "turbine_gas", "turbine_wind", "governor", "exciter",
    "avr", "pss", "bus", "line", "transformer", "breaker", "load", "motor",
    "svc", "inverter", "battery", "solar", "generic",
}

MINI = """
{
  "format": "gtopt-stab-models/1",
  "model_array": [
    {
      "model": "mini", "reference": "t",
      "inputs": [{"id": "u", "endpoint": "machine.vt"}],
      "outputs": [{"id": "y", "endpoint": "slot.exciter.vs"}],
      "blocks": [
        {"id": "g", "kernel": "gain", "params": {"k": 1}},
        {"id": "s", "kernel": "sum", "signs": "+", "state": "ys"}
      ],
      "edges": [
        {"from": "u", "to": "g.in"},
        {"from": "g.out", "to": "s.in"},
        {"from": "s.out", "to": "y"}
      ],
      "layout": {
        "canvas": {"w": 400, "h": 200, "grid": 20},
        "blocks": [
          {"id": "g", "x": 100, "y": 80, "icon": "generic", "color": "blue"},
          {"id": "s", "x": 240, "y": 80, "icon": "motor", "color": "#a0a0a0"}
        ],
        "edges": [
          {"from": "g.out", "to": "s.in", "points": [{"x": 210, "y": 100}],
           "label": "e"}
        ]
      }
    }
  ]
}
"""


def write(tmp_path: Path, text: str) -> Path:
    path = tmp_path / "models.json"
    path.write_text(text, encoding="utf-8")
    return path


def test_registry_has_every_canonical_icon() -> None:
    assert set(ICONS) == REQUIRED_ICONS
    assert "generic" in ICONS
    for key, markup in ICONS.items():
        assert markup.strip(), key


def test_named_palette_covers_the_loader_names() -> None:
    # keep in sync with k_named_colors in source/models/model_loader.cpp
    assert set(NAMED_COLORS) == {
        "red", "orange", "yellow", "green", "cyan", "blue", "purple",
        "magenta", "gray", "black", "white",
    }


def test_every_icon_renders_without_unknown_note(tmp_path: Path) -> None:
    keys = sorted(ICONS)
    blocks = [
        f'{{"id": "b{i}", "kernel": "gain", "params": {{"k": {i + 1}}}}}'
        for i, _ in enumerate(keys)
    ]
    layout = ", ".join(
        f'{{"id": "b{i}", "x": {20 + (i % 6) * 110}, '
        f'"y": {60 + (i // 6) * 90}, "icon": "{key}"}}'
        for i, key in enumerate(keys)
    )
    text = f"""
    {{
      "format": "gtopt-stab-models/1",
      "model_array": [{{
        "model": "icons", "reference": "t",
        "blocks": [{", ".join(blocks)}],
        "edges": [{", ".join(
            f'{{"from": "b{i}.out", "to": "b{i}.in"}}' for i in range(len(keys)))}],
        "layout": {{"blocks": [{layout}]}}
      }}]
    }}
    """
    doc = load_files([write(tmp_path, text)])
    svg = render_svg(doc.models["icons"])
    assert "unknown icons" not in svg
    assert svg.count('class="glyph"') == len(ICONS)


def test_unknown_icon_falls_back_and_is_listed(tmp_path: Path) -> None:
    text = MINI.replace(
        '"icon": "motor"', '"icon": "pump"',
    )
    doc = load_files([write(tmp_path, text)])
    svg = render_svg(doc.models["mini"])
    assert "unknown icons (drawn as generic): pump" in svg


def test_derivation_resolves_overrides_and_layout(tmp_path: Path) -> None:
    text = MINI.replace(
        '  ]\n}\n',
        ''',
    {
      "model": "mini_der",
      "base": "mini",
      "param_overrides": {"g": {"k": 2}},
      "layout": {"blocks": [{"id": "g", "x": 120, "color": "red"}]}
    }
  ]
}
''',
    )
    doc = load_files([write(tmp_path, text)])
    der = doc.models["mini_der"]
    g = next(b for b in der.model["blocks"] if b["id"] == "g")
    assert g["params"]["k"] == 2  # overridden
    blocks = {b["id"]: b for b in der.model["layout"]["blocks"]}
    assert blocks["g"]["x"] == 120  # overridden
    assert blocks["g"]["color"] == "red"  # overridden
    assert blocks["g"]["y"] == 80  # inherited
    assert blocks["s"]["icon"] == "motor"  # untouched entries inherit


def test_cycle_and_unknown_base_are_errors(tmp_path: Path) -> None:
    cycle = """
    {"format": "gtopt-stab-models/1", "model_array": [
      {"model": "a", "base": "b"}, {"model": "b", "base": "a"}]}
    """
    with pytest.raises(ModelError, match="derivation cycle: a -> b -> a"):
        load_files([write(tmp_path, cycle)])
    missing = """
    {"format": "gtopt-stab-models/1", "model_array": [
      {"model": "a", "base": "nosuch"}]}
    """
    with pytest.raises(ModelError, match="unknown base model 'nosuch'"):
        load_files([write(tmp_path, missing)])


def test_depth_cap(tmp_path: Path) -> None:
    defs = [
        """
      {"model": "m0", "reference": "t",
       "blocks": [{"id": "g", "kernel": "gain", "params": {"k": 1}}],
       "edges": []}""",
    ]
    for i in range(1, MAX_DERIVATION_DEPTH + 2):
        defs.append(
            f'{{"model": "m{i}", "base": "m{i - 1}", '
            f'"param_overrides": {{"g": {{"k": {i}}}}}}}'
        )
    text = ('{"format": "gtopt-stab-models/1", "model_array": ['
            + ", ".join(defs) + "]}")
    with pytest.raises(ModelError, match="derivation chain too deep"):
        load_files([write(tmp_path, text)])


def test_render_smoke(tmp_path: Path) -> None:
    doc = load_files([EXAMPLES / "sexs.json"])
    svg = render_svg(doc.models["sexs"])
    assert svg.startswith("<svg") and svg.rstrip().endswith("</svg>")
    # one wire per edge (6), an arrowhead marker, the three box rects,
    # the model title and the edge label
    assert svg.count('class="wire"') == 6
    assert 'id="arrowhead"' in svg
    assert 'font-weight="bold">sexs</text>' in svg
    assert ">ve</text>" in svg
    assert 'stroke="#2ca02c"' in svg  # the exciter box, color applied


def test_family_example_derived_renders_inherited_layout(tmp_path: Path) -> None:
    doc = load_files([EXAMPLES / "tgov1_family.json"])
    u2 = doc.models["tgov1_andina_u2"]
    droop = next(
        b for b in u2.model["layout"]["blocks"] if b["id"] == "droop"
    )
    assert droop["x"] == 180  # its own override
    assert droop["y"] == 52  # merged
    assert droop["color"] == "red"  # merged
    base_droop = next(
        b for b in doc.models["tgov1"].model["layout"]["blocks"]
        if b["id"] == "droop"
    )
    assert base_droop["y"] == 60  # the base is untouched
    assert doc.models["tgov1_andina_u1"].depth == 1
    svg_u1 = render_svg(doc.models["tgov1_andina_u1"])
    assert 'x="180" y="60"' not in svg_u1  # placement is translate-based
    assert 'translate(180 60)' in svg_u1  # u1 inherits the base position
    svg_u2 = render_svg(u2)
    assert 'translate(180 52)' in svg_u2  # u2's own position


def test_example_sexs_matches_the_reference_svg() -> None:
    reference = EXAMPLES / "sexs.svg"
    svg = render_svg(load_files([EXAMPLES / "sexs.json"]).models["sexs"])
    if os.environ.get("DRAW_MODELS_REGEN") == "1":
        reference.write_text(svg, encoding="utf-8")
    assert svg == reference.read_text(encoding="utf-8")


def run_cli(*args: str, cwd: Path | None = None) -> subprocess.CompletedProcess:
    return subprocess.run(
        [sys.executable, "-m", "tools.draw_models", *args],
        capture_output=True,
        text=True,
        cwd=cwd or REPO,
    )


def test_cli_draws_and_lists(tmp_path: Path) -> None:
    out = tmp_path / "sexs.svg"
    r = run_cli(str(EXAMPLES / "sexs.json"), "-o", str(out))
    assert r.returncode == 0, r.stderr
    assert out.read_text(encoding="utf-8").startswith("<svg")

    r = run_cli(str(EXAMPLES / "tgov1_family.json"), "--list")
    assert r.returncode == 0
    assert "tgov1_andina_u2" in r.stdout


def test_cli_requires_model_when_several(tmp_path: Path) -> None:
    r = run_cli(str(EXAMPLES / "tgov1_family.json"), "-o", str(tmp_path / "x.svg"))
    assert r.returncode == 2
    assert "--model" in r.stderr
    r = run_cli(
        str(EXAMPLES / "tgov1_family.json"),
        "--model",
        "nosuch",
        "-o",
        str(tmp_path / "x.svg"),
    )
    assert r.returncode == 2
    assert "not loaded" in r.stderr


def test_cli_rejects_a_bad_file(tmp_path: Path) -> None:
    bad = tmp_path / "bad.json"
    bad.write_text('{"format": "gtopt-stab-models/9", "model_array": []}')
    r = run_cli(str(bad))
    assert r.returncode == 2
    assert "unsupported format" in r.stderr


# ---- derived extensions (the C++ loader may now extend a base) ---------


def test_derived_extension_adds_blocks_edges_signals(tmp_path: Path) -> None:
    text = MINI.replace(
        '  ]\n}\n',
        ''',
    {
      "model": "mini_ext",
      "base": "mini",
      "param_overrides": {"g": {"k": 2}},
      "blocks": [
        {"id": "aux", "kernel": "sum", "signs": "++"},
        {"id": "g2", "kernel": "gain", "params": {"k": 4}}
      ],
      "outputs": [{"id": "y2", "endpoint": "slot.meter.aux"}],
      "edges": [
        {"from": "u", "to": "aux.in"},
        {"from": "g.out", "to": "aux.in2"},
        {"from": "g2.out", "to": "y2"},
        {"from": "u", "to": "g2.in"}
      ]
    }
  ]
}
''',
    )
    doc = load_files([write(tmp_path, text)])
    ext = doc.models["mini_ext"]
    ids = [b["id"] for b in ext.model["blocks"]]
    assert ids == ["g", "s", "aux", "g2"]  # the base's, then the added
    g = next(b for b in ext.model["blocks"] if b["id"] == "g")
    assert g["params"]["k"] == 2  # overrides apply to inherited blocks
    out_ids = [s["id"] for s in ext.model["outputs"]]
    assert out_ids == ["y", "y2"]


def test_derived_extension_collisions_are_errors(tmp_path: Path) -> None:
    text = MINI.replace(
        '  ]\n}\n',
        ''',
    {"model": "m1", "base": "mini",
     "blocks": [{"id": "g", "kernel": "gain"}]}
  ]
}
''',
    )
    with pytest.raises(ModelError, match="block 'g' is already declared"):
        load_files([write(tmp_path, text)])
    text = MINI.replace(
        '  ]\n}\n',
        ''',
    {"model": "m2", "base": "mini",
     "edges": [{"from": "u", "to": "g.in"}]}
  ]
}
''',
    )
    with pytest.raises(ModelError, match="already declared by the base"):
        load_files([write(tmp_path, text)])


# ---- instances: collapsed by default, --expand opens them ---------------


SUB_AND_TOP = """
{
  "format": "gtopt-stab-models/1",
  "model_array": [
    {
      "model": "sub", "reference": "t",
      "inputs": [{"id": "u", "endpoint": "machine.vt"}],
      "outputs": [{"id": "y", "endpoint": "slot.exciter.vs"}],
      "blocks": [
        {"id": "g", "kernel": "gain", "params": {"k": 1}},
        {"id": "s", "kernel": "sum", "signs": "+", "state": "ys"}
      ],
      "edges": [
        {"from": "u", "to": "g.in"},
        {"from": "g.out", "to": "s.in"},
        {"from": "s.out", "to": "y"}
      ],
      "layout": {
        "canvas": {"w": 400, "h": 200, "grid": 20},
        "blocks": [
          {"id": "g", "x": 40, "y": 40, "icon": "generic"},
          {"id": "s", "x": 200, "y": 40, "icon": "motor"}
        ]
      }
    },
    {
      "model": "top", "reference": "t",
      "inputs": [{"id": "u", "endpoint": "machine.vt"}],
      "outputs": [{"id": "y", "endpoint": "slot.exciter.vs"}],
      "instances": [
        {"id": "a1", "model": "sub", "params": {"g": {"k": 2}}},
        {"id": "a2", "model": "sub"}
      ],
      "edges": [
        {"from": "u", "to": "a1.u"},
        {"from": "a1.y", "to": "a2.u"},
        {"from": "a2.y", "to": "y"}
      ],
      "layout": {
        "canvas": {"w": 640, "h": 320, "grid": 20},
        "blocks": [
          {"id": "a1", "x": 120, "y": 100, "w": 120, "h": 90,
           "icon": "avr", "label": "sub 1", "color": "green"},
          {"id": "a2", "x": 380, "y": 100, "icon": "pss"}
        ]
      }
    }
  ]
}
"""


def test_instance_collapsed_by_default_with_its_layout_entry(
    tmp_path: Path,
) -> None:
    doc = load_files([write(tmp_path, SUB_AND_TOP)])
    svg = render_svg(doc.models["top"])
    # two instance boxes, no internal block of the submodel
    assert svg.count('class="glyph"') == 2
    assert ">sub 1</text>" in svg  # the a1 label
    assert "translate(120 100)" in svg  # a1 at its layout entry
    assert "translate(380 100)" in svg  # a2 at its
    # the per-instance override is applied in the resolved def
    sub1 = doc.models["top"].model["instances"][0]
    assert sub1["params"] == {"g": {"k": 2}}


def test_expand_draws_the_submodel_layout_inside_the_box(
    tmp_path: Path,
) -> None:
    doc = load_files([write(tmp_path, SUB_AND_TOP)])
    svg = render_svg(doc.models["top"], doc=doc, expand=("a1",))
    # a1's two internal blocks join a2's collapsed box: 3 glyphs, and
    # one more wire (the submodel's internal g -> s)
    assert svg.count('class="glyph"') == 3
    assert svg.count('class="wire"') == 4
    # nested coordinates: the box corner (120,100) + the sub-layout (40,40)
    assert "translate(160 140)" in svg
    assert "translate(320 140)" in svg
    assert ">sub</text>" in svg  # the frame subtitle names the model
    # a fully collapsed twin has none of that
    twin = render_svg(doc.models["top"])
    assert "translate(160 140)" not in twin


def test_expand_all_and_nested_instances(tmp_path: Path) -> None:
    text = SUB_AND_TOP.replace(
        '  ]\n}\n',
        ''',
    {
      "model": "top2", "reference": "t",
      "inputs": [{"id": "u", "endpoint": "machine.vt"}],
      "outputs": [{"id": "y", "endpoint": "slot.exciter.vs"}],
      "instances": [{"id": "w1", "model": "top"}],
      "edges": [{"from": "u", "to": "w1.u"}, {"from": "w1.y", "to": "y"}]
    }
  ]
}
''',
    )
    doc = load_files([write(tmp_path, text)])
    svg = render_svg(doc.models["top2"], doc=doc, expand=("all",))
    # every sub block of both levels is visible
    assert svg.count('class="glyph"') == 4
    assert svg.count('class="wire"') == 5
    # expanding a nested instance opens its ancestors
    nested = render_svg(doc.models["top2"], doc=doc, expand=("w1$a1",))
    assert nested.count('class="glyph"') == 3  # a1's two + a2's box


def test_expand_unknown_names_list_the_available(tmp_path: Path) -> None:
    doc = load_files([write(tmp_path, SUB_AND_TOP)])
    with pytest.raises(ModelError, match="has no instance 'nope'"):
        render_svg(doc.models["top"], doc=doc, expand=("nope",))
    r = run_cli(
        str(write(tmp_path, SUB_AND_TOP)),
        "--model", "top", "--expand", "nope", "-o", str(tmp_path / "x.svg"),
    )
    assert r.returncode == 2
    assert "have: a1, a2" in r.stderr


def test_expand_cli_flag(tmp_path: Path) -> None:
    out = tmp_path / "top.svg"
    r = run_cli(
        str(write(tmp_path, SUB_AND_TOP)),
        "--model", "top", "--expand", "a1", "--expand", "a2",
        "-o", str(out),
    )
    assert r.returncode == 0, r.stderr
    svg = out.read_text(encoding="utf-8")
    assert svg.count('class="glyph"') == 4  # everything open
    r = run_cli(
        str(write(tmp_path, SUB_AND_TOP)),
        "--model", "top", "--expand-all", "-o", str(out),
    )
    assert r.returncode == 0, r.stderr
    assert out.read_text(encoding="utf-8").count('class="glyph"') == 4


def test_flatten_mirrors_loader_errors(tmp_path: Path) -> None:
    # unknown instance model
    bad = SUB_AND_TOP.replace(
        '{"id": "a1", "model": "sub", "params": {"g": {"k": 2}}},',
        '{"id": "a1", "model": "nosuch"},',
    )
    doc = load_files([write(tmp_path, bad)])
    with pytest.raises(ModelError, match="unknown model 'nosuch'"):
        render_svg(doc.models["top"], doc=doc, expand=("a1",))
    # unknown port (the C++ loader rejects it at load; the exporter,
    # which only renders, rejects it when it must resolve the port)
    badport = SUB_AND_TOP.replace('"to": "a1.u"', '"to": "a1.uu"')
    doc = load_files([write(tmp_path, badport)])
    with pytest.raises(ModelError, match="has no input port 'uu'"):
        render_svg(doc.models["top"], doc=doc, expand=("a1",))
    # a self-instantiating model recurses into the depth cap
    cyclic = """
    {"format": "gtopt-stab-models/1", "model_array": [
      {"model": "a", "reference": "t",
       "instances": [{"id": "x", "model": "a"}]}]}
    """
    doc = load_files([write(tmp_path, cyclic)])
    with pytest.raises(ModelError, match="instance nesting too deep"):
        render_svg(doc.models["a"], doc=doc, expand=("x",))


def test_example_unit_andina_matches_the_reference_svgs() -> None:
    """The composition example renders byte-stable, collapsed and
    expanded (--expand-all); regenerate with DRAW_MODELS_REGEN=1."""
    doc = load_files([EXAMPLES / "unit_andina.json"])
    cases = [
        ("unit_andina.svg", ()),
        ("unit_andina_expanded.svg", ("all",)),
    ]
    for filename, expand in cases:
        reference = EXAMPLES / filename
        svg = render_svg(
            doc.models["unit_andina"], doc=doc, expand=expand
        )
        if os.environ.get("DRAW_MODELS_REGEN") == "1":
            reference.write_text(svg, encoding="utf-8")
        assert svg == reference.read_text(encoding="utf-8"), filename
