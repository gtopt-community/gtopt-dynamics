# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Parser, trajectory comparison, OpenModelica backend and the CLIs,
with an end-to-end export of ieee9_classical (no docker: a fake engine
and a synthetic OpenModelica result)."""

from __future__ import annotations

import csv
import json
import math
import stat
import sys
from pathlib import Path

import numpy as np
import pytest

from gtopt_stability_openipsl import _omc
from gtopt_stability_openipsl._moparse import (
    EvalError,
    Library,
    ParseError,
    evaluate,
    flatten,
    parse_expr,
    parse_text,
)
from gtopt_stability_openipsl._traj import (
    FAMILY_TOL,
    compare_files,
    compare_series,
    read_series,
)
from gtopt_stability_openipsl.cli import export_main, run_main

REPO = Path(__file__).resolve().parents[2]
IEEE9 = REPO / "cases" / "ieee9_classical"

#: Anderson & Fouad's WSCC 9-bus load flow (|V| [p.u.], angle [deg]).
IEEE9_PF = {
    1: (1.04, 0.0),
    2: (1.025, 9.28),
    3: (1.025, 4.665),
    4: (1.0258, -2.217),
    5: (0.9956, -3.989),
    6: (1.0127, -3.687),
    7: (1.0258, 3.720),
    8: (1.0159, 0.7275),
    9: (1.0324, 1.967),
}
IEEE9_GEN = {1: (71.64, 27.05), 2: (163.0, 6.65), 3: (85.0, -10.86)}


def ieee9_report(path: Path) -> Path:
    path.write_text(
        json.dumps(
            {
                "buses": [
                    {"uid": u, "name": f"B{u}", "type": "pq", "vm": v, "va_deg": a}
                    for u, (v, a) in IEEE9_PF.items()
                ],
                "generators": [
                    {"uid": u, "name": f"G{u}", "bus": u, "p_mw": p, "q_mvar": q}
                    for u, (p, q) in IEEE9_GEN.items()
                ],
            }
        )
    )
    return path


# ---------------------------------------------------------------------------
# parser


LIB_TEXT = """
within Lib;
package P
  model Base "b"
    parameter Real k = 2 "gain";
    parameter Real k2 = k * 3;
    parameter Complex z = Complex(1, k);
    Sub s(a = k) annotation (Placement(transformation()));
  equation
    connect(s.p, s.n) annotation (Line(points = {{0, 0}, {1, 1}}));
    if k > 1 then
      s.x = if k > 2 then 1 else 2;
    end if;
  end Base;
  model Sub
    parameter Real a = 1;
    parameter Real b = a + 1;
    replaceable Leaf leaf if a > 0 constrainedby Leaf;
  end Sub;
  model Leaf
    parameter Real c = 5;
  end Leaf;
  model Top
    extends Base(k = 4, s(redeclare Leaf2 leaf(c = 7)));
    Modelica.Blocks.Sources.Constant one(k = 1);
  end Top;
  model Leaf2
    extends Leaf;
    parameter Real d = c * 2;
  end Leaf2;
end P;
"""


def test_parse_and_flatten() -> None:
    lib = Library(None)
    for cd in parse_text(LIB_TEXT):
        lib.classes[cd.name] = cd
    fm = flatten(lib, "Lib.P.Top")
    assert set(fm.components) == {"s", "s.leaf", "one"}
    s = fm.components["s"]
    assert s.cls == "Lib.P.Sub" and s.explicit == {"a": 4.0}
    assert s.effective == {"a": 4.0, "b": 5.0}
    leaf = fm.components["s.leaf"]
    assert leaf.cls == "Lib.P.Leaf2" and leaf.effective == {"c": 7.0, "d": 14.0}
    assert fm.parameters == {"k": 4.0, "k2": 12.0, "z": complex(1, 4)}
    assert fm.connections == [("s.p", "s.n")]


def test_expressions() -> None:
    look = {"x": 2.0}.__getitem__
    assert evaluate(parse_expr("-x^2 + 3*x/2"), look) == pytest.approx(-1.0)
    assert evaluate(parse_expr("if x > 1 then 1 elseif x > 0 then 2 else 3"), look) == 1
    assert evaluate(parse_expr("Complex(re = 1, im = x)"), look) == complex(1, 2)
    assert evaluate(parse_expr("Modelica.Constants.inf"), look) == 1e60
    assert evaluate(parse_expr("sqrt(abs(-x)) <> 0 and not false"), look) is True
    assert evaluate(parse_expr("{1, x}"), look) == [1.0, 2.0]
    assert evaluate(parse_expr("max(1, x) - min(1, x) == 1 or x < 0"), look)
    with pytest.raises(EvalError):
        evaluate(parse_expr("f(1)"), look)
    with pytest.raises(EvalError):
        evaluate(parse_expr("1/0"), look)
    with pytest.raises(ParseError):
        parse_expr("1 +")
    with pytest.raises(ParseError):
        parse_text("model A end B;")


# ---------------------------------------------------------------------------
# trajectories


def _write_csv(
    path: Path, t: np.ndarray, cols: dict[str, np.ndarray], tname: str = "t"
) -> Path:
    with path.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow([tname, *cols])
        for k, tk in enumerate(t):
            w.writerow([repr(float(tk)), *(repr(float(v[k])) for v in cols.values())])
    return path


SIGNALS = [
    {"gtopt": "B1.vm", "modelica": "B1.v", "family": "voltage", "unit": "p.u."},
    {
        "gtopt": "B1.va",
        "modelica": "B1.angle",
        "family": "bus_angle",
        "unit": "deg",
        "scale": 180 / math.pi,
    },
    {
        "gtopt": "G1.delta",
        "modelica": "C.delta",
        "family": "rotor_angle",
        "unit": "rad",
        "relative": True,
    },
    {"gtopt": "G9.dw", "modelica": "X.w", "family": "speed", "unit": "p.u."},
]


def test_compare_series() -> None:
    t = np.linspace(0.0, 2.0, 401)
    g = {
        "B1.vm": 1 + 0.01 * np.sin(t),
        "B1.va": np.degrees(0.1 * t),
        "G1.delta": 0.5 + t,
    }
    to = np.linspace(0.0, 2.0, 801)
    o = {
        "B1.v": 1 + 0.01 * np.sin(to) + 0.02 * (to > 1.5),
        "B1.angle": 0.1 * to,
        "C.delta": 3.0 + to,
    }
    cmp = compare_series(SIGNALS, (t, g), (to, o), switching=[1.0])
    by = {e.signal: e for e in cmp.errors}
    assert by["B1.va"].max_abs < 1e-9 and by["G1.delta"].max_abs < 1e-9
    assert by["B1.vm"].max_abs == pytest.approx(0.02) and not by["B1.vm"].passed
    assert by["B1.vm"].t_max >= 1.5 and by["B1.vm"].tol == FAMILY_TOL["voltage"]
    assert cmp.missing_gtopt == ["G9.dw"] and not cmp.passed
    assert by["B1.vm"].row()["pass"] == "FAIL"


def test_compare_files_and_tables(tmp_path: Path) -> None:
    t = np.linspace(0.0, 1.0, 11)
    gcsv = _write_csv(
        tmp_path / "g.csv", t, {"B1.vm": np.ones(11), "B1.va": np.zeros(11)}
    )
    # an event sample repeated by OpenModelica
    to = np.array([0.0, 0.5, 0.5, 1.0])
    ocsv = _write_csv(
        tmp_path / "o.csv", to, {"B1.v": np.ones(4), "X.w": np.zeros(4)}, "time"
    )
    assert read_series(ocsv)[0].tolist() == [0.0, 0.5, 1.0]
    sj = tmp_path / "signals.json"
    sj.write_text(json.dumps({"case": "c", "signals": SIGNALS, "switching_times": []}))
    cmp = compare_files(sj, gcsv, ocsv, tmp_path / "out", tol={"voltage": 1e-3})
    assert cmp.passed and [e.signal for e in cmp.errors] == ["B1.vm"]
    md = (tmp_path / "out" / "errors.md").read_text()
    assert "| voltage | 0.001 p.u." in md and "B1.angle" in md
    rows = list(csv.DictReader((tmp_path / "out" / "errors.csv").open()))
    assert rows[0]["signal"] == "B1.vm" and rows[0]["pass"] == "pass"
    empty = tmp_path / "e.csv"
    empty.write_text("")
    with pytest.raises(ValueError):
        read_series(empty)


# ---------------------------------------------------------------------------
# OpenModelica backend


def test_mos_script_and_docker_commands(tmp_path: Path) -> None:
    job = _omc.OmcJob(
        model_file=tmp_path / "m.mo",
        model_name="m",
        work=tmp_path,
        openipsl=tmp_path / "oipsl",
        stop_time=5.0,
        intervals=1000,
        variables=["B1.v", "G.delta"],
    )
    text = _omc.mos_script(job)
    assert 'loadFile("/work/m.mo")' in text
    assert "stopTime=5.0, numberOfIntervals=1000" in text
    assert 'variableFilter="time|B1\\\\.v|G\\\\.delta"' in text
    cmds = _omc.run_mos(job, dry_run=True)
    assert len(cmds) == 2  # MSL install, then the simulation
    assert cmds[1][-3:] == [_omc.IMAGE, "omc", "run_omc.mos"]
    assert cmds[0][-1] == "install_msl.mos"
    assert f"{tmp_path.resolve()}:/work" in cmds[1]
    assert (tmp_path / "run_omc.mos").is_file()


def test_ompython_missing(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.setitem(sys.modules, "OMPython", None)
    job = _omc.OmcJob(tmp_path / "m.mo", "m", tmp_path, tmp_path, 1.0, 10)
    with pytest.raises(_omc.OmcError, match="OMPython"):
        _omc.run_ompython(job)


# ---------------------------------------------------------------------------
# command lines, end to end (ieee9_classical)


def test_export_cli_ieee9(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    rep = ieee9_report(tmp_path / "report.json")
    rc = export_main(
        [
            "--dyn",
            str(IEEE9 / "ieee9.dyn.json"),
            "--case",
            str(IEEE9 / "ieee9.json"),
            "--pf",
            str(rep),
            "-o",
            str(tmp_path / "out"),
            "--t-end",
            "3",
        ]
    )
    assert rc == 0, capsys.readouterr().err
    mo = (tmp_path / "out" / "ieee9_classical.mo").read_text()
    assert "OpenIPSL.Electrical.Machines.PSSE.GENCLS G1_gencls(" in mo
    assert "OpenIPSL.Electrical.Events.PwFault fault_B7(" in mo
    assert "t2=1.083" in mo and "t1=1.083" in mo  # clearing and the line trip
    sig = json.loads((tmp_path / "out" / "signals.json").read_text())
    assert sig["switching_times"] == [1.0, 1.083]
    names = {s["gtopt"] for s in sig["signals"]}
    assert {"B7.vm", "G1.delta", "G3.dw"} <= names
    dyn = json.loads((tmp_path / "out" / "exported.dyn.json").read_text())
    assert dyn["network"] == "exported.net.json"
    assert export_main(["--mapping-table"]) == 0
    assert "`genrou_array`" in capsys.readouterr().out


def test_export_cli_unsupported(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    dyn = REPO / "cases" / "kundur_k2a" / "k2a.dyn.json"
    net = REPO / "cases" / "kundur_k2a" / "k2a.json"
    rc = export_main(
        ["--dyn", str(dyn), "--case", str(net), "-o", str(tmp_path), "--dyn-only"]
    )
    assert rc == 2
    assert "unsupported" in capsys.readouterr().err
    rc = export_main(
        [
            "--dyn",
            str(dyn),
            "--case",
            str(net),
            "-o",
            str(tmp_path),
            "--dyn-only",
            "--skip-unsupported",
        ]
    )
    assert rc == 0
    rep = json.loads((tmp_path / "export_report.json").read_text())
    assert rep["unsupported"]


FAKE_ENGINE = """#!{python}
import json, sys
a = sys.argv
out = a[a.index("--out") + 1]
rep = a[a.index("--report") + 1]
json.dump({report}, open(rep, "w"))
with open(out, "w") as fh:
    fh.write("t,B1.vm,G1.dw\\n0,1.04,0\\n1,1.04,0\\n3,1.04,0\\n")
"""


def test_run_cli_with_fake_engine(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    rep = json.loads(ieee9_report(tmp_path / "r.json").read_text())
    eng = tmp_path / "gtopt_dyn"
    eng.write_text(FAKE_ENGINE.format(python=sys.executable, report=repr(rep)))
    eng.chmod(eng.stat().st_mode | stat.S_IEXEC)
    omc = tmp_path / "omc.csv"
    omc.write_text("time,B1.v,G1_gencls.omega\n0,1.04,0\n3,1.0405,0\n")
    args = [
        "--dyn",
        str(IEEE9 / "ieee9.dyn.json"),
        "--case",
        str(IEEE9 / "ieee9.json"),
        "-o",
        str(tmp_path / "run"),
        "--t-end",
        "3",
        "--gtopt-stab",
        str(eng),
        "--omc-csv",
        str(omc),
    ]
    assert run_main(args) == 0, capsys.readouterr().err
    table = (tmp_path / "run" / "errors.md").read_text()
    assert "`B1.vm`" in table and "`G1.dw`" in table
    assert run_main([*args, "--tol", "voltage=1e-5"]) == 1
    # dry run: the commands only
    dry = tmp_path / "dry"
    assert run_main([*args[:-2], "-o", str(dry), "--dry-run"]) == 0
    out = capsys.readouterr().out
    assert "--out-signals standard" in out
