# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Calibration driver: spec, optimiser, identifiability, engine wrapper,
outputs, and identify-back on the reduced-order model (known parameters,
noisy synthetic records, held-out event)."""

from __future__ import annotations

import csv
import json
import math
import subprocess
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import pytest

from gtopt_stability_calibration import cli
from gtopt_stability_calibration._calibrate import calibrate
from gtopt_stability_calibration._engine import (
    EngineError,
    EngineSimulator,
    apply_parameters,
    machine_weights,
    typical_values,
)
from gtopt_stability_calibration._identifiability import analyse, collinearity_index
from gtopt_stability_calibration._lm import jacobian, levenberg_marquardt
from gtopt_stability_calibration._output import (
    calibrated_sidecar,
    calibrated_tag,
    write_outputs,
)
from gtopt_stability_calibration._reduced import (
    ReducedParams,
    ReducedSimulator,
    response,
)
from gtopt_stability_calibration._signals import (
    Trace,
    coi_frequency,
    event_metrics,
    read_measured,
    residuals,
)
from gtopt_stability_calibration._spec import (
    EventSpec,
    Parameter,
    Target,
    Weights,
    load_spec,
    spec_from_dict,
)

TRUE = ReducedParams(
    k_mws=40000.0, kd_mw_hz=1500.0, tb_s=4.0, tc_s=0.8, td_s2=0.6, f0_hz=50.0
)
TYPICAL = ReducedParams(
    k_mws=36000.0, kd_mw_hz=1100.0, tb_s=6.0, tc_s=1.0, td_s2=0.6, f0_hz=50.0
)


def _write_record(path: Path, d_p: float, noise: float, seed: int) -> None:
    rng = np.random.default_rng(seed)
    t = np.arange(-2.0, 20.0001, 0.02)
    dev = np.where(t < 0.0, 0.0, response(TRUE, d_p, np.maximum(t, 0.0)))
    f = 50.02 + dev + noise * rng.standard_normal(t.size)
    with path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["t", "f_hz"])
        for a, b in zip(t + 100.0, f, strict=True):
            w.writerow([f"{a:.4f}", f"{b:.6f}"])


def _spec_doc(tmp: Path) -> dict[str, Any]:
    _write_record(tmp / "e1.csv", 300.0, 0.002, 1)
    _write_record(tmp / "e2.csv", 250.0, 0.002, 2)
    _write_record(tmp / "e3.csv", 350.0, 0.002, 3)
    (tmp / "net.json").write_text("{}", encoding="utf-8")
    (tmp / "dyn.json").write_text("{}", encoding="utf-8")
    ev = {
        "t_event_record": 100.0,
        "window_s": [-1.0, 20.0],
        "weights": {"qss_window_s": [15.0, 20.0]},
    }
    tgt = [{"array": "x", "field": "y"}]
    return {
        "name": "synthetic",
        "case": ["net.json"],
        "base_dyn": "dyn.json",
        "source": "identify-back test",
        "parameters": [
            {"name": "k", "targets": tgt, "lower": 0.5, "upper": 2.0},
            {"name": "kd", "targets": tgt, "lower": 0.3, "upper": 3.0},
            {"name": "tb", "targets": tgt, "lower": 0.2, "upper": 5.0},
            {"name": "tc", "targets": tgt, "lower": 0.2, "upper": 5.0},
            {"name": "dummy", "targets": tgt, "lower": 0.5, "upper": 2.0},
            {"name": "kd_twin", "targets": tgt, "lower": 0.3, "upper": 3.0},
            {"name": "load", "targets": tgt, "fixed": True},
        ],
        "events": [
            {"name": "e1", "measured": "e1.csv", **ev},
            {"name": "e2", "measured": "e2.csv", **ev},
            {"name": "e3", "measured": "e3.csv", "role": "validate", **ev},
        ],
        "options": {"regularization": 0.01, "max_iter": 30},
    }


class TwinSimulator(ReducedSimulator):
    """kd and kd_twin multiply the same gain: perfectly collinear."""

    def simulate(self, values: Any, ev: EventSpec) -> Trace:
        vals = dict(values)
        vals["kd"] = vals.get("kd", 1.0) * vals.pop("kd_twin", 1.0)
        vals.pop("dummy", None)
        vals.pop("load", None)
        return super().simulate(vals, ev)


def _sim() -> TwinSimulator:
    return TwinSimulator(
        base=TYPICAL,
        events={"e1": (300.0, 50.02), "e2": (250.0, 50.02), "e3": (350.0, 50.02)},
        mapping={"k": "k_mws", "kd": "kd_mw_hz", "tb": "tb_s", "tc": "tc_s"},
    )


# ---------------------------------------------------------------- spec
def test_parameter_transforms_and_validation() -> None:
    p = Parameter("a", [Target("x", "y")], lower=0.5, upper=2.0, prior_sigma=0.3)
    assert p.to_z(1.0) == 0.0
    assert p.from_z(math.log(2.0)) == pytest.approx(2.0)
    assert p.z_bounds == pytest.approx((math.log(0.5), math.log(2.0)))
    assert p.z_sigma == 0.3
    q = Parameter(
        "b",
        [Target("x", "y")],
        mode="set",
        typical=5.0,
        lower=1.0,
        upper=9.0,
        scale=2.0,
        prior_sigma=4.0,
    )
    assert q.to_z(9.0) == pytest.approx(2.0)
    assert q.from_z(-2.0) == pytest.approx(1.0)
    assert q.z_sigma == pytest.approx(2.0)
    for bad in (
        {"mode": "other"},
        {"typical": 9.0},
        {"lower": 0.0, "typical": 0.5},
        {"prior_sigma": 0.0},
    ):
        with pytest.raises(ValueError):
            Parameter("c", [Target("x", "y")], **bad)
    with pytest.raises(ValueError):
        Parameter("c", [])


def test_spec_load_and_errors(tmp_path: Path) -> None:
    doc = _spec_doc(tmp_path)
    (tmp_path / "s.json").write_text(json.dumps(doc), encoding="utf-8")
    spec = load_spec(tmp_path / "s.json")
    assert [p.name for p in spec.free] == ["k", "kd", "tb", "tc", "dummy", "kd_twin"]
    assert [e.name for e in spec.events_with("validate")] == ["e3"]
    assert spec.events[0].measured == (tmp_path / "e1.csv").resolve()
    assert spec.events[0].weights.qss_window_s == (15.0, 20.0)
    assert spec.events[0].t_end == pytest.approx(21.0)
    bad = dict(doc, events=[dict(doc["events"][2])])
    with pytest.raises(ValueError, match="no event"):
        spec_from_dict(bad, tmp_path)
    dup = dict(doc, parameters=doc["parameters"] + [doc["parameters"][0]])
    with pytest.raises(ValueError, match="duplicate"):
        spec_from_dict(dup, tmp_path)
    with pytest.raises(ValueError, match="role"):
        EventSpec("x", Path("a"), role="other")
    with pytest.raises(ValueError, match="window"):
        EventSpec("x", Path("a"), window_s=(5.0, 2.0))


# ------------------------------------------------------------- signals
def test_metrics_and_residuals_of_a_ramp() -> None:
    tau = np.arange(-1.0, 10.0001, 0.01)
    f = 50.0 - 0.2 * np.clip(tau, 0.0, 2.0) + 0.1 * np.clip(tau - 2.0, 0.0, 1.0)
    tr = Trace(tau, f)
    m = event_metrics(tr, Weights(qss_window_s=(5.0, 10.0), feature_smooth_s=0.0), 10.0)
    assert m.nadir_dev_hz == pytest.approx(-0.4)
    assert m.t_nadir_s == pytest.approx(2.0)
    assert m.rocof_hz_s == pytest.approx(-0.2, abs=1e-9)
    assert m.qss_dev_hz == pytest.approx(-0.3)
    ev = EventSpec(
        "e",
        Path("x"),
        window_s=(-1.0, 10.0),
        weights=Weights(qss_window_s=(5.0, 10.0), feature_smooth_s=0.0),
    )
    r, errs = residuals(tr, Trace(tau, f + 0.05), ev)  # an offset is not an error
    assert np.allclose(r, 0.0)
    assert errs["traj_rms_mhz"] == pytest.approx(0.0, abs=1e-9)
    r2, errs2 = residuals(tr, Trace(tau, f - 0.01 * np.clip(tau, 0, None)), ev)
    assert errs2["err_qss_dev_hz"] == pytest.approx(-0.075, abs=1e-4)
    assert r2.size > 4
    short = Trace(np.arange(-1.0, 3.0, 0.01), np.full(400, 50.0))
    with pytest.raises(ValueError, match="shorter"):
        residuals(tr, short, ev)
    with pytest.raises(ValueError, match="3 samples"):
        event_metrics(
            Trace(np.array([-1.0, 0.0]), np.array([50.0, 50.0])), Weights(), 5.0
        )


def test_coi_frequency() -> None:
    t = np.array([0.0, 1.0])
    f = coi_frequency(
        t,
        {"a.dw": np.array([0.0, -0.01]), "b.dw": np.array([0.0, 0.0])},
        {"a.dw": 3.0, "b.dw": 1.0, "c.dw": 5.0},
        50.0,
    )
    assert f == pytest.approx([50.0, 50.0 * (1 - 0.0075)])
    with pytest.raises(ValueError, match="no machine"):
        coi_frequency(t, {}, {"a.dw": 1.0}, 50.0)
    with pytest.raises(ValueError, match="length"):
        coi_frequency(t, {"a.dw": np.zeros(3)}, {"a.dw": 1.0}, 50.0)


# ----------------------------------------------------------- optimiser
def test_lm_recovers_a_bounded_exponential_fit() -> None:
    x = np.linspace(0.0, 4.0, 40)
    y = 2.0 * np.exp(-0.7 * x)

    def fun(z: np.ndarray) -> np.ndarray:
        out: np.ndarray = z[0] * np.exp(-z[1] * x) - y
        return out

    res = levenberg_marquardt(
        fun,
        np.array([1.0, 0.1]),
        np.array([0.0, 0.0]),
        np.array([5.0, 5.0]),
        step=1e-6,
        max_iter=100,
    )
    assert res.converged
    assert res.z == pytest.approx([2.0, 0.7], abs=1e-5)
    # the true optimum outside the box: the bound is active
    res_b = levenberg_marquardt(
        fun,
        np.array([1.0, 0.1]),
        np.array([0.0, 0.0]),
        np.array([1.5, 5.0]),
        step=1e-6,
        max_iter=100,
    )
    assert res_b.z[0] == pytest.approx(1.5)
    assert res_b.history == sorted(res_b.history, reverse=True)


def test_jacobian_backward_step_at_upper_bound() -> None:
    def fun(z: np.ndarray) -> np.ndarray:
        return np.array([z[0] ** 2, 3.0 * z[1]])

    z = np.array([1.0, 2.0])
    j = jacobian(fun, z, fun(z), 1e-6, np.array([0.0, 0.0]), np.array([1.0, 9.0]))
    assert j[0, 0] == pytest.approx(2.0, rel=1e-4)
    assert j[1, 1] == pytest.approx(3.0)


# ---------------------------------------------------- identifiability
def test_identifiability_rejects_collinear_and_insensitive() -> None:
    rng = np.random.default_rng(0)
    a = rng.standard_normal(50)
    b = rng.standard_normal(50)
    jac = np.column_stack([a, b, 0.5 * a + 1e-9 * b, 1e-4 * b])
    res = analyse(jac, ["a", "b", "a2", "tiny"])
    assert [res.names[i] for i in res.estimable] == ["a", "b"]
    assert "collinear" in res.rejected[2]
    assert "low sensitivity" in res.rejected[3]
    assert res.gamma < 2.0
    assert res.condition > 1e6
    assert res.correlation.shape == (2, 2)
    assert collinearity_index(jac, [0, 2]) > 1e3
    assert collinearity_index(jac, []) == 1.0
    assert collinearity_index(np.zeros((3, 1)), [0]) == math.inf
    d = res.as_dict()
    assert d["estimable"] == ["a", "b"]
    with pytest.raises(ValueError):
        analyse(jac, ["a"])


# --------------------------------------------------- identify-back
def test_identify_back_reduced_model(tmp_path: Path) -> None:
    spec = spec_from_dict(_spec_doc(tmp_path), tmp_path)
    sim = _sim()
    res = calibrate(spec, sim, progress=lambda _m: None)
    by = {p.name: p for p in res.parameters}
    # the dummy has no effect and the twin is collinear with kd
    assert not by["dummy"].estimated
    assert "low sensitivity" in by["dummy"].reason
    assert not by["kd_twin"].estimated
    assert "collinear" in by["kd_twin"].reason
    assert by["load"].reason == "fixed input"
    # K, KD are recovered within 3 % (noise 2 mHz, weak prior)
    k = by["k"].value * TYPICAL.k_mws
    kd = by["kd"].value * TYPICAL.kd_mw_hz
    assert k == pytest.approx(TRUE.k_mws, rel=0.03)
    assert kd == pytest.approx(TRUE.kd_mw_hz, rel=0.03)
    ci = by["k"].ci95
    assert ci is not None and ci[0] * TYPICAL.k_mws <= TRUE.k_mws * 1.03
    # every event, the held-out one included, improves a lot
    for b, a in zip(res.before, res.after, strict=True):
        assert a.cost < 0.05 * b.cost
        assert abs(a.errors["err_nadir_dev_hz"]) < 0.005
    assert res.lm is not None and res.lm.converged


def test_outputs_and_provenance(tmp_path: Path) -> None:
    spec = spec_from_dict(_spec_doc(tmp_path), tmp_path)
    for p in spec.parameters:
        p.targets = [Target("tgov1_array", "t1", uids=[1])]
    spec.parameters[1].targets = [Target("tgov1_array", "r", generators=[10])]
    res = calibrate(spec, _sim(), progress=lambda _m: None)
    base: dict[str, Any] = {
        "tgov1_array": [
            {"uid": 1, "generator": 10, "t1": 0.5, "r": 0.05},
            {"uid": 2, "generator": 11, "t1": 0.5, "r": 0.04},
        ],
        "provenance_array": [
            {
                "array": "tgov1_array",
                "uid": 1,
                "fallback_params": ["t1", "t2"],
                "fallback_source": "typical: Kundur",
            },
        ],
    }
    doc = calibrated_sidecar(res, base)
    assert calibrated_tag(res) == "calibrated(e1,e2)"
    ent = doc["provenance_array"][0]
    assert ent["fallback_source"].startswith("calibrated(e1,e2): identify-back test")
    assert "previously: typical: Kundur" in ent["fallback_source"]
    assert "t1" not in ent["fallback_params"] and "t2" in ent["fallback_params"]
    assert any("held-out events: e3" in n for n in ent["notes"])
    assert doc["tgov1_array"][1] == base["tgov1_array"][1]
    paths = write_outputs(res, tmp_path / "out", base)
    rep = paths["report"].read_text(encoding="utf-8")
    assert "| e3 | validate | calibrado |" in rep
    assert "Identificabilidad" in rep
    rows = list(csv.DictReader(paths["events"].open(encoding="utf-8")))
    assert len(rows) == 6
    summary = json.loads(paths["json"].read_text(encoding="utf-8"))
    assert summary["tag"] == "calibrated(e1,e2)"
    assert json.loads(paths["sidecar"].read_text(encoding="utf-8"))["tgov1_array"]


# ------------------------------------------------------ engine wrapper
def _engine_case(tmp: Path) -> Path:
    net = {
        "generator_array": [
            {"uid": 1, "name": "G1"},
            {"uid": 2, "name": "G2"},
            {"uid": 3, "name": "LOST"},
        ]
    }
    dyn = {
        "gencls_array": [
            {"uid": 1, "generator": 1, "h": 4.0, "mbase": 100.0},
            {"uid": 2, "generator": 2, "h": 2.0, "mbase": 100.0},
            {"uid": 3, "generator": 3, "h": 2.0, "mbase": 100.0},
        ],
        "tgov1_array": [{"uid": 1, "generator": 1, "r": 0.05, "t1": 0.5}],
    }
    ev = {
        "event_array": [
            {"uid": 1, "time": 1.0, "type": "generator_trip", "generator": 3}
        ]
    }
    (tmp / "net.json").write_text(json.dumps(net), encoding="utf-8")
    (tmp / "dyn.json").write_text(json.dumps(dyn), encoding="utf-8")
    (tmp / "ev.json").write_text(json.dumps(ev), encoding="utf-8")
    t = np.arange(0.0, 6.0001, 0.05)
    with (tmp / "meas.csv").open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["t", "f_hz"])
        for a in t:
            w.writerow([a, 50.0 - 0.1 * min(max(a - 1.0, 0.0), 1.0)])
    doc = {
        "name": "eng",
        "case": ["net.json"],
        "base_dyn": "dyn.json",
        "engine": {"binary": "gtopt_dyn", "nice": 19, "dt": 0.05},
        "parameters": [
            {"name": "gov.t1", "targets": [{"array": "tgov1_array", "field": "t1"}]},
            {
                "name": "gov.r",
                "mode": "set",
                "typical": 0.05,
                "lower": 0.01,
                "upper": 0.2,
                "scale": 0.01,
                "prior_sigma": 0.02,
                "targets": [{"array": "tgov1_array", "field": "r", "generators": [1]}],
            },
        ],
        "events": [
            {
                "name": "trip",
                "measured": "meas.csv",
                "dyn_extra": ["ev.json"],
                "t_event_record": 1.0,
                "window_s": [-0.5, 4.0],
            }
        ],
    }
    (tmp / "spec.json").write_text(json.dumps(doc), encoding="utf-8")
    return tmp / "spec.json"


class FakeRunner:
    """Writes the trajectory and the event log a real run would."""

    def __init__(self, trip_name: str = "LOST") -> None:
        self.calls: list[list[str]] = []
        self.trip_name = trip_name

    def __call__(self, cmd: list[str], **_kw: Any) -> subprocess.CompletedProcess[str]:
        self.calls.append(cmd)
        out = Path(cmd[cmd.index("--out") + 1])
        dyn = json.loads(Path(cmd[cmd.index("--dyn") + 1]).read_text(encoding="utf-8"))
        t1 = dyn["tgov1_array"][0]["t1"]
        t = np.arange(0.0, 5.0001, 0.05)
        dw = -0.002 * np.clip(t - 1.0, 0.0, None) / (1.0 + t1)
        pq.write_table(
            pa.table({"t": t, "G1.dw": dw, "G2.dw": dw, "LOST.dw": np.zeros_like(t)}),
            out,
        )
        prot = Path(cmd[cmd.index("--protection-out") + 1])
        prot.mkdir(parents=True, exist_ok=True)
        with (prot / "events.csv").open("w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["t", "type", "element"])
            w.writerow([1.0, "generator_trip", self.trip_name])
        return subprocess.CompletedProcess(cmd, 0, "", "")


def test_engine_simulator_runs_and_verifies_the_trip(tmp_path: Path) -> None:
    spec = load_spec(_engine_case(tmp_path))
    run = FakeRunner()
    sim = EngineSimulator(spec, tmp_path / "w", runner=run)
    ev = spec.events[0]
    tr = sim.simulate({"gov.t1": 1.0, "gov.r": 0.05}, ev)
    assert tr.tau[0] == pytest.approx(-1.0)
    # COI of G1, G2 (LOST excluded) with dw = -0.002 / 1.5 per s
    assert tr.f_hz[-1] == pytest.approx(50.0 * (1.0 - 0.002 * 4.0 / 1.5))
    cmd = run.calls[0]
    assert cmd[:3] == ["nice", "-n", "19"]
    assert cmd.count("--dyn") == 2 and "--t-event" in cmd
    sim.simulate({"gov.t1": 1.0, "gov.r": 0.05}, ev)  # cached
    assert sim.runs == 1
    sim.simulate({"gov.t1": 2.0, "gov.r": 0.07}, ev)
    dyn = json.loads((tmp_path / "w" / "run0002_trip" / "dyn.json").read_text())
    assert dyn["tgov1_array"][0] == {"uid": 1, "generator": 1, "r": 0.07, "t1": 1.0}
    bad = EngineSimulator(spec, tmp_path / "w2", runner=FakeRunner("G2"))
    with pytest.raises(EngineError, match="tripped another unit"):
        bad.simulate({}, ev)

    def failing(cmd: list[str], **_kw: Any) -> subprocess.CompletedProcess[str]:
        return subprocess.CompletedProcess(cmd, 3, "", "boom")

    with pytest.raises(EngineError, match="exit 3"):
        EngineSimulator(spec, tmp_path / "w3", runner=failing).simulate({}, ev)


def test_apply_parameters_and_weights() -> None:
    base: dict[str, Any] = {
        "tgov1_array": [
            {"uid": 1, "generator": 1, "t1": 0.5},
            {"uid": 2, "generator": 2},
        ],
        "gencls_array": [
            {"uid": 1, "generator": 1, "h": 3.0, "mbase": 10.0},
            {"uid": 2, "generator": 9, "h": 3.0, "mbase": 10.0},
        ],
    }
    p = Parameter("t1", [Target("tgov1_array", "t1", uids=[1])])
    assert typical_values(base, p) == [0.5]
    assert apply_parameters(base, [p], {"t1": 2.0})["tgov1_array"][0]["t1"] == 1.0
    q = Parameter("t1", [Target("tgov1_array", "t1")])
    with pytest.raises(ValueError, match="no field"):
        apply_parameters(base, [q], {"t1": 2.0})
    with pytest.raises(ValueError, match="no field"):
        typical_values(base, q)
    with pytest.raises(ValueError, match="no matching"):
        typical_values(base, Parameter("x", [Target("tgov1_array", "t1", uids=[7])]))
    assert machine_weights(base, {1: "A", 2: "B"}, []) == {"A.dw": 30.0}
    assert machine_weights(base, {1: "A"}, [1]) == {}


def test_cli_metrics_and_evaluate(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    spec_path = _engine_case(tmp_path)
    assert (
        cli.main(
            [
                "metrics",
                str(tmp_path / "meas.csv"),
                "--t-event",
                "1",
                "--t-end",
                "4",
                "--qss",
                "3",
                "4",
            ]
        )
        == 0
    )
    out = json.loads(capsys.readouterr().out)
    assert out["nadir_dev_hz"] == pytest.approx(-0.1, abs=2e-3)
    monkeypatch.setattr(subprocess, "run", FakeRunner())
    assert (
        cli.main(["evaluate", str(spec_path), "--out-dir", str(tmp_path / "ev")]) == 0
    )
    assert (tmp_path / "ev" / "evaluate.json").exists()
    m = read_measured(load_spec(spec_path).events[0])
    assert m.tau[0] == pytest.approx(-1.0)


def test_cli_run_writes_the_calibrated_sidecar(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    spec_path = _engine_case(tmp_path)
    monkeypatch.setattr(subprocess, "run", FakeRunner())
    out = tmp_path / "run"
    assert (
        cli.main(["run", str(spec_path), "--out-dir", str(out), "--workers", "2"]) == 0
    )
    doc = json.loads((out / "calibrated.dyn.json").read_text(encoding="utf-8"))
    assert doc["tgov1_array"][0]["uid"] == 1
    assert (out / "report.md").exists()


def test_reduced_model_forms() -> None:
    t = np.array([0.0, 1.0, 50.0])
    lead_lag = ReducedParams(k_mws=1e4, kd_mw_hz=500.0, tb_s=2.0, tc_s=0.5, td_s2=0.0)
    gain = ReducedParams(k_mws=1e4, kd_mw_hz=500.0, tb_s=0.0, tc_s=0.0, td_s2=0.0)
    lag = ReducedParams(
        k_mws=1e4, kd_mw_hz=500.0, tb_s=0.0, tc_s=0.0, td_s2=0.0, ta_s=1.0
    )
    for p in (lead_lag, gain, lag):
        d = response(p, 100.0, t)
        assert d[0] == pytest.approx(0.0)
        assert d[-1] == pytest.approx(-100.0 / 500.0, rel=1e-6)  # -dP/KD
    # initial slope -dP f0 / (2K)
    d = response(gain, 100.0, np.array([1e-4]))
    assert d[0] / 1e-4 == pytest.approx(-100.0 * 50.0 / 2e4, rel=1e-2)
    sim = ReducedSimulator(
        base=gain,
        events={"e": (100.0, 50.0)},
        mapping={"kd": "kd_mw_hz"},
        modes={"kd": "set"},
    )
    tr = sim.simulate({"kd": 1000.0}, EventSpec("e", Path("x"), window_s=(-1.0, 30.0)))
    assert tr.f_hz[-1] == pytest.approx(49.9, abs=1e-6)
    assert tr.f_hz[0] == 50.0


def test_lm_stops_when_every_variable_is_held() -> None:
    def fun(z: np.ndarray) -> np.ndarray:
        return z - 5.0

    res = levenberg_marquardt(fun, np.array([0.0]), np.array([-1.0]), np.array([1.0]))
    assert res.z == pytest.approx([1.0])
    assert res.converged
