# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Screening verdicts: each indicator on synthetic signals, then a real run."""

# pylint: disable=missing-function-docstring
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient

from stabgui.checks import ScreeningOutputChecker
from stabgui.config import Settings
from stabgui.schema import SchemaRegistry
from stabgui.verdicts import (
    angle_verdict,
    bus_final,
    coi_relative,
    damping_ratio,
    damping_verdict,
    first_event_time,
    init_verdict,
    last_event_time,
    machine_init,
    machine_response,
    machine_weights,
    needed_horizon,
    screen_cached,
    speed_verdict,
    voltage_verdict,
    worst,
)

from .conftest import open_case, wait_run

T = np.linspace(0.0, 10.0, 2001)


def ringdown(zeta: float, f: float = 1.0) -> np.ndarray:
    wn = 2 * math.pi * f / math.sqrt(1 - zeta**2) if abs(zeta) < 1 else 1.0
    wd = wn * math.sqrt(1 - zeta**2)
    out: np.ndarray = np.exp(-zeta * wn * T) * np.cos(wd * T)
    return out


@pytest.mark.parametrize("zeta", [0.02, 0.05, 0.10, -0.02])
def test_damping_ratio_recovers_zeta(zeta: float) -> None:
    est = damping_ratio(ringdown(zeta))
    assert est is not None and est == pytest.approx(zeta, abs=0.006)


def test_damping_ratio_needs_swings() -> None:
    assert damping_ratio(np.exp(-T)) is None
    assert damping_ratio(np.zeros_like(T)) is None


@pytest.mark.parametrize(
    ("zeta", "status"),
    [(0.10, "good"), (0.04, "warning"), (0.01, "serious"), (-0.02, "critical")],
)
def test_damping_verdict_steps(zeta: float, status: str) -> None:
    rel = {"G1": ringdown(zeta), "G2": 0.1 * ringdown(zeta)}
    v = damping_verdict(T, rel, t_start=0.0)
    assert v.status == status and v.element == "G1"


def test_damping_verdict_cases() -> None:
    assert damping_verdict(T, {}, 0.0).status == "info"
    assert "too few" in damping_verdict(T, {"G1": T}, 9.999).detail
    assert "fewer than three" in damping_verdict(T, {"G1": np.exp(-T)}, 0).detail


def test_coi_and_angle_spread() -> None:
    a = {"G1": np.full(3, 1.0), "G2": np.full(3, -1.0)}
    rel = coi_relative(a, {"G1": 3.0, "G2": 1.0})
    assert rel["G1"][0] == pytest.approx(0.5) and rel["G2"][0] == pytest.approx(-1.5)
    assert coi_relative({}, {}) == {}
    t = np.array([0.0, 1.0, 2.0])
    for deg, status in [
        (60, "good"),
        (100, "warning"),
        (150, "serious"),
        (200, "critical"),
    ]:
        x = math.radians(deg) / 2
        v = angle_verdict(t, {"G1": np.array([0, x, 0]), "G2": np.array([0, -x, 0])})
        assert v.status == status and v.t == 1.0 and v.value == pytest.approx(deg)
    assert angle_verdict(t, {"G1": t}).status == "info"


def test_voltage_speed_init() -> None:
    t = np.array([0.0, 1.0])
    cases = [(1.01, "good"), (0.92, "warning"), (1.15, "serious"), (0.5, "critical")]
    for x, status in cases:
        v = voltage_verdict(t, {"B1": np.array([1.0, 1.0]), "B2": np.array([1.0, x])})
        assert v.status == status and v.element == "B2"
    assert voltage_verdict(t, {}).status == "info"
    for x, status in [(1e-4, "good"), (2e-3, "info"), (-0.01, "serious")]:
        assert speed_verdict(t, {"G1": np.array([0.0, x])}).status == status
    assert speed_verdict(t, {}).status == "info"
    for res, status in [(1e-12, "good"), (1e-6, "warning"), (1e-2, "serious")]:
        assert init_verdict({"init_residual": res}).status == status
    assert init_verdict(None).status == "info"
    assert init_verdict({"init_residual": "x"}).value is None


def test_weights_and_events(registry: SchemaRegistry) -> None:
    net = {"generator_array": [{"uid": 1, "name": "G1"}, {"uid": 2, "name": "G2"}]}
    dyn = {
        "sixth_array": [{"generator": 1, "h": 6.5, "mbase": 900}, {"generator": 9}],
        "event_array": [{"time": 1.0}, {"time": 1.1}, {"name": "no time"}],
    }
    assert machine_weights(registry, net, dyn) == {"G1": 6.5 * 900}
    assert last_event_time(dyn) == 1.1
    assert last_event_time({}) == 0.0


def test_no_trajectory(tmp_path: Path, registry: SchemaRegistry) -> None:
    assert screen_cached(tmp_path, registry) is None
    assert ScreeningOutputChecker(registry).check(tmp_path) is None


def test_kundur_run_verdicts(
    client: TestClient, settings: Settings, engine: Path
) -> None:
    del engine
    ws = open_case(client, settings, "kundur_k2a")
    r = client.post(f"/api/workspaces/{ws}/runs", json={"t_end": 10, "dt": 0.01})
    info = wait_run(client, ws, r.json()["id"])
    assert info["state"] == "finished", info
    check = info["output_check"]
    assert check["checker"] == "screening"
    by = {v["id"]: v for v in check["verdicts"]}
    assert set(by) == {"init", "angle_spread", "damping", "voltage", "speed"}
    assert by["init"]["status"] == "good"
    # the 100 ms bolted fault at B1 is survived: synchronous, damped
    assert by["angle_spread"]["status"] in ("good", "warning")
    assert by["angle_spread"]["value"] < 120
    assert by["damping"]["value"] is not None and by["damping"]["value"] > 0
    # the second poll is served from the cache
    again = client.get(f"/api/workspaces/{ws}/runs/{info['id']}").json()
    assert again["output_check"] == check


def test_machine_init_and_response() -> None:
    t = np.linspace(0, 4, 401)
    still = np.zeros_like(t)
    assert machine_init(t, still, still, 1.0).status == "good"
    drift = 0.05 * t
    v = machine_init(t, drift, still, 1.0)
    assert v.status == "serious" and "drift" in v.detail
    assert machine_init(t, still, still, 0.0).status == "good"
    assert machine_init(t[:1], still[:1], still[:1], 1.0).status == "info"
    swing = np.where(t > 1, np.radians(60) * np.sin(3 * (t - 1)), 0.0)
    assert machine_response(swing, still, t, 1.0).status == "good"
    big = np.where(t > 1, np.radians(150), 0.0)
    assert machine_response(big, still, t, 1.0).status == "serious"
    run_away = np.where(t > 1, np.radians(400) * (t - 1), 0.0)
    assert machine_response(run_away, still, t, 1.0).status == "critical"
    settling = np.full_like(t, 2e-3)
    short = machine_response(swing, settling, t, 1.0)
    assert short.status == "info" and "needs >= 11 s" in short.detail
    assert machine_response(big, settling, t, 1.0).status == "serious"
    assert needed_horizon(1.0, 4.0) == 11 and needed_horizon(0.0, 12.0) == 24
    fast = np.full_like(t, 0.01)
    assert machine_response(swing, fast, t, 1.0).status == "serious"
    assert machine_response(swing, still, t, 4.0).status == "info"
    assert worst("good", "info") == "good" and worst("info") == "info"
    assert bus_final(1.0).status == "good" and bus_final(0.7).status == "critical"
    assert bus_final(0.92).status == "warning" and bus_final(1.2).status == "serious"
    assert first_event_time({"event_array": [{"time": 2.0}, {"time": 1.0}]}) == 1.0
    assert first_event_time({}) == 0.0


def test_kundur_run_health(
    client: TestClient, settings: Settings, engine: Path
) -> None:
    del engine
    ws = open_case(client, settings, "kundur_k2a")
    r = client.post(f"/api/workspaces/{ws}/runs", json={"t_end": 12, "dt": 0.01})
    info = wait_run(client, ws, r.json()["id"])
    h = client.get(f"/api/workspaces/{ws}/runs/{info['id']}/health").json()
    assert h["has_events"] and h["current"]
    assert set(h["machines"]) == {"G1", "G2", "G3", "G4"}
    assert all(m["init"]["status"] == "good" for m in h["machines"].values())
    # 12 s (11 s after the fault): every plant passes its quick test
    assert all(m["response"]["status"] == "good" for m in h["machines"].values()), h
    # 3 s: still settling, so not judged and the horizon needed is named
    r3 = client.post(f"/api/workspaces/{ws}/runs", json={"t_end": 3, "dt": 0.01})
    short = wait_run(client, ws, r3.json()["id"])
    h3 = client.get(f"/api/workspaces/{ws}/runs/{short['id']}/health").json()
    g1 = h3["machines"]["G1"]["response"]
    assert g1["status"] in ("info", "good"), g1
    if g1["status"] == "info":
        assert "run too short (needs >= 11 s" in g1["detail"]
    assert h["buses"]["B7"]["value"] > 0.8
    # an edited workspace no longer matches the run's inputs
    doc = client.get(f"/api/workspaces/{ws}").json()["dynamic"]
    doc["event_array"] = []
    client.put(f"/api/workspaces/{ws}/dynamic", json=doc)
    h2 = client.get(f"/api/workspaces/{ws}/runs/{info['id']}/health").json()
    assert not h2["current"]
    assert client.get(f"/api/workspaces/{ws}/runs/nope/health").status_code == 404


def test_run_without_events(
    client: TestClient, settings: Settings, engine: Path
) -> None:
    del engine
    ws = open_case(client, settings, "kundur_k2a")
    doc = client.get(f"/api/workspaces/{ws}").json()["dynamic"]
    doc["event_array"] = []
    client.put(f"/api/workspaces/{ws}/dynamic", json=doc)
    r = client.post(f"/api/workspaces/{ws}/runs", json={"t_end": 1, "dt": 0.01})
    info = wait_run(client, ws, r.json()["id"])
    h = client.get(f"/api/workspaces/{ws}/runs/{info['id']}/health").json()
    assert not h["has_events"]
    assert h["machines"]["G1"]["response"]["status"] == "info"
    assert h["machines"]["G1"]["init"]["status"] == "good"
