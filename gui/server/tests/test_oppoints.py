# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Operating points (§4.5): listing, fingerprints, apply, refused runs."""

from __future__ import annotations

import io
import json
from pathlib import Path
from typing import Any

import pyarrow.parquet as pq
import pytest
from fastapi.testclient import TestClient

from stabgui.config import Settings
from stabgui.fingerprint import GTOPT_ALGO
from stabgui.oppoints import (
    MANIFEST_FILE,
    OperatingPoint,
    PointError,
    PointStore,
    apply_point,
    parse_points,
    point_id,
)

from .conftest import open_case, stand_in_fingerprint, wait_run

NET: dict[str, Any] = {
    "options": {"s_base": 100, "f_base": 50},
    "bus_array": [
        {"uid": 1, "name": "B1", "type": "slack", "voltage": 20},
        {"uid": 2, "name": "B2", "type": "pq", "voltage": 20},
    ],
    "line_array": [{"uid": 1, "name": "L", "bus_a": 1, "bus_b": 2, "x": 0.1}],
    "generator_array": [
        {"uid": 1, "name": "G1", "bus": 1, "pgen": 10},
        {"uid": 2, "name": "G2", "bus": 2, "pgen": 5},
    ],
    "demand_array": [{"uid": 1, "name": "D", "bus": 2, "p": 15, "q": 1}],
}
DYN: dict[str, Any] = {
    "gencls_array": [
        {"uid": 1, "name": "G1.gen", "generator": 1},
        {"uid": 2, "name": "G2.gen", "generator": 2},
    ]
}


def test_parse_and_ids() -> None:
    """One point, a list or a wrapper; bad content is a PointError."""
    one = {"scenario": 1, "stage": 3, "block": 17, "generator": [{"uid": 1, "p": 5}]}
    assert len(parse_points(one)) == 1
    assert len(parse_points([one, one])) == 2
    assert len(parse_points({"operating_points": [one]})) == 1
    with pytest.raises(PointError):
        parse_points({"generator": "x"})
    with pytest.raises(PointError, match="no generator"):
        parse_points({"block": 1})
    p = OperatingPoint.model_validate(one)
    assert point_id("a b", 0, p) == "a_b:s1-t3-b17"
    assert point_id("f", 4, OperatingPoint()) == "f:#4"


def test_apply_point() -> None:
    """Setpoints, an out-of-service unit, lines, slack and capacitors."""
    p = OperatingPoint.model_validate(
        {
            "generator": [
                {"uid": 1, "p": 12, "q": 3, "vset": 1.02},
                {"uid": 2, "status": 0},
            ],
            "demand": [{"uid": 1, "p": 12}],
            "line": [{"uid": 1, "in_service": True, "tap": 1.0125}],
            "bus": [{"uid": 2, "slack": True}],
            "capacitor": [{"uid": 1, "steps": 2}],
        }
    )
    net, dyn, notes = apply_point(NET, DYN, p)
    assert net["generator_array"] == [
        {"uid": 1, "name": "G1", "bus": 1, "pgen": 12, "qgen": 3, "v_set": 1.02}
    ]
    assert [e["uid"] for e in dyn["gencls_array"]] == [1]
    assert net["demand_array"][0] == {"uid": 1, "name": "D", "bus": 2, "p": 12, "q": 1}
    assert net["line_array"][0]["tap"] == 1.0125 and net["line_array"][0]["active"]
    assert [b["type"] for b in net["bus_array"]] == ["pv", "slack"]
    assert len(notes) == 2 and NET["generator_array"][0]["pgen"] == 10
    with pytest.raises(PointError, match="no generator 9, bus 7"):
        apply_point(
            NET,
            DYN,
            OperatingPoint.model_validate(
                {"generator": [{"uid": 9}], "bus": [{"uid": 7}]}
            ),
        )


def test_point_store(tmp_path: Path) -> None:
    """Upload, import from a gtopt output dir, listing with verdicts."""
    store = PointStore(tmp_path)
    assert store.all() == []
    fp = stand_in_fingerprint(NET)
    ok = {
        "fingerprint": {"network": fp},
        "block": 1,
        "generator": [{"uid": 2, "status": 0}],
    }
    store.add("a.json", json.dumps(ok).encode())
    with pytest.raises(PointError):
        store.add("bad.json", b"not json")
    out = tmp_path / "gtopt_out"
    (out / "operating_points").mkdir(parents=True)
    (out / "operating_points" / "b2.json").write_text(
        json.dumps({**ok, "block": 2, "fingerprint": {"network": "xxh3:1"}})
    )
    (out / "junk.json").write_text("[1]")
    assert store.import_path(out) == 1
    with pytest.raises(PointError, match="no operating points"):
        store.import_path(out / "junk.json")
    (store.dir / "broken.json").write_text("{")
    listing = {p.id: p for p in store.listing(fp)}
    assert listing["a:b1"].match == "match" and listing["a:b1"].out_of_service == 1
    assert listing["b2:b2"].match == "unknown"
    # no case fingerprint (engine without --fingerprint): nothing verifies
    assert {p.match for p in store.listing(None)} == {"unknown"}
    assert store.get("a:b1").block == 1
    with pytest.raises(PointError):
        store.get("nope")


def test_manifest_fingerprints(tmp_path: Path) -> None:
    """A point without a fingerprint takes its stage's from the manifest."""
    out = tmp_path / "gtopt_out"
    out.mkdir()
    hexfp = stand_in_fingerprint(NET).rsplit(":", 1)[1]
    (out / MANIFEST_FILE).write_text(
        json.dumps(
            {
                "network_fingerprints": [
                    {"stage_uid": 1, "network": hexfp},
                    {"stage_uid": 2, "network": "0" * 64},
                    "junk",
                ]
            }
        )
    )
    point = {"generator": [{"uid": 1, "p": 3}]}
    (out / "ops.json").write_text(
        json.dumps(
            [{**point, "stage": 1}, {**point, "stage": 2}, {**point, "stage": 9}, point]
        )
    )
    store = PointStore(tmp_path / "ws")
    (tmp_path / "ws").mkdir()
    assert store.import_path(out) == 4
    assert store.stage_fingerprints() == {1: hexfp, 2: "0" * 64}
    verdicts = [p.match for p in store.listing(stand_in_fingerprint(NET))]
    assert verdicts == ["match", "mismatch", "unknown", "unknown"]


def _upload(client: TestClient, ws: str, name: str, data: Any) -> Any:
    return client.post(
        f"/api/workspaces/{ws}/operating-points/upload",
        files={
            "file": (name, io.BytesIO(json.dumps(data).encode()), "application/json")
        },
    )


def _check_not_coherent(client: TestClient, ws: str, run_id: str) -> None:
    """Exports and health of a NOT COHERENT run say so."""
    # its exports say so in the file
    url = f"/api/workspaces/{ws}/runs/{run_id}/trajectory"
    csv = client.get(url, params={"columns": ["G1.delta"], "fmt": "csv"})
    assert csv.status_code == 200, csv.text
    assert csv.headers["x-gtopt-coherence"] == "NOT COHERENT with case"
    assert "NOT_COHERENT" in csv.headers["content-disposition"]
    assert csv.text.splitlines()[0].startswith('"NOT_COHERENT_with_case"')
    parquet = client.get(url, params={"columns": ["G1.delta"], "fmt": "parquet"})
    meta = pq.read_table(io.BytesIO(parquet.content)).schema.metadata
    assert b"differs" in meta[b"NOT_COHERENT_with_case"]
    nc = client.get(f"/api/workspaces/{ws}/runs/{run_id}/health").json()
    assert "differs" in nc["not_coherent"]


def test_api_points_and_refused_run(  # pylint: disable=too-many-locals
    client: TestClient, settings: Settings, engine: Path, engine_fp: None
) -> None:
    """A matching point runs; a mismatch is refused, or runs NOT COHERENT."""
    del engine, engine_fp
    ws = open_case(client, settings, "kundur_k2a_lib")
    net = client.get(f"/api/workspaces/{ws}").json()["network"]
    other = json.loads(json.dumps(net))
    other["line_array"][0]["x"] *= 1.1
    gens = [
        {"uid": g["uid"], "p": round(g["pgen"] * 0.9, 2)}
        for g in net["generator_array"]
    ]
    dems = [
        {"uid": d["uid"], "p": round(d["p"] * 0.9, 2), "q": round(d["q"] * 0.9, 2)}
        for d in net["demand_array"]
    ]
    pts = [
        {
            "fingerprint": {"network": stand_in_fingerprint(fp_net)},
            "block": block,
            "generator": gens,
            "demand": dems,
        }
        for block, fp_net in ((1, net), (2, other))
    ]
    assert _upload(client, ws, "mine.json", pts).json() == {"added": 2}
    data = client.get(f"/api/workspaces/{ws}/operating-points").json()
    assert data["algorithm"] == GTOPT_ALGO and data["unavailable"] is None
    by_id = {p["id"]: p for p in data["points"]}
    assert by_id["mine:b1"]["match"] == "match"
    assert by_id["mine:b2"]["match"] == "mismatch"
    refused = client.post(
        f"/api/workspaces/{ws}/runs", json={"t_end": 0.5, "operating_point": "mine:b2"}
    )
    assert refused.status_code == 409 and "refused" in refused.json()["detail"]
    allowed = client.post(
        f"/api/workspaces/{ws}/runs",
        json={
            "t_end": 0.5,
            "operating_point": "mine:b2",
            "allow_network_mismatch": True,
        },
    ).json()
    assert any("mismatch allowed" in n for n in allowed["notes"])
    assert "differs from the case's" in allowed["not_coherent"]
    done = wait_run(client, ws, allowed["id"])
    log = client.get(f"/api/workspaces/{ws}/runs/{allowed['id']}").json()["log"]
    assert done["state"] == "finished", (done, log[-600:])
    _check_not_coherent(client, ws, allowed["id"])
    r = client.post(
        f"/api/workspaces/{ws}/runs", json={"t_end": 0.5, "operating_point": "mine:b1"}
    ).json()
    info = wait_run(client, ws, r["id"])
    assert info["state"] == "finished" and info["not_coherent"] is None, info
    run_dir = settings.workdir / "workspaces" / ws / "runs" / r["id"]
    run_net = json.loads((run_dir / "network.json").read_text())
    assert run_net["generator_array"][0]["pgen"] == 630.0
    plain = client.get(
        f"/api/workspaces/{ws}/runs/{r['id']}/trajectory",
        params={"columns": ["G1.delta"], "fmt": "csv"},
    )
    assert "x-gtopt-coherence" not in plain.headers
    # the run's health compares the documents it was made from
    h = client.get(f"/api/workspaces/{ws}/runs/{r['id']}/health").json()
    assert h["current"] and h["not_coherent"] is None
    bad = client.post(
        f"/api/workspaces/{ws}/runs", json={"t_end": 0.5, "operating_point": "nope"}
    )
    assert bad.status_code == 400
    assert _upload(client, ws, "x.json", "{").status_code == 400
    imp = client.post(
        f"/api/workspaces/{ws}/operating-points/import",
        json={"path": str(settings.cases_root / "kundur_k2a_lib" / "operating_points")},
    )
    assert imp.json() == {"added": 3}
    assert (
        client.post(
            f"/api/workspaces/{ws}/operating-points/import", json={"path": "/etc"}
        ).status_code
        == 403
    )
    assert (
        client.post(
            f"/api/workspaces/{ws}/operating-points/import",
            json={"path": str(settings.cases_root / "kundur_k2a")},
        ).status_code
        == 400
    )
    assert client.get("/api/workspaces/nope/operating-points").status_code == 404


def test_shipped_examples_without_engine_fingerprint(
    client: TestClient, settings: Settings, no_engine_fp: None
) -> None:
    """Without the engine's --fingerprint nothing is verified (and runs from
    a point are refused): an explicit reason, never a substitute hash."""
    del no_engine_fp
    ws = open_case(client, settings, "kundur_k2a_lib")
    data = client.get(f"/api/workspaces/{ws}/operating-points").json()
    assert data["case_fingerprint"] is None
    assert "no --fingerprint" in data["unavailable"]
    assert {p["match"] for p in data["points"]} == {"unknown"}
    r = client.post(
        f"/api/workspaces/{ws}/runs",
        json={"t_end": 0.5, "operating_point": "example:s1-t1-b1"},
    )
    assert r.status_code == 409 and "cannot be verified" in r.json()["detail"]
