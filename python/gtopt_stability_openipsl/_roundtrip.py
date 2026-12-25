# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Round trip: the hand-built OpenIPSL cases against their export.

``cases/openipsl_*`` pair a ``dyn.json`` (the gtopt side) with a
hand-written OpenIPSL wrapper (``reference/*.mo``).  Exporting the
``dyn.json`` must give the same model: :data:`PAIRS` lists them,
:func:`write_snapshots` flattens the hand-written side into JSON
snapshots (needs an OpenIPSL tree; run
``python -m gtopt_stability_openipsl._roundtrip --openipsl DIR``), and
the tests compare the export with the snapshots
(``tests/test_openipsl_roundtrip.py``).  The load flow of the export is
taken from the hand-written model's start values
(:func:`pf_from_snapshot`), so only the mapping is under test.
"""

from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from gtopt_stability_openipsl._case import BusPoint, Case, PowerFlow
from gtopt_stability_openipsl._compare_model import (
    class_defaults,
    from_json_value,
    snapshot,
)

REPO = Path(__file__).resolve().parents[2]
CASES = REPO / "cases"
SNAPSHOTS = REPO / "python" / "tests" / "data" / "openipsl_flat"

_PSSE = [
    "ac8b",
    "dc4b",
    "esac1a",
    "esdc1a",
    "esst1a",
    "exac1",
    "exac2",
    "gast",
    "genroe",
    "genrou",
    "gensae",
    "gensal",
    "hygov",
    "ieeeg1",
    "ieeest",
    "ieeet1",
    "ieeex1",
    "pss1a",
    "pss2b",
    "scrx",
    "sexs",
    "tgov1",
]
_REEC = [
    "CurrentLimitCircle",
    "CurrentLimitP",
    "CurrentLimitQ",
    "VoltageControl",
    "VoltageControlP",
    "VoltageDipInjection",
    "VoltageDipTiqHold",
    "VoltageQControl",
]


@dataclass(frozen=True)
class Pair:
    """A ``dyn.json`` and the hand-written model it must export to."""

    case: str  # cases/<case>
    dyn: str  # file in the case dir
    wrapper: str | None  # reference/<file> (None: an OpenIPSL test itself)
    model: str  # qualified model name

    @property
    def key(self) -> str:
        """The snapshot file stem."""
        return f"{self.case}__{self.dyn.removesuffix('.json').removesuffix('.dyn')}"


PAIRS: tuple[Pair, ...] = (
    *(
        Pair("openipsl_psse", f"{x}.dyn.json", f"{x.upper()}_Z.mo", f"{x.upper()}_Z")
        for x in _PSSE
    ),
    Pair("openipsl_esac7b", "openipsl_esac7b.dyn.json", "AC7B_Z.mo", "AC7B_Z"),
    Pair("openipsl_esst4b", "openipsl_esst4b.dyn.json", "ESST4B_Z.mo", "ESST4B_Z"),
    Pair("openipsl_ggov1", "openipsl_ggov1.dyn.json", "GGOV1_Z.mo", "GGOV1_Z"),
    *(
        Pair("openipsl_reeca1", f"{x}.dyn.json", "REECA1_Z.mo", f"REECA1_Z.REECA1{x}_Z")
        for x in _REEC
    ),
    *(
        Pair("openipsl_reecb1", f"{x}.dyn.json", "REECB1_Z.mo", f"REECB1_Z.REECB1{x}")
        for x in _REEC
    ),
    Pair(
        "openipsl_repca1",
        "PVPlant.dyn.json",
        None,
        "OpenIPSL.Tests.Renewable.PSSE.PVPlant",
    ),
    *(
        Pair(
            "openipsl_repca1",
            f"PVPlant{x}.dyn.json",
            "REPCA1_Z.mo",
            f"REPCA1_Z.PVPlant{x}",
        )
        for x in ("Q", "QP", "V", "VD")
    ),
)


def pf_from_snapshot(snap: dict[str, Any], case: Case) -> PowerFlow:
    # pylint: disable=too-many-locals
    """The load flow the hand-written model starts from: the start values
    (``v_0``, ``angle_0``, ``P_0``, ``Q_0``) of the devices at each bus."""
    comps = snap["components"]
    eff = {
        p: {k: from_json_value(v) for k, v in c["effective"].items()}
        for p, c in comps.items()
    }
    at_bus: dict[str, list[str]] = {}
    for a, b in snap["connections"]:
        for x, y in ((a, b), (b, a)):
            ca = x.rpartition(".")[0]
            cb, _, pb = y.rpartition(".")
            if (
                pb == "p"
                and comps.get(cb, {}).get("cls") == "OpenIPSL.Electrical.Buses.Bus"
            ):
                at_bus.setdefault(cb, []).append(ca)
    dyn = case.dyn
    by_gen: dict[int, str] = {}
    for arr in (
        "gencls_array",
        "genrou_array",
        "gensal_array",
        "genroe_array",
        "gensae_array",
    ):
        for r in dyn.get(arr) or []:
            by_gen[int(r["generator"])] = str(r["name"])
    gen_names: dict[int, list[str]] = {}
    for g in case.array("net", "generator_array"):
        gen_names.setdefault(int(g["bus"]), []).extend(
            [by_gen.get(int(g["uid"]), ""), str(g["name"])]
        )
    buses: dict[int, BusPoint] = {}
    for b in case.array("net", "bus_array"):
        name = str(b["name"])
        point = None
        for dev in [*gen_names.get(int(b["uid"]), []), *at_bus.get(name, [])]:
            e = eff.get(dev, {})
            ex = comps.get(dev, {}).get("explicit", {})
            if "angle_0" in ex and "P_0" in ex and "v_0" in e:
                point = BusPoint(float(e["v_0"]), float(e["angle_0"]))
                break
        if point is None:
            e = eff.get(name, {})
            point = BusPoint(float(e.get("v_0", 1.0)), float(e.get("angle_0", 0.0)))
        buses[int(b["uid"])] = point
    gens: dict[int, tuple[float, float]] = {}
    for g in case.array("net", "generator_array"):
        name = by_gen.get(int(g["uid"]), str(g["name"]))
        ge = eff.get(name)
        if ge is None or "P_0" not in ge:
            gens[int(g["uid"])] = (float(g.get("pgen", 0.0)), 0.0)
            continue
        gens[int(g["uid"])] = (
            float(ge["P_0"]) / 1e6,
            float(ge.get("Q_0", 0.0)) / 1e6,
        )
    return PowerFlow(buses=buses, gens=gens, source="hand-written model start values")


def write_snapshots(openipsl: Path, out: Path = SNAPSHOTS) -> list[Path]:
    # pylint: disable=too-many-locals
    """Flatten every hand-written model of :data:`PAIRS` into *out*."""
    from gtopt_stability_openipsl import _mapping as mp  # pylint: disable=import-outside-toplevel
    from gtopt_stability_openipsl._export import (  # pylint: disable=import-outside-toplevel
        BREAKER,
        BUS,
        CSVGN1,
        FAULT,
        LOAD,
        PWCURRENT,
        PWLINE,
        PWVOLTAGE,
        SHUNT,
        TRAFO,
    )
    from gtopt_stability_openipsl._moparse import Library, flatten  # pylint: disable=import-outside-toplevel

    out.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    classes: set[str] = {
        BUS,
        PWLINE,
        TRAFO,
        SHUNT,
        LOAD,
        FAULT,
        BREAKER,
        CSVGN1,
        PWCURRENT,
        PWVOLTAGE,
        mp.GENCLS_CLS,
        mp.INFINITE_BUS_CLS,
        *(m.cls for m in mp.MACHINES.values()),
        *(
            c.cls
            for t in (mp.EXCITERS, mp.GOVERNORS, mp.STABILISERS)
            for c in t.values()
        ),
        mp.PSS + "PSS2B",
        mp.REN + "PV",
        mp.REN + "Wind",
        mp.REN + "InverterInterface.REGCA1",
        mp.REN + "ElectricalController.REECA1",
        mp.REN + "ElectricalController.REECB1",
        mp.REN + "PlantController.REPCA1",
    }
    lib = Library(openipsl)
    for pair in PAIRS:
        if pair.wrapper is not None:
            lib.add_file(CASES / pair.case / "reference" / pair.wrapper)
        fm = flatten(lib, pair.model)
        snap = snapshot(fm)
        snap["source"] = {
            "case": pair.case,
            "dyn": pair.dyn,
            "wrapper": pair.wrapper,
        }
        path = out / f"{pair.key}.json"
        path.write_text(
            json.dumps(snap, indent=1, sort_keys=True) + "\n", encoding="utf-8"
        )
        written.append(path)
        classes.update(c.cls for c in fm.components.values())
    params = {c: sorted(lib.class_parameters(c)[0]) for c in sorted(classes)}
    path = out / "class_params.json"
    path.write_text(
        json.dumps(params, indent=1, sort_keys=True) + "\n", encoding="utf-8"
    )
    written.append(path)
    path = out / "class_defaults.json"
    path.write_text(
        json.dumps(class_defaults(lib, classes), indent=1, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    written.append(path)
    return written


def main(argv: Sequence[str] | None = None) -> int:
    """Regenerate the snapshots."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument(
        "--openipsl",
        type=Path,
        default=Path.home() / "data" / "fuentes" / "openipsl" / "OpenIPSL",
        help="directory holding OpenIPSL/package.mo",
    )
    ap.add_argument("--out", type=Path, default=SNAPSHOTS)
    args = ap.parse_args(argv)
    if not (args.openipsl / "OpenIPSL" / "package.mo").is_file():
        print(f"no OpenIPSL tree under {args.openipsl}", file=sys.stderr)
        return 2
    for p in write_snapshots(args.openipsl, args.out):
        print(p)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
