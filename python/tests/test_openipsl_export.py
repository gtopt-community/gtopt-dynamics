# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Unit tests of the OpenIPSL exporter: each element mapping."""

from __future__ import annotations

import cmath
import json
import math
from pathlib import Path
from typing import Any

import pytest

from gtopt_stability_openipsl import _mapping as mp
from gtopt_stability_openipsl._case import (
    BusPoint,
    Case,
    CaseError,
    PowerFlow,
    load_case,
    without_out_of_service,
)
from gtopt_stability_openipsl._export import (
    BREAKER,
    FAULT,
    LOAD,
    PWLINE,
    SHUNT,
    TRAFO,
    ExportOptions,
    UnsupportedError,
    branch_current,
    build_model,
    mapping_table,
    plan_export,
    read_switching_log,
    repc_vref,
)
from gtopt_stability_openipsl._mo import (
    Component,
    Model,
    NameTable,
    Raw,
    fmt,
    ident,
    render,
    semantics,
)
from gtopt_stability_openipsl._roundtrip import SNAPSHOTS

CLASS_PARAMS: dict[str, list[str]] = json.loads(
    (SNAPSHOTS / "class_params.json").read_text(encoding="utf-8")
)


# ---------------------------------------------------------------------------
# helpers


def smib(**dyn: Any) -> Case:
    """Two buses (G pv, INF slack), one line, one load on G."""
    net = {
        "options": {"name": "t", "s_base": 100.0, "f_base": 50.0},
        "bus_array": [
            {"uid": 1, "name": "G", "type": "pv"},
            {"uid": 2, "name": "INF", "type": "slack"},
        ],
        "line_array": [
            {
                "uid": 1,
                "name": "L",
                "bus_a": 1,
                "bus_b": 2,
                "r": 0.01,
                "x": 0.1,
                "b": 0.02,
            }
        ],
        "generator_array": [
            {"uid": 1, "name": "G1", "bus": 1, "pgen": 50.0},
            {"uid": 2, "name": "G2", "bus": 2, "pgen": 0.0},
        ],
        "demand_array": [{"uid": 1, "name": "D", "bus": 1, "p": 20.0, "q": 5.0}],
    }
    return Case(net=net, dyn=dict(dyn))


PF = PowerFlow(
    buses={1: BusPoint(1.02, 0.1), 2: BusPoint(1.0, 0.0)},
    gens={1: (50.0, 10.0), 2: (-29.0, 3.0)},
    source="test",
)

GENROU = {
    "uid": 1,
    "name": "M1",
    "generator": 1,
    "mbase": 200.0,
    "td0p": 7.0,
    "td0pp": 0.03,
    "tq0p": 0.75,
    "tq0pp": 0.05,
    "h": 3.0,
    "d": 0.0,
    "xd": 2.1,
    "xq": 2.0,
    "xdp": 0.3,
    "xqp": 0.5,
    "xdpp": 0.2,
    "xl": 0.15,
    "s10": 0.1,
    "s12": 0.4,
}


def export(case: Case, **opts: Any):  # type: ignore[no-untyped-def]
    o = ExportOptions(**opts)
    plan = plan_export(case, o)
    return build_model(plan, PF, o)


# ---------------------------------------------------------------------------
# rendering


def test_ident_and_names() -> None:
    assert ident("T1-4") == "T1_4"
    assert ident("1abc") == "x1abc"
    assert ident("model") == "model_"
    assert ident("") == "x"
    names = NameTable({"SysData"})
    assert names.take("a b", "bus") == "a_b"
    assert names.take("a-b", "bus") == "a_b_2"
    assert names.take("SysData", "bus") == "SysData_2"
    assert ("bus", "a-b", "a_b_2") in names.renamed


def test_fmt_values() -> None:
    assert fmt(True) == "true"
    assert fmt(3) == "3"
    assert fmt(math.inf) == "Modelica.Constants.inf"
    assert fmt(-math.inf) == "-Modelica.Constants.inf"
    assert fmt(1e60) == "Modelica.Constants.inf"
    assert fmt(complex(1, -2)) == "Complex(1.0, -2.0)"
    assert fmt('a"b') == '"a\\"b"'
    assert fmt(Raw("x.v")) == "x.v"
    with pytest.raises(ValueError):
        fmt(math.nan)
    with pytest.raises(TypeError):
        fmt([1])  # type: ignore[arg-type]


def test_render_nested_and_redeclare() -> None:
    m = Model(name="M", header=["h"], experiment={"StopTime": 1.0})
    m.add(Component("A.B", "sys", {"S_b": 1e8}, inner=True))
    c = Component("P", "pv", {"k": 1.0})
    c.sub["R"] = Component("Q", "R", {"x": 2.0}, redeclare=True)
    c.sub["S"] = Component("Q", "S", {"y": True})
    m.add(c)
    m.connect("pv.p", "bus.p")
    text = render(m)
    assert "// h" in text and "model M" in text and "end M;" in text
    assert "inner A.B sys(" in text
    assert "redeclare Q R(\n" in text and "S(\n" in text
    assert "connect(pv.p, bus.p);" in text
    assert "experiment(StopTime=1.0)" in text
    with pytest.raises(ValueError):
        m.add(Component("X", "pv"))


# ---------------------------------------------------------------------------
# tables


ALL_MAPS = [
    *((cm.class_for({}), cm) for cm in mp.EXCITERS.values()),
    *((cm.class_for({}), cm) for cm in mp.GOVERNORS.values()),
    *((cm.class_for({}), cm) for cm in mp.STABILISERS.values()),
]


@pytest.mark.parametrize("cls,cm", ALL_MAPS, ids=[cm.array for _, cm in ALL_MAPS])
def test_control_parameters_exist_in_openipsl(cls: str, cm: mp.ControlMap) -> None:
    """Every mapped name is a parameter of the OpenIPSL class (snapshot)."""
    params = set(CLASS_PARAMS[cls])
    for p in cm.params:
        assert p.oipsl in params, f"{cls} has no parameter {p.oipsl}"


@pytest.mark.parametrize("mm", list(mp.MACHINES.values()), ids=list(mp.MACHINES))
def test_machine_parameters_exist_in_openipsl(mm: mp.MachineMap) -> None:
    params = set(CLASS_PARAMS[mm.cls])
    for p in mm.params:
        assert p.oipsl in params


@pytest.mark.parametrize(
    "cls,table",
    [
        (mp.REN + "InverterInterface.REGCA1", mp.REGCA_PARAMS),
        (mp.REN + "ElectricalController.REECA1", mp.REECA_PARAMS),
        (mp.REN + "ElectricalController.REECB1", mp.REECB_PARAMS),
        (mp.REN + "PlantController.REPCA1", mp.REPCA_PARAMS),
        (mp.PSS + "PSS2B", mp.PSS2B_EXTRA),
    ],
)
def test_converter_parameters_exist_in_openipsl(
    cls: str, table: tuple[mp.P, ...]
) -> None:
    params = set(CLASS_PARAMS[cls])
    for p in table:
        assert p.oipsl in params, f"{cls} has no parameter {p.oipsl}"


def test_defaults_fill_missing_fields() -> None:
    """A record with only its uid: every parameter from the engine default."""
    for table in (mp.EXCITERS, mp.GOVERNORS, mp.STABILISERS):
        for cm in table.values():
            mods = cm.modifiers({"uid": 1, "name": "x", "generator": 1})
            assert len(mods) == len(cm.params)


def test_conversions() -> None:
    est4b = mp.EXCITERS["esst4b_array"].modifiers({"thetap": 90.0})
    assert est4b["THETAP"] == pytest.approx(math.pi / 2)
    g1 = mp.GOVERNORS["ieeeg1_array"].modifiers({"t1": 0.0, "t3": 0.1})
    assert g1["T_1"] == 1e-8 and g1["T_3"] == 0.1
    scrx = mp.EXCITERS["scrx_array"].modifiers({"cswitch": 1})
    assert scrx["C_SWITCH"] is True
    ac8b = mp.EXCITERS["esac8b_array"].modifiers({})
    assert ac8b["VPID_MAX"] == math.inf and ac8b["VPID_MIN"] == -math.inf
    pss1a = mp.STABILISERS["pss1a_array"].modifiers({"a1": 0.5})
    assert pss1a["A_1"] == 0.5 and pss1a["A_3"] == 0.0
    dc4b = mp.EXCITERS["esdc4b_array"].modifiers({})
    assert dc4b["UEL"] == 1 and dc4b["OEL"] == 1
    with pytest.raises(KeyError):
        mp.P("X", "x").value({})


def test_pss2_class_choice() -> None:
    cm = mp.STABILISERS["pss2a_array"]
    assert cm.class_for({}).endswith("PSS2A")
    assert cm.class_for({"t10": 0.0}).endswith("PSS2B")
    assert cm.warnings({}) and not cm.warnings({"t11": 0.0})


@pytest.mark.parametrize(
    "flags,q",
    [
        ((1, 0, 0, None), 0),
        ((0, 0, 0, None), 1),
        ((0, 0, 1, None), 2),
        ((0, 1, 1, None), 3),
        ((0, 0, 0, 0), 4),
        ((0, 0, 0, 1), 5),
        ((0, 1, 1, 0), 6),
        ((0, 1, 1, 1), 7),
        ((0, 1, 0, None), None),
        ((1, 0, 0, 1), None),
    ],
)
def test_q_functionality(
    flags: tuple[int, int, int, int | None], q: int | None
) -> None:
    assert mp.q_functionality(*flags) == q


def test_mapping_table_lists_everything() -> None:
    text = mapping_table()
    for array in (
        *mp.MACHINES,
        *mp.EXCITERS,
        *mp.GOVERNORS,
        *mp.STABILISERS,
        *mp.UNSUPPORTED_ARRAYS,
    ):
        assert f"`{array}`" in text


# ---------------------------------------------------------------------------
# network


def test_network_mapping() -> None:
    case = smib(genrou_array=[GENROU])
    case.net["bus_array"][0].update(g_shunt=1.0, b_shunt=20.0)
    case.net["line_array"].append(
        {
            "uid": 2,
            "name": "T",
            "bus_a": 2,
            "bus_b": 1,
            "r": 0.0,
            "x": 0.05,
            "b": 0.04,
            "tap": 1.05,
            "shift": 30.0,
        }
    )
    m = export(case).model
    line = m.components["L"]
    assert line.cls == PWLINE
    assert line.mods == {"R": 0.01, "X": 0.1, "G": 0.0, "B": 0.01}
    t = m.components["T"]
    assert t.cls == TRAFO
    assert t.mods["t1"] == 1.05 and t.mods["ANG1"] == pytest.approx(math.pi / 6)
    assert t.mods["B"] == pytest.approx(0.04 / (2 * 1.05**2))
    assert m.components["T_b_to"].mods == {"G": 0.0, "B": 0.02}
    sh = m.components["G_shunt"]
    assert sh.cls == SHUNT and sh.mods == {"G": 0.01, "B": 0.2}
    sem = semantics(m)
    assert (
        frozenset({"G.p", "L.p", "D.p", "M1.p", "G_shunt.p", "T.n", "T_b_to.p"})
        in sem.pin_sets
    )
    # the slack without a machine is an infinite bus at its load-flow point
    inf = m.components["G2"]
    assert inf.cls == mp.INFINITE_BUS_CLS
    assert inf.mods["P_0"] == pytest.approx(-29e6) and inf.mods["v_0"] == 1.0


def test_zero_impedance_and_inactive_branches() -> None:
    case = smib(genrou_array=[GENROU])
    case.net["line_array"] += [
        {"uid": 2, "name": "Z", "bus_a": 1, "bus_b": 2, "r": 0.0, "x": 0.0},
        {
            "uid": 3,
            "name": "OFF",
            "bus_a": 1,
            "bus_b": 2,
            "r": 0.0,
            "x": 0.1,
            "active": False,
        },
    ]
    m = export(case).model
    assert m.components["Z"].mods["X"] == 1e-9
    assert "OFF" not in m.components
    case.net["options"]["zero_impedance"] = "open"
    assert "Z" not in export(case).model.components


def test_load_models() -> None:
    case = smib(
        genrou_array=[GENROU],
        zip_load_array=[
            {"uid": 1, "name": "z", "demand": 1, "pz": 0.5, "pi": 0.3, "qz": 1.0}
        ],
    )
    res = export(case)
    d = res.model.components["D"]
    assert d.cls == LOAD
    assert d.mods["a"] == complex(0.3, 0.0) and d.mods["b"] == complex(0.5, 1.0)
    assert d.mods["P_0"] == 20e6 and d.mods["v_0"] == 1.02
    assert any("PQBRAK" in w for w in res.plan.warnings)
    # no zip record: all constant impedance (the engine's default)
    d = export(smib(genrou_array=[GENROU])).model.components["D"]
    assert d.mods["a"] == complex(0, 0) and d.mods["b"] == complex(1, 1)


def test_exp_load() -> None:
    rec = {"uid": 1, "name": "e", "demand": 1, "np": 1.3, "nq": 3.0}
    case = smib(genrou_array=[GENROU], exp_load_array=[dict(rec)])
    case.dyn["event_array"] = [
        {
            "uid": 1,
            "name": "s",
            "time": 1.0,
            "type": "load_shed",
            "demand": 1,
            "fraction": 0.25,
        }
    ]
    res = export(case)
    d = res.model.components["D"]
    assert d.cls == "OpenIPSL.Electrical.Loads.PSAT.VoltageDependent"
    assert d.mods["alphap"] == 1.3 and d.mods["alphaq"] == 3.0
    assert d.mods["P_0"] == pytest.approx(15e6) and "a" not in d.mods
    shed = res.model.components["D_shed1"]
    assert shed.cls == d.cls and shed.mods["alphap"] == 1.3
    assert any("vlow" in w for w in res.plan.warnings)
    assert not res.plan.issues
    # frequency terms: unsupported, dropped with --skip-unsupported
    case = smib(genrou_array=[GENROU], exp_load_array=[{**rec, "kpf": 1.5}])
    with pytest.raises(UnsupportedError, match="kpf"):
        plan_export(case, ExportOptions())
    plan = plan_export(case, ExportOptions(skip_unsupported=True))
    assert "kpf" not in plan.dyn["exp_load_array"][0]


# ---------------------------------------------------------------------------
# machines and controllers


def test_genrou_with_controls() -> None:
    case = smib(
        genrou_array=[GENROU],
        esst1a_array=[{"uid": 1, "name": "E", "generator": 1, "vos": 2}],
        ieeeg1_array=[{"uid": 1, "name": "GOV", "generator": 1}],
        ieeest_array=[{"uid": 1, "name": "PSS", "generator": 1, "ics": 3}],
    )
    res = export(case)
    m = res.model
    g = m.components["M1"]
    assert g.cls.endswith("GENROU")
    assert g.mods["M_b"] == 200e6 and g.mods["Xpp"] == 0.2 and g.mods["Xppq"] == 0.2
    assert g.mods["P_0"] == 50e6 and g.mods["Q_0"] == 10e6 and g.mods["angle_0"] == 0.1
    assert m.components["GOV"].mods["P0"] == pytest.approx(0.25)
    sem = semantics(m)
    assert sem.drivers["M1.PMECH"] == "GOV.PMECH_HP"
    assert sem.drivers["GOV.SPEED_HP"] == "M1.SPEED"
    assert sem.drivers["M1.EFD"] == "E.EFD"
    assert sem.drivers["E.ECOMP"] == "M1.ETERM"
    assert sem.drivers["E.VOTHSG2"] == "PSS.VOTHSG"  # vos = 2
    assert sem.drivers["E.VOTHSG"] == "const:0.0"
    assert sem.drivers["E.VOEL"] == "const:inf"
    assert sem.drivers["E.VUEL2"] == "const:-inf"
    assert sem.drivers["PSS.V_S"] == "M1.PELEC"  # ics = 3
    sig = {s.gtopt: s for s in res.signals}
    assert sig["G1.pe"].scale == pytest.approx(0.5)  # S_b / M_b
    assert sig["G1.delta"].relative and sig["G.va"].unit == "deg"
    assert sig["E.efd"].modelica == "E.EFD" and sig["GOV.pm"].modelica == "GOV.PMECH_HP"


def test_neutral_inputs_without_controls() -> None:
    sem = semantics(export(smib(genrou_array=[GENROU])).model)
    assert sem.drivers["M1.PMECH"] == "M1.PMECH0"
    assert sem.drivers["M1.EFD"] == "M1.EFD0"


def test_esst4b_sits_between_machine_and_bus() -> None:
    case = smib(
        genrou_array=[GENROU], esst4b_array=[{"uid": 1, "name": "E4", "generator": 1}]
    )
    sem = semantics(export(case).model)
    assert frozenset({"M1.p", "E4.Gen_terminal"}) in sem.pin_sets
    assert any("E4.Bus" in s and "G.p" in s for s in sem.pin_sets)


def test_gencls_forms() -> None:
    cls_ = {
        "uid": 1,
        "name": "C",
        "generator": 1,
        "mbase": 200.0,
        "h": 4.0,
        "d": 1.0,
        "xdp": 0.3,
    }
    res = export(smib(gencls_array=[cls_]))
    c = res.model.components["C"]
    assert c.cls == mp.GENCLS_CLS
    assert c.mods["H"] == 8.0 and c.mods["D"] == 2.0 and c.mods["X_d"] == 0.3
    assert res.plan.dyn["gencls_array"][0]["swing"] == "power"
    assert any("power" in a for a in res.plan.aligned)
    assert {s.gtopt: s.modelica for s in res.signals}["G1.dw"] == "C.omega"
    # h = 0 without infinite_inertia: a fixed terminal voltage
    res = export(smib(gencls_array=[{**cls_, "h": 0.0}]))
    assert res.model.components["C"].cls == mp.INFINITE_BUS_CLS
    # infinite_inertia: PSS/E GENCLS H = 0 behind xdp
    res = export(smib(gencls_array=[{**cls_, "h": 0.0, "infinite_inertia": True}]))
    assert res.model.components["C"].mods["H"] == 0.0


def test_svc() -> None:
    case = smib(
        genrou_array=[{**GENROU, "generator": 2, "name": "M2"}],
        csvgn1_array=[
            {"uid": 1, "name": "SVC", "generator": 1, "cbase": 50.0, "rmin": 10.0}
        ],
    )
    m = export(case).model
    s = m.components["SVC"]
    assert (
        s.mods["CBASE"] == 50e6 and s.mods["RMIN"] == 10e6 and s.mods["MBASE"] == 100e6
    )
    assert m.components["SVC_v"].mods["y"] == Raw("G.v")


# ---------------------------------------------------------------------------
# converters


def _plant(qflag: int = 0, repc: bool = False) -> Case:
    dyn: dict[str, Any] = {
        "genrou_array": [{**GENROU, "generator": 2, "name": "M2"}],
        "regca_array": [{"uid": 1, "name": "RG", "generator": 1}],
        "reecb_array": [
            {"uid": 1, "name": "RC", "generator": 1, "qflag": qflag, "vflag": qflag}
        ],
    }
    if repc:
        dyn["repca_array"] = [
            {
                "uid": 1,
                "name": "PC",
                "generator": 1,
                "reec": [1],
                "line": 1,
                "refflag": 1,
            }
        ]
    return smib(**dyn)


def test_pv_plant() -> None:
    m = export(_plant(qflag=1)).model
    pv = m.components["G1"]
    assert pv.cls == mp.REN + "PV"
    assert pv.mods["QFunctionality"] == 3 and pv.mods["PFunctionality"] == 0
    assert pv.sub["RenewableGenerator"].redeclare
    assert pv.sub["RenewableController"].cls.endswith("REECB1")
    assert "PlantController" not in pv.sub


def test_pv_plant_controller() -> None:
    res = export(_plant(repc=True))
    m = res.model
    pv = m.components["G1"]
    assert pv.mods["QFunctionality"] == 5 and pv.mods["PFunctionality"] == 1
    pc = pv.sub["PlantController"]
    va, vb = PF.buses[1].phasor, PF.buses[2].phasor
    ia, _ = branch_current(res.plan.case.net["line_array"][0], va, vb)
    assert pc.mods["Vref"] == pytest.approx(repc_vref({}, va, ia, 100.0, 100.0))
    sem = semantics(m)
    assert sem.drivers["G1.branch_ir"] == "pwCurrent.ir"
    assert sem.drivers["G1.regulate_vi"] == "pwVoltage.vi"
    assert sem.drivers["G1.FREQ"] == "const:50.0"
    assert frozenset({"pwCurrent.n", "L.p"}) in sem.pin_sets


def test_wind_plant_for_reeca() -> None:
    case = smib(
        genrou_array=[{**GENROU, "generator": 2, "name": "M2"}],
        regca_array=[{"uid": 1, "name": "RG", "generator": 1}],
        reeca_array=[{"uid": 1, "name": "RC", "generator": 1}],
    )
    w = export(case).model.components["G1"]
    assert w.cls == mp.REN + "Wind" and w.sub["DriveTrain"].cls.endswith("WTDTA1")
    assert w.mods["W0"] == 0.0


def test_repc_vref_matches_hand_built() -> None:
    """cases/openipsl_repca1: Vcomp0 and V0 + Kc Q0 of the hand-built
    PVPlantV / PVPlantVD (REPCA1_Z.mo)."""
    v = cmath.rect(1.0, 0.000449674983856771)
    s = complex(1.5e6, -5665680.14137508) / 100e6
    i = (s / v).conjugate()
    rec = {"rc": 0.0025, "xc": 0.0025, "kc": 0.02}
    assert repc_vref({**rec, "vcflag": 1}, v, i, 100.0, 100.0) == pytest.approx(
        1.000104158047792, abs=1e-12
    )
    assert repc_vref({**rec, "vcflag": 0}, v, i, 100.0, 100.0) == pytest.approx(
        0.9988668639717238, abs=1e-12
    )


def test_branch_current_conserves_power() -> None:
    line = {"r": 0.01, "x": 0.1, "b": 0.0, "tap": 1.0}
    va, vb = cmath.rect(1.0, 0.1), cmath.rect(0.98, 0.0)
    ia, ib = branch_current(line, va, vb)
    assert ia == pytest.approx(-ib)
    loss = va * ia.conjugate() + vb * ib.conjugate()
    assert loss.real == pytest.approx(abs(ia) ** 2 * 0.01)


# ---------------------------------------------------------------------------
# events


def test_events() -> None:
    case = smib(
        genrou_array=[GENROU],
        event_array=[
            {
                "uid": 1,
                "name": "f",
                "time": 1.0,
                "type": "bus_fault",
                "bus": 1,
                "g": 0.0,
                "b": -100.0,
            },
            {"uid": 2, "name": "c", "time": 1.1, "type": "clear_fault", "bus": 1},
            {"uid": 3, "name": "trip", "time": 1.1, "type": "line_trip", "line": 1},
            {
                "uid": 4,
                "name": "step",
                "time": 2.0,
                "type": "load_step",
                "bus": 1,
                "g": 0.5,
            },
            {
                "uid": 5,
                "name": "shed",
                "time": 3.0,
                "type": "load_shed",
                "demand": 1,
                "fraction": 0.25,
            },
            {
                "uid": 6,
                "name": "back",
                "time": 4.0,
                "type": "load_reconnect",
                "demand": 1,
            },
            {
                "uid": 7,
                "name": "gt",
                "time": 5.0,
                "type": "generator_trip",
                "generator": 1,
            },
        ],
    )
    m = export(case).model
    f = m.components["f"]
    assert f.cls == FAULT and f.mods["X"] == pytest.approx(0.01) and f.mods["t2"] == 1.1
    assert (
        m.components["L"].mods["t1"] == 1.1 and m.components["L"].mods["t2"] == math.inf
    )
    st = m.components["step"]
    assert st.mods["R"] == pytest.approx(2.0) and st.mods["t2"] == math.inf
    assert m.components["D"].mods["P_0"] == pytest.approx(15e6)
    assert m.components["D_shed1"].mods["P_0"] == pytest.approx(5e6)
    b = m.components["D_shed1_breaker"]
    assert b.cls == BREAKER and b.mods["t_o"] == 3.0 and b.mods["t_rc"] == 4.0
    gb = m.components["G1_breaker"]
    assert gb.mods["t_o"] == 5.0
    sem = semantics(m)
    assert frozenset({"M1.p", "G1_breaker.s"}) in sem.pin_sets


def test_transformer_trip_uses_a_breaker() -> None:
    case = smib(
        genrou_array=[GENROU],
        event_array=[
            {"uid": 1, "name": "o", "time": 1.0, "type": "line_trip", "line": 2},
            {"uid": 2, "name": "c", "time": 2.0, "type": "line_close", "line": 2},
        ],
    )
    case.net["line_array"].append(
        {"uid": 2, "name": "T", "bus_a": 1, "bus_b": 2, "r": 0.0, "x": 0.1, "tap": 1.1}
    )
    br = export(case).model.components["T_breaker"]
    assert br.mods == {
        "enableTrigger": False,
        "t_o": 1.0,
        "rc_enabled": True,
        "t_rc": 2.0,
    }


# ---------------------------------------------------------------------------
# unsupported


def test_unsupported_is_listed_completely() -> None:
    case = smib(
        gencls_array=[{"uid": 1, "name": "C", "generator": 1, "h": 3.0, "xdp": 0.3}],
        tgov1_array=[{"uid": 1, "name": "TG", "generator": 1}],
        stab1_array=[{"uid": 1, "name": "S1", "generator": 1}],
        foo_array=[{"uid": 1, "name": "F"}],
        event_array=[
            {
                "uid": 1,
                "name": "rc",
                "time": 1.0,
                "type": "reference_change",
                "generator": 1,
            }
        ],
    )
    with pytest.raises(UnsupportedError) as exc:
        plan_export(case, ExportOptions())
    kinds = {(i.kind, i.element) for i in exc.value.issues}
    assert kinds == {("tgov1", "TG"), ("stab1", "S1"), ("foo", "F"), ("event", "rc")}
    assert "--skip-unsupported" in str(exc.value)


def test_skip_unsupported_replaces_and_mirrors() -> None:
    case = smib(
        sixth_array=[{"uid": 1, "name": "S6", "generator": 1}],
        sexs_array=[{"uid": 1, "name": "EX", "generator": 1}],
        frequency_relay_array=[{"uid": 1, "name": "R"}],
    )
    with pytest.raises(UnsupportedError) as exc:
        plan_export(case, ExportOptions())
    assert {i.kind for i in exc.value.issues} == {"sixth", "sexs", "protection"}
    res = export(case, skip_unsupported=True)
    inj = res.model.components["G1_injection"]
    assert (
        inj.cls == LOAD and inj.mods["P_0"] == -50e6 and inj.mods["b"] == complex(1, 1)
    )
    assert "without machine" in inj.comment
    dyn = res.plan.dyn
    assert dyn["sixth_array"] == [] and dyn["sexs_array"] == []
    assert "frequency_relay_array" not in dyn
    assert dyn["options"]["unmodeled_generator"] == "constant_impedance"
    header = "\n".join(res.model.header)
    assert "UNSUPPORTED sixth S6" in header


def test_unmodelled_generator_policy() -> None:
    case = smib(options={"unmodeled_generator": "constant_current"})
    res = export(case)
    assert res.model.components["G1_injection"].mods["a"] == complex(1, 1)
    with pytest.raises(UnsupportedError):
        plan_export(smib(), ExportOptions())


def test_controller_without_machine_and_bad_plants() -> None:
    case = smib(
        sexs_array=[{"uid": 1, "name": "EX", "generator": 1}],
        regca_array=[
            {"uid": 1, "name": "RG", "generator": 2, "rate_convention": "andes"}
        ],
        reecb_array=[
            {
                "uid": 1,
                "name": "RB",
                "generator": 2,
                "pfflag": 0,
                "vflag": 1,
                "qflag": 0,
            }
        ],
        reeca_array=[{"uid": 1, "name": "RA", "generator": 1}],
        options={"unmodeled_generator": "constant_power"},
    )
    with pytest.raises(UnsupportedError) as exc:
        plan_export(case, ExportOptions())
    reasons = " ".join(i.reason for i in exc.value.issues)
    assert "no exported machine" in reasons
    assert "rate_convention" in reasons and "QFunctionality" in reasons
    assert "REEC without REGC" in reasons


# ---------------------------------------------------------------------------
# case files and load flow


def test_load_case_and_report(tmp_path: Path) -> None:
    net = tmp_path / "n.json"
    net.write_text(json.dumps(smib().net))
    dyn = tmp_path / "d.dyn.json"
    dyn.write_text(json.dumps({"network": "n.json", "genrou_array": [GENROU]}))
    case = load_case([dyn])
    assert case.name == "t" and case.s_base == 100.0 and case.f_base == 50.0
    rep = tmp_path / "r.json"
    rep.write_text(
        json.dumps(
            {
                "buses": [
                    {"uid": 1, "name": "G", "vm": 1.0, "va_deg": 10.0},
                    {"uid": 2, "name": "INF", "vm": 1.0, "va_deg": 0.0},
                ],
                "generators": [
                    {"uid": 1, "bus": 1, "p_mw": 50.0, "q_mvar": 1.0},
                    {"uid": 2, "bus": 2, "p_mw": -30.0, "q_mvar": 2.0},
                ],
            }
        )
    )
    pf = PowerFlow.from_report(rep)
    assert pf.buses[1].va_rad == pytest.approx(math.radians(10.0))
    pf.check(case)
    bad = tmp_path / "bad.json"
    bad.write_text("{}")
    with pytest.raises(CaseError):
        PowerFlow.from_report(bad)
    with pytest.raises(CaseError):
        PowerFlow.from_case(case)
    with pytest.raises(CaseError):
        PowerFlow(buses={}, gens={}).check(case)
    nonet = tmp_path / "x.dyn.json"
    nonet.write_text(json.dumps({"planning": "p.json"}))
    with pytest.raises(CaseError, match="planning"):
        load_case([nonet])
    with pytest.raises(CaseError):
        load_case([])


def test_switching_log_replay(tmp_path: Path) -> None:
    log = tmp_path / "events.csv"
    log.write_text(
        "t_s,device,stage,action,target,amount_mw,detail\n"
        "1.0,r1,1,shed_load,D,5.0,\n"
        "1.5,r2,1,open_branch,L,,\n"
        "2.0,r3,1,trip_generator,G1,,\n"
    )
    case = smib(genrou_array=[GENROU], edac_array=[{"uid": 1, "name": "E"}])
    evs = read_switching_log(log, case)
    assert [e["type"] for e in evs] == ["load_shed", "line_trip", "generator_trip"]
    assert evs[0]["fraction"] == pytest.approx(0.25)
    res = export(case, replay_events=log)
    assert res.model.components["D_shed1_breaker"].mods["t_o"] == 1.0
    assert any("switching log" in a for a in res.plan.aligned)
    assert len(res.plan.dyn["event_array"]) == 3


def _with_unit3(out: bool | None) -> Case:
    """The SMIB with G1 and G2 holding their buses (v_set) and, unless
    *out* is None, a unit G3 on bus G with machine, exciter, governor and a
    trip event; ``out`` sets G3's ``active`` to ``not out``."""
    case = smib(
        genrou_array=[GENROU],
        esst1a_array=[{"uid": 1, "name": "E", "generator": 1, "vos": 2}],
    )
    case.net["generator_array"][0]["v_set"] = 1.02
    case.net["generator_array"][1]["v_set"] = 1.0
    if out is None:
        return case
    case.net["generator_array"].append(
        {"uid": 3, "name": "G3", "bus": 1, "pgen": 30.0, "active": not out}
    )
    case.dyn["genrou_array"] = [
        GENROU,
        {**GENROU, "uid": 3, "name": "M3", "generator": 3},
    ]
    case.dyn["esst1a_array"] = [
        *case.dyn["esst1a_array"],
        {"uid": 3, "name": "E3", "generator": 3, "vos": 2},
    ]
    case.dyn["ieeeg1_array"] = [{"uid": 3, "name": "GOV3", "generator": 3}]
    case.dyn["event_array"] = [
        {
            "uid": 1,
            "name": "trip3",
            "time": 1.0,
            "type": "generator_trip",
            "generator": 3,
        }
    ]
    return case


def test_out_of_service_generator_is_removed() -> None:
    # active = false (the engine's out_of_service.hpp rule): the export is
    # the export of the case without the unit, model text identical
    flagged = export(_with_unit3(out=True))
    removed = export(_with_unit3(out=None))
    # the same model, except the header line that reports the removal
    note = "// ALIGNED generators out of service (active = false) removed: G3"
    text = render(flagged.model).splitlines()
    assert sum(1 for ln in text if ln.startswith(note)) == 1
    assert [ln for ln in text if not ln.startswith(note)] == render(
        removed.model
    ).splitlines()
    assert [s.as_dict() for s in flagged.signals] == [
        s.as_dict() for s in removed.signals
    ]
    assert set(flagged.plan.machines) == {1}
    assert "M3" not in flagged.model.components
    assert "GOV3" not in flagged.model.components
    assert not flagged.plan.events  # the trip of G3 went with it
    assert not flagged.plan.issues
    assert any("G3" in a and "out of service" in a for a in flagged.plan.aligned)
    # in service, G3 is exported (a load flow that has it)
    o = ExportOptions(skip_unsupported=True)
    pf3 = PowerFlow(buses=PF.buses, gens={**PF.gens, 3: (30.0, 0.0)}, source="t3")
    inservice = build_model(plan_export(_with_unit3(out=False), o), pf3, o)
    assert "M3" in inservice.model.components


def test_without_out_of_service_rule() -> None:
    case = smib(
        genrou_array=[GENROU],
        ieeeg1_array=[{"uid": 1, "name": "GOV", "generator": 1}],
        vsc_hvdc_array=[{"uid": 7, "name": "H", "generator_a": 1, "generator_b": 2}],
    )
    assert without_out_of_service(case) == (case, [])  # nothing out: as is
    case.net["generator_array"][0]["active"] = False
    out, notes = without_out_of_service(case)
    assert out.out_of_service == ["G1"]
    assert [g["name"] for g in out.array("net", "generator_array")] == ["G2"]
    # no unit holds a voltage (no v_set) once G1 is out: bus G (pv) and INF
    # (slack) become pq, the engine's rule (apply_out_of_service)
    types = {b["name"]: b["type"] for b in out.array("net", "bus_array")}
    assert types == {"G": "pq", "INF": "pq"}
    assert out.dyn["genrou_array"] == []
    assert out.dyn["ieeeg1_array"] == []
    assert out.dyn["vsc_hvdc_array"] == []  # a link with an out terminal
    assert "3 dyn records" in notes[0]
    # the input case is untouched
    assert len(case.net["generator_array"]) == 2
    assert case.net["bus_array"][0]["type"] == "pv"
    assert len(case.dyn["genrou_array"]) == 1


def test_switching_log_skips_out_of_service_trips(tmp_path: Path) -> None:
    log = tmp_path / "events.csv"
    log.write_text(
        "t_s,device,stage,action,target,amount_mw,detail\n"
        "0.0,out_of_service_G3,1,trip_generator,G3,30.0,\n"
        "1.5,r2,1,open_branch,L,,\n"
    )
    case, _ = without_out_of_service(_with_unit3(out=True))
    evs = read_switching_log(log, case)
    assert [e["type"] for e in evs] == ["line_trip"]
