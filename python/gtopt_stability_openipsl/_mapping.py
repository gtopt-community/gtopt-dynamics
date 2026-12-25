# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Mapping of the dyn side-car models onto OpenIPSL classes.

One table per model: the OpenIPSL class, each OpenIPSL parameter with the
side-car field it comes from (and the engine's default when the field is
absent, ``include/gtopt_stability/dynamic.hpp``), the wiring of the
controller's inputs, and the conditions that make a record unexportable.
The tables were checked against the hand-built OpenIPSL cases
(``cases/openipsl_*``, ``tests/test_openipsl_roundtrip.py``);
``docs/openipsl-coverage.md`` §"Exportador" is generated from them
(``gtopt_stab_openipsl_export --mapping-table``).
"""

# pylint: disable=too-many-lines  # one table / one pass per element kind
from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from typing import Any

from gtopt_stability_openipsl._mo import Value

Record = Mapping[str, Any]

INF = math.inf

ES = "OpenIPSL.Electrical.Controls.PSSE.ES."
TG = "OpenIPSL.Electrical.Controls.PSSE.TG."
PSS = "OpenIPSL.Electrical.Controls.PSSE.PSS."
MACH = "OpenIPSL.Electrical.Machines.PSSE."
REN = "OpenIPSL.Electrical.Renewables.PSSE."


def _bool(v: Any) -> Value:
    return bool(int(v))


def _deg2rad(v: Any) -> Value:
    return math.radians(float(v))


@dataclass(frozen=True)
class P:
    """OpenIPSL parameter ``oipsl`` from side-car field ``src``.

    ``default``: the engine's value when the field is absent (``None``:
    the field is required by the engine, a missing one is an error);
    ``conv``: a unit / type conversion; ``const``: a fixed value (``src``
    unused) that the side-car has no field for.
    """

    oipsl: str
    src: str | None
    default: Any = None
    conv: Callable[[Any], Value] | None = None
    const: Value | None = None

    def value(self, rec: Record) -> Value:
        """The OpenIPSL value of this parameter for *rec*."""
        if self.const is not None:
            return self.const
        assert self.src is not None
        raw = rec.get(self.src)
        if raw is None:
            if self.default is None:
                raise KeyError(f"field {self.src!r} missing")
            raw = self.default
        if self.conv is not None:
            return self.conv(raw)
        if isinstance(raw, bool):
            return raw
        if isinstance(raw, int) and not isinstance(raw, bool):
            return float(raw)
        return float(raw) if isinstance(raw, float) else raw


def _t(spec: str, defaults: Mapping[str, Any] | None = None) -> tuple[P, ...]:
    """``"OIPSL:src OIPSL:src ..."`` -> parameter maps (defaults by src)."""
    d = defaults or {}
    out = []
    for item in spec.split():
        o, s = item.split(":")
        out.append(P(o, s, d.get(s, 0.0)))
    return tuple(out)


_SAT = {"e1": 0.0, "se1": 0.0, "e2": 0.0, "se2": 0.0}
_SAT_SPEC = "E_1:e1 S_EE_1:se1 E_2:e2 S_EE_2:se2"


#: Input wiring specs: ``ETERM`` / ``XADIFD`` / ``EFD0`` / ``SPEED`` /
#: ``PELEC`` / ``PMECH0`` (the machine's output), ``const:<v>``, ``pss``
#: (the stabiliser output, else 0), ``sig:<ics>`` (a PSS input code).
Wiring = dict[str, str]


@dataclass(frozen=True)
class ControlMap:
    """A controller (exciter, governor, stabiliser)."""

    array: str
    psse: str
    cls: str
    kind: str  # exciter | governor | pss
    params: tuple[P, ...]
    inputs: Callable[[Record], Wiring]
    output: str  # EFD | PMECH | PMECH_HP | VOTHSG
    #: reasons the record cannot be exported (empty: it can)
    unsupported: Callable[[Record], list[str]] = field(default=lambda r: [])
    #: differences the export keeps (reported, not fatal)
    warnings: Callable[[Record], list[str]] = field(default=lambda r: [])
    #: the class for this record when it depends on the record
    cls_of: Callable[[Record], str] | None = None
    #: the engine's output unknown of the controller (``<name>.<sig>``)
    gtopt_signal: str = ""
    #: the exciter sits between the machine and its bus (ESST4B)
    in_series: bool = False

    def class_for(self, rec: Record) -> str:
        """The OpenIPSL class of *rec*."""
        return self.cls_of(rec) if self.cls_of else self.cls

    def modifiers(self, rec: Record) -> dict[str, Value]:
        """The OpenIPSL parameters of *rec* (in table order)."""
        return {p.oipsl: p.value(rec) for p in self.params}


def _exc_inputs(extra: Wiring) -> Callable[[Record], Wiring]:
    base: Wiring = {
        "ECOMP": "ETERM",
        "XADIFD": "XADIFD",
        "EFD0": "EFD0",
        "VOEL": "const:0",
        "VUEL": "const:0",
        "VOTHSG": "pss",
    }
    base.update(extra)
    return lambda r: dict(base)


def _esst1a_inputs(rec: Record) -> Wiring:
    vos = int(rec.get("vos") or 1)
    return {
        "ECOMP": "ETERM",
        "VT": "ETERM",
        "XADIFD": "XADIFD",
        "EFD0": "EFD0",
        "VOEL": "const:inf",
        "VUEL": "const:0",
        "VUEL2": "const:-inf",
        "VUEL3": "const:-inf",
        "VOTHSG": "pss" if vos != 2 else "const:0",
        "VOTHSG2": "pss" if vos == 2 else "const:0",
    }


def _ieeet1_unsupported(rec: Record) -> list[str]:
    if rec.get("sat_a") is not None or rec.get("sat_b") is not None:
        return ["exponential saturation sat_a / sat_b (OpenIPSL IEEET1 is quadratic)"]
    return []


def _ke_zero_warning(rec: Record) -> list[str]:
    if float(rec.get("ke", 1.0)) == 0.0:
        return ["KE = 0: OpenIPSL computes KE at initialisation (PSS/E rule)"]
    return []


def _esdc4b_unsupported(rec: Record) -> list[str]:
    if float(rec.get("vemin") or 0.0) != 0.0:
        return ["VEMIN != 0 (OpenIPSL DC4B has no VEMIN)"]
    return []


EXCITERS: dict[str, ControlMap] = {
    m.array: m
    for m in (
        ControlMap(
            "sexs_array",
            "SEXS",
            ES + "SEXS",
            "exciter",
            _t(
                "T_AT_B:ta_tb T_B:tb K:k T_E:te E_MIN:emin E_MAX:emax",
                {"ta_tb": 1.0, "tb": 1.0, "k": 1.0, "emin": -99.0, "emax": 99.0},
            ),
            _exc_inputs({}),
            "EFD",
        ),
        ControlMap(
            "ieeet1_array",
            "IEEET1",
            ES + "IEEET1",
            "exciter",
            _t(
                "T_R:tr K_A:ka T_A:ta V_RMAX:vrmax V_RMIN:vrmin K_E:ke T_E:te "
                "K_F:kf T_F:tf " + _SAT_SPEC,
                {
                    "ka": 1.0,
                    "vrmax": 99.0,
                    "vrmin": -99.0,
                    "ke": 1.0,
                    "te": 1.0,
                    "tf": 1.0,
                    **_SAT,
                },
            ),
            _exc_inputs({}),
            "EFD",
            unsupported=_ieeet1_unsupported,
            warnings=_ke_zero_warning,
        ),
        ControlMap(
            "esst1a_array",
            "ESST1A",
            ES + "ESST1A",
            "exciter",
            _t(
                "T_R:tr V_IMAX:vimax V_IMIN:vimin T_C:tc T_B:tb T_C1:tc1 T_B1:tb1 "
                "K_A:ka T_A:ta V_AMAX:vamax V_AMIN:vamin V_RMAX:vrmax V_RMIN:vrmin "
                "K_C:kc K_F:kf T_F:tf K_LR:klr I_LR:ilr",
                {
                    "vimax": 99.0,
                    "vimin": -99.0,
                    "ka": 1.0,
                    "vamax": 99.0,
                    "vamin": -99.0,
                    "vrmax": 99.0,
                    "vrmin": -99.0,
                    "tf": 1.0,
                },
            ),
            _esst1a_inputs,
            "EFD",
        ),
        ControlMap(
            "esst4b_array",
            "ESST4B",
            ES + "ESST4B",
            "exciter",
            (
                *_t(
                    "T_R:tr K_PR:kpr K_IR:kir V_RMAX:vrmax V_RMIN:vrmin T_A:ta "
                    "K_PM:kpm K_IM:kim V_MMAX:vmmax V_MMIN:vmmin K_G:kg K_P:kp "
                    "K_I:ki V_BMAX:vbmax K_C:kc X_L:xl",
                    {
                        "kpr": 1.0,
                        "vrmax": 99.0,
                        "vrmin": -99.0,
                        "kpm": 1.0,
                        "vmmax": 99.0,
                        "vmmin": -99.0,
                        "kp": 1.0,
                        "vbmax": 99.0,
                    },
                ),
                P("THETAP", "thetap", 0.0, _deg2rad),
            ),
            _exc_inputs({"VOEL": "const:inf"}),
            "EFD",
            in_series=True,
        ),
        ControlMap(
            "esac7b_array",
            "ESAC7B",
            ES + "AC7B",
            "exciter",
            _t(
                "T_R:tr K_PR:kpr K_IR:kir K_DR:kdr T_DR:tdr V_RMIN:vrmin "
                "V_RMAX:vrmax K_PA:kpa K_IA:kia VA_MIN:vamin VA_MAX:vamax K_P:kp "
                "K_L:kl T_E:te K_C:kc K_D:kd K_E:ke K_F1:kf1 K_F2:kf2 K_F3:kf3 "
                "T_F3:tf3 VE_MIN:vemin VFE_MAX:vfemax " + _SAT_SPEC,
                {
                    "kpr": 1.0,
                    "tdr": 1.0,
                    "vrmax": 99.0,
                    "vrmin": -99.0,
                    "kpa": 1.0,
                    "vamax": 99.0,
                    "vamin": -99.0,
                    "kp": 1.0,
                    "te": 1.0,
                    "ke": 1.0,
                    "tf3": 1.0,
                    "vfemax": 99.0,
                    **_SAT,
                },
            ),
            _exc_inputs({"VT": "ETERM"}),
            "EFD",
            warnings=lambda r: [
                "OpenIPSL PI_No_Windup integrates at its limit (OpenIPSL#483, "
                "cases/openipsl_esac7b)"
            ],
        ),
        ControlMap(
            "esac8b_array",
            "ESAC8B",
            ES + "AC8B",
            "exciter",
            (
                *_t(
                    "T_R:tr K_PR:kpr K_IR:kir K_DR:kdr T_DR:tdr",
                    {"kpr": 1.0, "tdr": 1.0},
                ),
                P("VPID_MAX", "vpidmax", INF),
                P("VPID_MIN", "vpidmin", -INF),
                *_t(
                    "K_A:ka T_A:ta V_RMAX:vrmax V_RMIN:vrmin T_E:te K_C:kc K_D:kd "
                    "K_E:ke " + _SAT_SPEC,
                    {
                        "ka": 1.0,
                        "vrmax": 99.0,
                        "vrmin": -99.0,
                        "te": 1.0,
                        "ke": 1.0,
                        **_SAT,
                    },
                ),
                P("VFE_MAX", "vfemax", INF),
                P("VE_MIN", "vemin", -INF),
            ),
            _exc_inputs({}),
            "EFD",
        ),
        ControlMap(
            "esdc1a_array",
            "ESDC1A",
            ES + "ESDC1A",
            "exciter",
            _t(
                "T_R:tr K_A:ka T_A:ta T_B:tb T_C:tc V_RMAX:vrmax V_RMIN:vrmin "
                "K_E:ke T_E:te K_F:kf T_F1:tf1 " + _SAT_SPEC,
                {
                    "ka": 1.0,
                    "vrmax": 99.0,
                    "vrmin": -99.0,
                    "ke": 1.0,
                    "te": 1.0,
                    "tf1": 1.0,
                    **_SAT,
                },
            ),
            _exc_inputs({"VUEL": "const:-inf"}),
            "EFD",
        ),
        ControlMap(
            "ieeex1_array",
            "IEEEX1",
            ES + "IEEEX1",
            "exciter",
            _t(
                "T_R:tr K_A:ka T_A:ta T_B:tb T_C:tc V_RMAX:vrmax V_RMIN:vrmin "
                "K_E:ke T_E:te K_F:kf T_F:tf " + _SAT_SPEC,
                {
                    "ka": 1.0,
                    "vrmax": 99.0,
                    "vrmin": -99.0,
                    "ke": 1.0,
                    "te": 1.0,
                    "tf": 1.0,
                    **_SAT,
                },
            ),
            _exc_inputs({}),
            "EFD",
            warnings=_ke_zero_warning,
        ),
        ControlMap(
            "esdc4b_array",
            "ESDC4B",
            ES + "DC4B",
            "exciter",
            (
                *_t(
                    "T_R:tr K_PR:kpr K_IR:kir K_DR:kdr T_DR:tdr V_RMAX:vrmax "
                    "V_RMIN:vrmin K_A:ka T_A:ta K_E:ke T_E:te K_F:kf T_F:tf "
                    + _SAT_SPEC,
                    {
                        "kpr": 1.0,
                        "tdr": 1.0,
                        "vrmax": 99.0,
                        "ka": 1.0,
                        "ta": 0.01,
                        "ke": 1.0,
                        "te": 1.0,
                        "tf": 1.0,
                        **_SAT,
                    },
                ),
                P("UEL", None, const=1),
                P("OEL", None, const=1),
            ),
            _exc_inputs({"VT": "ETERM"}),
            "EFD",
            unsupported=_esdc4b_unsupported,
        ),
        ControlMap(
            "esac1a_array",
            "ESAC1A",
            ES + "ESAC1A",
            "exciter",
            _t(
                "T_R:tr T_B:tb T_C:tc K_A:ka T_A:ta V_AMAX:vamax V_AMIN:vamin "
                "T_E:te K_F:kf T_F:tf K_C:kc K_D:kd K_E:ke " + _SAT_SPEC + " "
                "V_RMAX:vrmax V_RMIN:vrmin",
                {
                    "ka": 1.0,
                    "vamax": 99.0,
                    "vamin": -99.0,
                    "te": 1.0,
                    "tf": 1.0,
                    "ke": 1.0,
                    "vrmax": 99.0,
                    "vrmin": -99.0,
                    **_SAT,
                },
            ),
            _exc_inputs({"VOEL": "const:inf", "VUEL": "const:-inf"}),
            "EFD",
        ),
        ControlMap(
            "exac1_array",
            "EXAC1",
            ES + "EXAC1",
            "exciter",
            _t(
                "T_R:tr T_B:tb T_C:tc K_A:ka T_A:ta V_RMAX:vrmax V_RMIN:vrmin "
                "T_E:te K_F:kf T_F:tf K_C:kc K_D:kd K_E:ke " + _SAT_SPEC,
                {
                    "ka": 1.0,
                    "vrmax": 99.0,
                    "vrmin": -99.0,
                    "te": 1.0,
                    "tf": 1.0,
                    "ke": 1.0,
                    **_SAT,
                },
            ),
            _exc_inputs({}),
            "EFD",
        ),
        ControlMap(
            "exac2_array",
            "EXAC2",
            ES + "EXAC2",
            "exciter",
            _t(
                "T_R:tr T_B:tb T_C:tc K_A:ka T_A:ta V_AMAX:vamax V_AMIN:vamin "
                "K_B:kb V_RMAX:vrmax V_RMIN:vrmin T_E:te K_L:kl K_H:kh K_F:kf "
                "T_F:tf K_C:kc K_D:kd K_E:ke V_LR:vlr " + _SAT_SPEC,
                {
                    "ka": 1.0,
                    "vamax": 99.0,
                    "vamin": -99.0,
                    "kb": 1.0,
                    "vrmax": 99.0,
                    "vrmin": -99.0,
                    "te": 1.0,
                    "tf": 1.0,
                    "ke": 1.0,
                    "vlr": 99.0,
                    **_SAT,
                },
            ),
            _exc_inputs({}),
            "EFD",
        ),
        ControlMap(
            "scrx_array",
            "SCRX",
            ES + "SCRX",
            "exciter",
            (
                *_t(
                    "T_AT_B:ta_tb T_B:tb K:k T_E:te E_MIN:emin E_MAX:emax",
                    {"ta_tb": 1.0, "tb": 1.0, "k": 1.0, "emin": -99.0, "emax": 99.0},
                ),
                P("C_SWITCH", "cswitch", 0, _bool),
                P("r_cr_fd", "rc_rfd", 0.0),
            ),
            _exc_inputs({}),
            "EFD",
        ),
    )
}


def _ggov1_warnings(rec: Record) -> list[str]:
    out = []
    if float(rec.get("teng") or 0.0) > 0.0:
        out.append(
            "TENG > 0: OpenIPSL models the transport delay, gtopt-dynamics "
            "does not (the trajectories differ)"
        )
    if str(rec.get("load_limiter") or "pss_e") != "pss_e":
        out.append("load_limiter != pss_e: OpenIPSL has the PSS/E form only")
    return out


def _ieeeg1_t(name: str, src: str) -> P:
    """IEEEG1 time constant: 0 (a pass-through in gtopt) as OpenIPSL's own
    1e-8 s default, the lag OpenIPSL's blocks need to stay proper."""
    return P(name, src, 0.0, lambda v: float(v) if float(v) > 0.0 else 1e-8)


GOVERNORS: dict[str, ControlMap] = {
    m.array: m
    for m in (
        ControlMap(
            "tgov1_array",
            "TGOV1",
            TG + "TGOV1",
            "governor",
            _t(
                "R:r D_t:dt T_1:t1 T_2:t2 T_3:t3 V_MAX:vmax V_MIN:vmin",
                {"r": 0.05, "t1": 0.5, "t2": 1.0, "t3": 1.0, "vmax": 1.0},
            ),
            lambda r: {"SPEED": "SPEED", "PMECH0": "PMECH0"},
            "PMECH",
        ),
        ControlMap(
            "gast_array",
            "GAST",
            TG + "GAST",
            "governor",
            _t(
                "R:r T_1:t1 T_2:t2 T_3:t3 AT:at K_T:kt V_MAX:vmax V_MIN:vmin "
                "D_turb:dturb",
                {
                    "r": 0.05,
                    "t1": 0.4,
                    "t2": 0.1,
                    "t3": 3.0,
                    "at": 1.0,
                    "kt": 2.0,
                    "vmax": 1.0,
                },
            ),
            lambda r: {"SPEED": "SPEED", "PMECH0": "PMECH0"},
            "PMECH",
        ),
        ControlMap(
            "hygov_array",
            "HYGOV",
            TG + "HYGOV",
            "governor",
            _t(
                "R:r_perm r:r_temp T_r:tr T_f:tf T_g:tg VELM:velm G_MAX:gmax "
                "G_MIN:gmin T_w:tw A_t:at D_turb:dturb q_NL:qnl",
                {
                    "r_perm": 0.05,
                    "r_temp": 0.3,
                    "tr": 5.0,
                    "tf": 0.05,
                    "tg": 0.5,
                    "velm": 0.2,
                    "gmax": 1.0,
                    "tw": 1.0,
                    "at": 1.0,
                },
            ),
            lambda r: {"SPEED": "SPEED", "PMECH0": "PMECH0"},
            "PMECH",
        ),
        ControlMap(
            "ggov1_array",
            "GGOV1",
            TG + "GGOV1",
            "governor",
            (
                P("Rselect", "rselect", 1, int),
                P("Flag", "flag", 1, int),
                *_t(
                    "R:r T_pelec:tpelec maxerr:maxerr minerr:minerr Kpgov:kpgov "
                    "Kigov:kigov Kdgov:kdgov Tdgov:tdgov Vmax:vmax Vmin:vmin "
                    "Tact:tact Kturb:kturb Wfnl:wfnl Tb:tb Tc:tc Teng:teng "
                    "Tfload:tfload Kpload:kpload Kiload:kiload Ldref:ldref Dm:dm "
                    "Ropen:ropen Rclose:rclose Kimw:kimw Aset:aset Ka:ka Ta:ta "
                    "Trate:trate db:db Tsa:tsa Tsb:tsb Rup:rup Rdown:rdown "
                    "DELT:delt",
                    {
                        "r": 0.04,
                        "tpelec": 1.0,
                        "maxerr": 0.05,
                        "minerr": -0.05,
                        "kpgov": 10.0,
                        "kigov": 2.0,
                        "tdgov": 1.0,
                        "vmax": 1.0,
                        "vmin": 0.15,
                        "tact": 0.5,
                        "kturb": 1.5,
                        "wfnl": 0.2,
                        "tb": 0.1,
                        "tfload": 3.0,
                        "kpload": 2.0,
                        "kiload": 0.67,
                        "ldref": 1.0,
                        "ropen": 0.1,
                        "rclose": -0.1,
                        "aset": 0.1,
                        "ka": 10.0,
                        "ta": 0.1,
                        "tsa": 4.0,
                        "tsb": 5.0,
                        "rup": 99.0,
                        "rdown": -99.0,
                        "delt": 0.005,
                    },
                ),
            ),
            lambda r: {"SPEED": "SPEED", "PELEC": "PELEC"},
            "PMECH",
            warnings=_ggov1_warnings,
        ),
        ControlMap(
            "ieeeg1_array",
            "IEEEG1",
            TG + "IEEEG1",
            "governor",
            (
                P("K", "k", 20.0),
                _ieeeg1_t("T_1", "t1"),
                _ieeeg1_t("T_2", "t2"),
                _ieeeg1_t("T_3", "t3"),
                *_t(
                    "U_o:uo U_c:uc P_MAX:pmax P_MIN:pmin",
                    {"uo": 1.0, "uc": -1.0, "pmax": 1.0},
                ),
                _ieeeg1_t("T_4", "t4"),
                P("K_1", "k1", 1.0),
                P("K_2", "k2", 0.0),
                _ieeeg1_t("T_5", "t5"),
                P("K_3", "k3", 0.0),
                P("K_4", "k4", 0.0),
                _ieeeg1_t("T_6", "t6"),
                P("K_5", "k5", 0.0),
                P("K_6", "k6", 0.0),
                _ieeeg1_t("T_7", "t7"),
                P("K_7", "k7", 0.0),
                P("K_8", "k8", 0.0),
            ),
            lambda r: {"SPEED_HP": "SPEED"},
            "PMECH_HP",
            unsupported=lambda r: (
                ["second machine (ibus2 / im2)"]
                if int(r.get("ibus2") or 0) or int(r.get("im2") or 0)
                else []
            ),
        ),
    )
}


#: PSS input codes (PSS/E ICS) -> machine output.
PSS_SIGNALS = {1: "SPEED", 3: "PELEC", 5: "ETERM"}


def _pss_input_reasons(
    codes: Mapping[str, Any], remote: Mapping[str, Any]
) -> list[str]:
    out = []
    for name, code in codes.items():
        if int(code) not in PSS_SIGNALS:
            out.append(
                f"{name} = {int(code)}: only speed (1), electrical power (3) and "
                "terminal voltage (5) inputs are exported"
            )
    for name, bus in remote.items():
        if int(bus or 0):
            out.append(f"{name} = {int(bus)}: remote input bus")
    return out


def _pss2_is_b(rec: Record) -> bool:
    return any(
        rec.get(k) is not None
        for k in ("t10", "t11", "vsi1max", "vsi1min", "vsi2max", "vsi2min")
    )


STABILISERS: dict[str, ControlMap] = {
    m.array: m
    for m in (
        ControlMap(
            "ieeest_array",
            "IEEEST",
            PSS + "IEEEST",
            "pss",
            _t(
                "A_1:a1 A_2:a2 A_3:a3 A_4:a4 A_5:a5 A_6:a6 T_1:t1 T_2:t2 T_3:t3 "
                "T_4:t4 T_5:t5 T_6:t6 K_S:ks L_SMAX:lsmax L_SMIN:lsmin V_CU:vcu "
                "V_CL:vcl",
                {"t5": 1.0, "t6": 1.0, "lsmax": 0.1, "lsmin": -0.1},
            ),
            lambda r: {"V_S": f"sig:{int(r.get('ics') or 1)}", "V_CT": "ETERM"},
            "VOTHSG",
            unsupported=lambda r: _pss_input_reasons(
                {"ics": r.get("ics") or 1}, {"ib": r.get("ib")}
            ),
        ),
        ControlMap(
            "pss1a_array",
            "PSS1A",
            PSS + "IEEEST",
            "pss",
            (
                P("A_1", "a1", 0.0),
                P("A_2", "a2", 0.0),
                P("A_3", None, const=0.0),
                P("A_4", None, const=0.0),
                P("A_5", None, const=0.0),
                P("A_6", None, const=0.0),
                *_t(
                    "T_1:t1 T_2:t2 T_3:t3 T_4:t4 T_5:t5 T_6:t6 K_S:ks "
                    "L_SMAX:vstmax L_SMIN:vstmin V_CU:vcu V_CL:vcl",
                    {"t5": 1.0, "vstmax": 0.1, "vstmin": -0.1},
                ),
            ),
            lambda r: {"V_S": f"sig:{int(r.get('ics') or 1)}", "V_CT": "ETERM"},
            "VOTHSG",
            unsupported=lambda r: _pss_input_reasons(
                {"ics": r.get("ics") or 1}, {"ib": r.get("ib")}
            ),
        ),
        ControlMap(
            "pss2a_array",
            "PSS2A",
            PSS + "PSS2A",
            "pss",
            (
                *_t(
                    "T_w1:tw1 T_w2:tw2 T_6:t6 T_w3:tw3 T_w4:tw4 T_7:t7 K_S2:ks2 "
                    "K_S3:ks3 T_8:t8 T_9:t9 K_S1:ks1 T_1:t1 T_2:t2 T_3:t3 T_4:t4 "
                    "V_STMAX:vstmax V_STMIN:vstmin",
                    {"ks3": 1.0, "t9": 0.1, "vstmax": 0.1, "vstmin": -0.1},
                ),
                P("M", "m", 5, int),
                P("N", "n", 1, int),
            ),
            lambda r: {
                "V_S1": f"sig:{int(r.get('ics1') or 1)}",
                "V_S2": f"sig:{int(r.get('ics2') or 3)}",
            },
            "VOTHSG",
            unsupported=lambda r: _pss_input_reasons(
                {"ics1": r.get("ics1") or 1, "ics2": r.get("ics2") or 3},
                {"ib1": r.get("ib1"), "ib2": r.get("ib2")},
            ),
            warnings=lambda r: (
                []
                if _pss2_is_b(r)
                else ["OpenIPSL PSS2A: its initialisation fails in OpenModelica"]
            ),
            cls_of=lambda r: PSS + ("PSS2B" if _pss2_is_b(r) else "PSS2A"),
        ),
    )
}

#: PSS2B-only parameters (added when the record is a PSS2B).
PSS2B_EXTRA = (
    P("T_10", "t10", 0.0),
    P("T_11", "t11", 0.0),
    P("V_S1MAX", "vsi1max", INF),
    P("V_S1MIN", "vsi1min", -INF),
    P("V_S2MAX", "vsi2max", INF),
    P("V_S2MIN", "vsi2min", -INF),
)


@dataclass(frozen=True)
class MachineMap:
    """A synchronous machine model."""

    array: str
    psse: str
    cls: str
    params: tuple[P, ...]
    swing: str  # the swing form of the OpenIPSL class (engine names)


_ROUND = (
    "Tpd0:td0p Tppd0:td0pp Tpq0:tq0p Tppq0:tq0pp H:h D:d Xd:xd Xq:xq Xpd:xdp "
    "Xpq:xqp Xppd:xdpp Xppq:xdpp Xl:xl S10:s10 S12:s12 R_a:ra"
)
_SALIENT = (
    "Tpd0:td0p Tppd0:td0pp Tppq0:tq0pp H:h D:d Xd:xd Xq:xq Xpd:xdp "
    "Xppd:xdpp Xppq:xdpp Xl:xl S10:s10 S12:s12 R_a:ra"
)

MACHINES: dict[str, MachineMap] = {
    m.array: m
    for m in (
        MachineMap("genrou_array", "GENROU", MACH + "GENROU", _t(_ROUND), "pss_e"),
        MachineMap("genroe_array", "GENROE", MACH + "GENROE", _t(_ROUND), "pss_e"),
        MachineMap("gensal_array", "GENSAL", MACH + "GENSAL", _t(_SALIENT), "pss_e"),
        MachineMap("gensae_array", "GENSAE", MACH + "GENSAE", _t(_SALIENT), "pss_e"),
    )
}

GENCLS_CLS = MACH + "GENCLS"
INFINITE_BUS_CLS = "OpenIPSL.Electrical.Buses.InfiniteBus"

#: Renewable plant parts.
REGCA1 = P  # alias for readability of the tables below
REGCA_PARAMS = (
    P("Lvplsw", "lvplsw", 1, _bool),
    *_t(
        "Tg:tg rrpwr:rrpwr Brkpt:brkpt Zerox:zerox Lvpl1:lvpl1 Volim:volim "
        "lvpnt1:lvpnt1 lvpnt0:lvpnt0 Iolim:iolim Tfltr:tfltr Khv:khv "
        "Iqrmax:iqrmax Iqrmin:iqrmin",
        {
            "tg": 0.02,
            "rrpwr": 10.0,
            "brkpt": 0.9,
            "zerox": 0.4,
            "lvpl1": 1.22,
            "volim": 1.2,
            "lvpnt1": 0.8,
            "lvpnt0": 0.4,
            "iolim": -1.3,
            "tfltr": 0.02,
            "khv": 0.7,
            "iqrmax": 99.0,
            "iqrmin": -99.0,
        },
    ),
)

_REEC_COMMON_DEFAULTS = {
    "vdip": -99.0,
    "vup": 99.0,
    "trv": 0.02,
    "iqh1": 1.05,
    "iql1": -1.05,
    "tp": 0.05,
    "qmax": 0.4,
    "qmin": -0.4,
    "vmax": 1.1,
    "vmin": 0.9,
    "kqi": 0.1,
    "kvi": 120.0,
    "tiq": 0.02,
    "dpmax": 99.0,
    "dpmin": -99.0,
    "pmax": 1.0,
    "imax": 1.7,
    "tpord": 0.04,
}

REECA_PARAMS = (
    P("pqflag", "pqflag", 0, _bool),
    *_t(
        "Vdip:vdip Vup:vup Trv:trv dbd1:dbd1 dbd2:dbd2 Kqv:kqv Iqh1:iqh1 "
        "Iql1:iql1 vref0:vref0 Iqfrz:iqfrz Thld:thld Tp:tp Qmax:qmax Qmin:qmin "
        "Vmax:vmax Vmin:vmin Kqp:kqp Kqi:kqi Kvp:kvp Kvi:kvi Vbias:vref1 Tiq:tiq "
        "dPmax:dpmax dPmin:dpmin Pmax:pmax Pmin:pmin Imax:imax Tpord:tpord "
        "Vq1:vq1 Iq1:iq1 Vq2:vq2 Iq2:iq2 Vq3:vq3 Iq3:iq3 Vq4:vq4 Iq4:iq4 "
        "Vp1:vp1 Ip1:ip1 Vp2:vp2 Ip2:ip2 Vp3:vp3 Ip3:ip3 Vp4:vp4 Ip4:ip4",
        {
            **_REEC_COMMON_DEFAULTS,
            **{f"iq{k}": 99.0 for k in range(1, 5)},
            **{f"ip{k}": 99.0 for k in range(1, 5)},
            "vq4": 99.0,
            "vp4": 99.0,
        },
    ),
)

REECB_PARAMS = (
    P("pqflag", "pqflag", 0, _bool),
    *_t(
        "Vdip:vdip Vup:vup Trv:trv dbd1:dbd1 dbd2:dbd2 Kqv:kqv Iqh1:iqh1 "
        "Iql1:iql1 vref0:vref0 Tp:tp Qmax:qmax Qmin:qmin Vmax:vmax Vmin:vmin "
        "Kqp:kqp Kqi:kqi Kvp:kvp Kvi:kvi Tiq:tiq dPmax:dpmax dPmin:dpmin "
        "Pmax:pmax Pmin:pmin Imax:imax Tpord:tpord",
        _REEC_COMMON_DEFAULTS,
    ),
)

REPCA_PARAMS = (
    P("vcflag", "vcflag", 1, _bool),
    *_t(
        "Tfltr:tfltr Kp:kp Ki:ki Tft:tft Tfv:tfv Vfrz:vfrz Rc:rc Xc:xc Kc:kc "
        "emax:emax emin:emin dbd1:dbd1 dbd2:dbd2 Qmax:qmax Qmin:qmin Kpg:kpg "
        "Kig:kig Tp:tp fdbd1:fdbd1 fdbd2:fdbd2 femax:femax femin:femin "
        "Pmax:pmax Pmin:pmin Tg:tg Ddn:ddn Dup:dup",
        {
            "tfltr": 0.02,
            "kp": 18.0,
            "ki": 5.0,
            "tfv": 0.075,
            "rc": 0.0025,
            "xc": 0.0025,
            "kc": 0.02,
            "emax": 0.1,
            "emin": -0.1,
            "qmax": 0.436,
            "qmin": -0.436,
            "kpg": 0.1,
            "kig": 0.05,
            "tp": 0.25,
            "femax": 999.0,
            "femin": -999.0,
            "pmax": 999.0,
            "pmin": -999.0,
            "tg": 0.1,
            "ddn": 20.0,
        },
    ),
)


def q_functionality(
    pfflag: int, vflag: int, qflag: int, refflag: int | None
) -> int | None:
    """OpenIPSL ``QFunctionality`` reproducing the REEC flags (and the
    REPC ``refflag``; ``None``: no plant controller), or ``None`` when no
    option of the PV / Wind container gives that combination."""
    table = {
        # (pfflag, vflag, qflag, refflag): QFunctionality
        (1, 0, 0, None): 0,
        (0, 0, 0, None): 1,
        (0, 0, 1, None): 2,
        (0, 1, 1, None): 3,
        (0, 0, 0, 0): 4,
        (0, 0, 0, 1): 5,
        (0, 1, 1, 0): 6,
        (0, 1, 1, 1): 7,
    }
    return table.get((pfflag, vflag, qflag, refflag))


#: Arrays the exporter handles (anything else in a side-car is reported).
HANDLED_ARRAYS = frozenset(
    {
        "gencls_array",
        *MACHINES,
        *EXCITERS,
        *GOVERNORS,
        *STABILISERS,
        "regca_array",
        "reeca_array",
        "reecb_array",
        "repca_array",
        "csvgn1_array",
        "zip_load_array",
        "exp_load_array",
        "event_array",
    }
)

#: Arrays without any OpenIPSL counterpart in the exporter, with why.
UNSUPPORTED_ARRAYS: dict[str, str] = {
    "sixth_array": "no OpenIPSL PSS/E sixth-order model (PSAT Order6 differs)",
    "stab1_array": "OpenIPSL has no STAB1",
    "regfma1_array": "grid-forming converter (no OpenIPSL PSS/E model)",
    "regfmb1_array": "grid-forming converter (no OpenIPSL PSS/E model)",
    "dvoc_array": "grid-forming converter (no OpenIPSL PSS/E model)",
    "vsc_hvdc_array": "HVDC link (not exported)",
    "lcc_hvdc_array": "HVDC link (not exported)",
    "playback_array": "playback source (not exported)",
    "oel2c_array": "excitation limiter (no OpenIPSL equivalent)",
    "uel1_array": "excitation limiter (no OpenIPSL equivalent)",
    "uel2c_array": "excitation limiter (no OpenIPSL equivalent)",
    "scl1c_array": "excitation limiter (no OpenIPSL equivalent)",
    "pidgov_array": "OpenIPSL has no PIDGOV",
    "ieeeg3_array": "OpenIPSL has no IEEEG3",
    "tgov5_array": "OpenIPSL has no TGOV5",
    "cim5_array": "induction motor (OpenIPSL CIM5 not mapped)",
    "cmpldw_array": "composite load (not in OpenIPSL)",
    "plant_array": "plant templates are expanded by the importers, not here",
    "files": "included files: pass them as --dyn layers (gtopt merge by uid)",
}

#: Protection arrays (dropped only with the switching log replayed).
PROTECTION_ARRAYS = (
    "protection_files",
    "frequency_meter_array",
    "frequency_relay_array",
    "voltage_relay_array",
    "generator_protection_array",
    "edac_array",
    "edag_array",
    "distance_relay_array",
    "power_swing_array",
    "teleprotection_array",
    "protection_override_array",
)

#: Informative members of a side-car (never exported, never an error).
INFORMATIVE = frozenset(
    {
        "version",
        "source",
        "planning",
        "network",
        "options",
        "provenance_array",
        "unmapped_array",
        "network_repair_array",
    }
)
