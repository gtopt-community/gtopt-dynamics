# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Kernel boxes: OpenIPSL / IEEE 421.5 style drawing of a block.

A block drawn as a kernel box shows WHAT it computes: a sum is a circle
with its input signs, a gain a triangle with its gain, a dynamic block a
rectangle with its transfer function written from the kernel and the
names of its parameters (``K/(1+sT)``), and a limited block its limits
above (max) and below (min).  The text comes only from the block's
kernel and its parameter bindings (a CON name, a number or an
``=expression``), so the drawing cannot say anything the model does not
compute (``show: tf``).
"""

from __future__ import annotations

from typing import Any

#: Box geometry of the kernel boxes (canvas units).
CHAR_W = 6.6
MIN_W = 56.0
BOX_H = 44.0
SUM_D = 30.0
GAIN_W = 48.0


def param_text(value: Any) -> str:
    """A parameter binding as drawn: the CON name, the expression
    without its '=', or the number in its shortest form."""
    if isinstance(value, bool):
        return str(int(value))
    if isinstance(value, (int, float)):
        v = float(value)
        if v == int(v) and abs(v) < 1e15:
            return str(int(v))
        return f"{v:g}"
    text = str(value)
    return text[1:] if text.startswith("=") else text


def _factor(value: Any) -> str:
    """A parameter as a factor: parenthesised when it is an expression
    with an operator."""
    text = param_text(value)
    if any(op in text for op in "+-*/<> ") and not _is_plain_number(text):
        return f"({text})"
    return text


def _is_plain_number(text: str) -> bool:
    try:
        float(text)
    except ValueError:
        return False
    return True


def _params(block: dict[str, Any]) -> dict[str, Any]:
    return dict(block.get("params") or {})


def _gain_prefix(params: dict[str, Any], name: str = "k") -> str:
    """'K·' unless the gain is absent or exactly 1."""
    if name not in params:
        return ""
    text = param_text(params[name])
    return "" if text == "1" else f"{_factor(params[name])}·"


def transfer_lines(block: dict[str, Any]) -> list[str]:
    """The text lines drawn inside a kernel box (numerator / denominator
    as two lines where the kernel is a ratio)."""
    kernel = str(block.get("kernel", ""))
    p = _params(block)

    def get(name: str, dflt: str = "?") -> str:
        return _factor(p[name]) if name in p else dflt

    if kernel == "sum":
        return ["Σ"]
    if kernel == "gain":
        return [param_text(p.get("k", "?"))]
    if kernel == "gain_inv":
        return [f"1/{get('den')}"]
    if kernel in ("lag", "lag_freeze"):
        return [_gain_prefix(p).rstrip("·") or "1", f"1+s·{get('t')}"]
    if kernel in ("lead_lag", "lead_lag_inc"):
        num = f"1+s·{get('t1')}" if "t1" in p else f"1+s·{get('ratio')}·{get('t2')}"
        return [num, f"1+s·{get('t2')}"]
    if kernel in ("washout", "washout_ff"):
        # both forms are k·s/(1+sT) (block_graph.hpp)
        return [f"{_gain_prefix(p)}s", f"1+s·{get('t')}"]
    if kernel in ("integrator", "freeze_integrator", "rate_integrator"):
        return [_gain_prefix(p).rstrip("·") or "1", f"s·{get('t')}"]
    if kernel in ("pi", "pi_vl"):
        return [f"{get('kp')} + {get('ki')}/s"]
    if kernel == "lead_lag2":
        return [f"1+s·{get('b1')}+s²·{get('b2')}", f"1+s·{get('a1')}+s²·{get('a2')}"]
    if kernel in ("exciter_field", "exciter_field_vl"):
        return ["1", f"{get('ke')}+SE+s·{get('te')}"]
    if kernel == "rate_limiter":
        return ["rate", f"[{get('rmin')}, {get('rmax')}]"]
    if kernel == "deadband":
        return ["deadband", f"[{get('lo')}, {get('hi')}]"]
    if kernel == "table":
        return ["f(x)"]
    if kernel == "max_gate":
        return ["HV", "max"]
    if kernel == "min_gate":
        return ["LV", "min"]
    if kernel == "product":
        return ["\u00d7"]
    if kernel == "divide":
        return ["\u00f7"]
    if kernel == "sqrt":
        return ["√x"]
    if kernel == "limiter":
        return ["limit"]
    if kernel == "var_clamp":
        return ["clamp", "(in2, in3)"]
    if kernel == "select_switch":
        return ["switch", f"in3 > {get('thr', '0')}"]
    if kernel == "saturation":
        return ["SE(x)"]
    if kernel == "rectifier_fex":
        return ["FEX(IN)"]
    if kernel == "rectifier_efd":
        return ["VE·FEX(IN)"]
    if kernel == "power":
        return [f"x^{get('n')}"]
    if kernel == "timer":
        return ["timer", f"> {get('thr', '0')}"]
    return [kernel or "?"]


def limit_texts(block: dict[str, Any]) -> tuple[str, str] | None:
    """(max, min) texts of a limited block, else None."""
    if not block.get("limit"):
        return None
    return (param_text(block.get("lim_max", "")), param_text(block.get("lim_min", "")))


def box_size(block: dict[str, Any]) -> tuple[float, float]:
    """The natural size of a block's kernel box (w, h)."""
    kernel = str(block.get("kernel", ""))
    if kernel == "sum":
        return (SUM_D, SUM_D)
    if kernel in ("gain", "gain_inv"):
        text = transfer_lines(block)[0]
        return (max(GAIN_W, CHAR_W * len(text) + 26), BOX_H)
    widest = max(len(line) for line in transfer_lines(block))
    w = max(MIN_W, CHAR_W * widest + 16)
    return (round(w / 2) * 2.0, BOX_H)
