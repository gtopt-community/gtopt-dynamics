# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Protection records: library files, overrides, run outputs.

The engine's rule (include/gtopt_stability/protection.hpp): the nine
protection arrays may live in library files (the side-car's
``protection_files``), merged by uid like every array (layers.py); a
library value changes only through an explicit
``protection_override_array`` record of the instance file
``{uid, array, record, field, value, reason}``, applied after the merge.

Here the merge applies the overrides to the effective document (the
field's provenance becomes "override") and drops the override array
from it; ``split`` writes an edited value of a library record back as an
override in the instance file, unless the user chose to edit the library
itself (``ProtectionEdit``).

A run with protections writes ``protection/events.csv``,
``shed_by_stage.csv`` and ``frequency_metrics.csv`` (``--protection-out``),
read here for the results view.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import TYPE_CHECKING, Any

import pyarrow.csv as pacsv
from pydantic import BaseModel

from .schema import Issue, JsonDict

if TYPE_CHECKING:
    from .case_files import Merged

PROTECTION_KEYS = (
    "frequency_meter_array",
    "frequency_relay_array",
    "voltage_relay_array",
    "generator_protection_array",
    "edac_array",
    "edag_array",
    "distance_relay_array",
    "power_swing_array",
    "teleprotection_array",
    "special_protection_array",
    "scheme_condition_array",
    "scheme_action_array",
)
OVERRIDE_KEY = "protection_override_array"
#: the numeric settings an override may change (ProtectionOverride)
OVERRIDABLE = frozenset(
    {
        "f_hz",
        "f_dropout_hz",
        "rocof_hz_s",
        "rocof_dropout_hz_s",
        "reset_ratio",
        "delay",
        "breaker_time",
        "shed_fraction",
        "v_pu",
        "tf",
        "t_rocof",
        "tms",
        "k",
        "alpha",
        "over_speed_hz",
        "under_speed_hz",
        "pole_slip_deg",
        "efd_max",
        "efd_min",
        "p_mw",
        "fraction",
        "reach",
        "offset",
        "angle_deg",
        "x_reach",
        "r_reach",
        "r_reach_left",
        "dir_deg",
        "r_outer",
        "r_inner",
        "x_outer",
        "x_inner",
        "x_outer_bottom",
        "x_inner_bottom",
        "offset_outer",
        "offset_inner",
        "t_psb",
        "t_unblock",
        "channel_time",
        "value",
        "dropout",
    }
)
#: directory of the run's protection outputs (``--protection-out``)
PROTECTION_DIR = "protection"


class ProtectionEdit(BaseModel):
    """Change a protection record in its library file (asked first)."""

    array: str
    record: int
    field: str
    value: Any


def has_protections(dynamic: JsonDict) -> bool:
    """Whether the effective side-car has any protection record."""
    return any(dynamic.get(k) for k in PROTECTION_KEYS)


def apply_overrides(out: Merged) -> None:
    """Apply the instance's overrides to the effective protection records."""
    # pylint: disable-next=import-outside-toplevel
    from .case_files import element_id

    overrides = out.dynamic.pop(OVERRIDE_KEY, None) or []
    for ov in overrides:
        if not isinstance(ov, dict):
            continue
        out.protection_overrides.append(ov)
        array, record, field = ov.get("array"), ov.get("record"), ov.get("field")
        where = f"{OVERRIDE_KEY}/uid {ov.get('uid')}"
        target = next(
            (
                e
                for e in out.dynamic.get(str(array)) or []
                if isinstance(e, dict) and e.get("uid") == record
            ),
            None,
        )
        if array not in PROTECTION_KEYS or target is None:
            msg = f"{where}: no {array} record with uid {record}"
        elif field not in OVERRIDABLE:
            msg = f"{where}: {field!r} cannot be overridden"
        else:
            target[str(field)] = ov.get("value")
            origin = out.elements.get(element_id("dynamic", str(array), record))
            if origin is not None:
                origin.fields[str(field)] = "override"
            continue
        out.issues.append(Issue(document="dynamic", path=OVERRIDE_KEY, message=msg))


def _same(a: Any, b: Any) -> bool:
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return math.isclose(float(a), float(b), rel_tol=0.0, abs_tol=0.0)
    return bool(a == b)


def split_protection(
    e: JsonDict, lib_record: JsonDict, key: str, old_overrides: list[JsonDict]
) -> tuple[JsonDict, list[JsonDict]]:
    """(record kept in the library, overrides) for an edited library record.

    Overridable fields that differ become overrides (keeping the uid and
    reason of an existing one); any other change edits the library record
    (the GUI asks before such an edit).
    """
    kept = dict(lib_record)
    out: list[JsonDict] = []
    for field in sorted(set(e) | set(lib_record)):
        new, old = e.get(field), lib_record.get(field)
        if _same(new, old):
            continue
        if field in OVERRIDABLE and isinstance(new, (int, float)):
            prev = next(
                (
                    o
                    for o in old_overrides
                    if o.get("array") == key
                    and o.get("record") == e.get("uid")
                    and o.get("field") == field
                ),
                None,
            )
            out.append(
                {
                    **(prev or {}),
                    "array": key,
                    "record": e.get("uid"),
                    "field": field,
                    "value": new,
                }
            )
        elif field in e:
            kept[field] = new
        else:
            kept.pop(field, None)
    return kept, out


def number_overrides(overrides: list[JsonDict]) -> list[JsonDict]:
    """Give new overrides a uid (after the largest one in use)."""
    used = [o["uid"] for o in overrides if isinstance(o.get("uid"), int)]
    nxt = max(used, default=0) + 1
    out = []
    for o in overrides:
        if not isinstance(o.get("uid"), int):
            o = {"uid": nxt, **o}
            nxt += 1
        out.append(o)
    return sorted(out, key=lambda o: o["uid"])


def apply_protection_edits(
    files: dict[str, JsonDict], old: Merged, edits: list[ProtectionEdit]
) -> None:
    """Write library edits of protection records into their files."""
    # pylint: disable-next=import-outside-toplevel
    from .case_files import element_id

    for edit in edits:
        origin = old.elements.get(element_id("dynamic", edit.array, edit.record))
        if origin is None or origin.kind != "library" or origin.file not in files:
            continue
        lib = files[origin.file]
        lib[edit.array] = [
            {**x, edit.field: edit.value}
            if isinstance(x, dict) and x.get("uid") == edit.record
            else x
            for x in lib.get(edit.array) or []
        ]


# ---- run outputs ------------------------------------------------------


class ProtectionResults(BaseModel):
    """The protection outputs of a run (rows as written by the engine)."""

    events: list[JsonDict]
    shed_by_stage: list[JsonDict]
    frequency_metrics: list[JsonDict]


def _rows(path: Path) -> list[JsonDict]:
    if not path.is_file() or path.stat().st_size == 0:
        return []
    table = pacsv.read_csv(path)
    rows: list[JsonDict] = table.to_pylist()
    return rows


def read_protection_results(run_dir: Path) -> ProtectionResults | None:
    """The run's protection outputs, or None when it wrote none."""
    d = run_dir / PROTECTION_DIR
    if not d.is_dir():
        return None
    return ProtectionResults(
        events=_rows(d / "events.csv"),
        shed_by_stage=_rows(d / "shed_by_stage.csv"),
        frequency_metrics=_rows(d / "frequency_metrics.csv"),
    )
