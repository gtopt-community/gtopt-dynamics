# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""gtopt_stability_playback: series I/O, COMTRADE phasors, PMU CSV,
alignment, metrics and the CLI, on synthetic recordings with known
answers (COMTRADE files written by the comtrade library itself)."""

from __future__ import annotations

import json
from pathlib import Path

import comtrade  # type: ignore[import-untyped]
import numpy as np
import pandas as pd
import pyarrow as pa
import pyarrow.csv as pacsv
import pytest

from gtopt_stability_playback import cli
from gtopt_stability_playback._align import estimate_lag, onset_time
from gtopt_stability_playback._comtrade import (
    PhasorChannels,
    frequency_from_angle,
    phasor_series,
    positive_sequence,
    read_comtrade,
    sliding_phasor,
)
from gtopt_stability_playback._metrics import (
    BandSpec,
    compare_frequency,
    compare_signal,
    frequency_metrics,
)
from gtopt_stability_playback._pmu import PmuColumns, read_pmu_csv
from gtopt_stability_playback._report import plot_overlay, write_metrics
from gtopt_stability_playback._series import (
    Series,
    read_table,
    resample,
    table_to_series,
    uniform_grid,
    unwrap_deg,
    write_table,
)

F_N = 60.0
FS = 32 * F_N  # 32 samples per cycle


# ---- series ----------------------------------------------------------------


def test_series_checks_and_window() -> None:
    s = Series(np.array([0.0, 1.0, 2.0]), {"x": [1.0, 2.0, 3.0]})
    assert s.window(0.5, 2.0).t.tolist() == [1.0, 2.0]
    assert s.shifted(1.0).t[0] == 1.0
    with pytest.raises(KeyError, match="have: x"):
        s.get("y")
    with pytest.raises(ValueError, match="strictly increasing"):
        Series(np.array([0.0, 0.0]))
    with pytest.raises(ValueError, match="column 'x' has 1"):
        Series(np.array([0.0, 1.0]), {"x": [1.0]})
    with pytest.raises(ValueError, match="one-dimensional"):
        Series(np.zeros((2, 2)))


def test_resample_and_unwrap() -> None:
    s = Series(np.array([0.0, 1.0]), {"x": [0.0, 10.0]})
    r = resample(s, 0.25)
    assert r.t.tolist() == pytest.approx([0.0, 0.25, 0.5, 0.75, 1.0])
    assert r.get("x")[2] == pytest.approx(5.0)
    assert uniform_grid(0.0, 0.3, 0.1).size == 4
    with pytest.raises(ValueError, match="dt"):
        uniform_grid(0.0, 1.0, 0.0)
    a = unwrap_deg(np.array([170.0, -170.0, -150.0]))
    assert a.tolist() == pytest.approx([170.0, 190.0, 210.0])


@pytest.mark.parametrize("suffix", [".csv", ".parquet"])
def test_table_round_trip(tmp_path: Path, suffix: str) -> None:
    s = Series(np.array([0.0, 0.5]), {"vm": [1.0, 0.9], "va": [0.0, 3.0]})
    p = write_table(tmp_path / f"x{suffix}", s)
    back = read_table(p)
    assert back.t.tolist() == [0.0, 0.5]
    assert back.get("va").tolist() == [0.0, 3.0]
    only = write_table(tmp_path / f"y{suffix}", s, ["vm"])
    assert list(read_table(only).columns) == ["vm"]


def test_table_to_series_drops_text_and_needs_time() -> None:
    tab = pa.table({"t": [0, 1], "name": ["a", "b"], "x": [1, 2]})
    s = table_to_series(tab, "t")
    assert list(s.columns) == ["x"]
    with pytest.raises(KeyError, match="time"):
        table_to_series(tab, "time")


# ---- COMTRADE ----------------------------------------------------------------


def _three_phase(
    t: np.ndarray,
    vmag: np.ndarray,
    f_hz: float,
    phi: float,
    imag: float,
    pf_angle: float,
) -> dict[str, np.ndarray]:
    """Balanced phase voltages / currents (RMS magnitudes)."""
    w = 2.0 * np.pi * f_hz
    out = {}
    for k, ph in enumerate("ABC"):
        shift = -2.0 * np.pi * k / 3.0
        out[f"V{ph}"] = np.sqrt(2.0) * vmag * np.cos(w * t + phi + shift)
        out[f"I{ph}"] = np.sqrt(2.0) * imag * np.cos(w * t + phi - pf_angle + shift)
    return out


def _write_comtrade(
    path: Path, t: np.ndarray, data: dict[str, np.ndarray], ft: str, rev: str
) -> Path:
    df = pd.DataFrame({"time": t, **data})
    rec = comtrade.Comtrade.from_dataframe(
        df,
        time_column="time",
        frequency=F_N,
        rev_year=rev,
        ft=ft,
        station_name="SYNTH",
        trigger_time=0.5,
        channels={
            **{f"V{p}": {"uu": "kV", "ph": p} for p in "ABC"},
            **{f"I{p}": {"uu": "kA", "ph": p} for p in "ABC"},
        },
    )
    cfg = path.with_suffix(".cfg")
    rec.save(str(cfg), ft=ft, rev_year=rev)
    return cfg


@pytest.mark.parametrize(
    ("ft", "rev"),
    [
        ("ASCII", "1999"),
        ("BINARY", "1999"),
        ("ASCII", "2013"),
        ("BINARY32", "2013"),
        ("FLOAT32", "2013"),
    ],
)
def test_comtrade_phasors(tmp_path: Path, ft: str, rev: str) -> None:
    """A magnitude dip 1.0 -> 0.8 at 0.5 s, 60.2 Hz, current at 30 deg:
    |V1|, frequency, P and Q recovered from the written / read file."""
    t = np.arange(0.0, 1.0, 1.0 / FS)
    vmag = np.where(t < 0.5, 1.0, 0.8) * 230.0 / np.sqrt(3.0)
    data = _three_phase(t, vmag, 60.2, 0.3, 0.5, np.deg2rad(30.0))
    cfg = _write_comtrade(tmp_path / f"rec_{ft}_{rev}", t, data, ft, rev)
    rec = read_comtrade(cfg)
    assert rec.f_nominal == pytest.approx(F_N)
    assert rec.trigger_time == pytest.approx(0.5)
    assert rec.units["VA"] == "kV"
    assert rec.station == "SYNTH"
    s = phasor_series(
        rec,
        PhasorChannels(va="VA", vb="VB", vc="VC", ia="IA", ib="IB", ic="IC"),
        v_base=230.0 / np.sqrt(3.0),
        s_base=100.0,
    )
    steady_pre = (s.t > 0.05) & (s.t < 0.45)
    steady_post = s.t > 0.55
    tol = 2e-3 if ft in ("ASCII", "BINARY") else 1e-4  # 16-bit samples
    assert np.allclose(s.get("vm")[steady_pre], 1.0, atol=tol * 5)
    assert np.allclose(s.get("vm")[steady_post], 0.8, atol=tol * 5)
    assert np.allclose(s.get("f")[steady_pre], 60.2, atol=0.02)
    s_mva = 3.0 * (230.0 / np.sqrt(3.0)) * 0.5 / 100.0  # 3 V I / s_base
    p_ref = s_mva * np.cos(np.deg2rad(30.0))
    q_ref = s_mva * np.sin(np.deg2rad(30.0))
    assert np.allclose(s.get("p")[steady_pre], p_ref, rtol=tol * 10)
    assert np.allclose(s.get("q")[steady_pre], q_ref, rtol=tol * 10)
    assert np.allclose(s.get("im")[steady_pre], 0.5, rtol=tol * 10)


def test_comtrade_single_phase_and_errors(tmp_path: Path) -> None:
    t = np.arange(0.0, 0.2, 1.0 / FS)
    data = _three_phase(t, np.full(t.size, 100.0), F_N, 0.0, 1.0, 0.0)
    cfg = _write_comtrade(tmp_path / "one", t, data, "ASCII", "1999")
    rec = read_comtrade(cfg, primary=False)
    s = phasor_series(rec, PhasorChannels(va="VA", ia="IA"), v_base=100.0)
    mid = (s.t > 0.03) & (s.t < 0.17)
    assert np.allclose(s.get("vm")[mid], 1.0, atol=1e-3)
    assert np.allclose(s.get("p")[mid], 100.0, rtol=1e-3)  # one phase
    with pytest.raises(KeyError, match="have:"):
        rec.channel("VX")
    with pytest.raises(ValueError, match="uniformly"):
        sliding_phasor(np.array([0.0, 0.1, 0.3]), np.zeros(3), F_N)
    with pytest.raises(ValueError, match="samples per cycle"):
        sliding_phasor(np.arange(0.0, 1.0, 0.01), np.zeros(100), F_N)
    with pytest.raises(ValueError, match="shorter"):
        sliding_phasor(t[:5], np.zeros(5), F_N)
    assert positive_sequence(np.array([1.0 + 0j])) == 1.0


def test_frequency_from_angle_smoothing() -> None:
    t = np.arange(0.0, 1.0, 1e-3)
    ph = np.exp(1j * 2.0 * np.pi * 0.5 * t)  # +0.5 Hz
    f = frequency_from_angle(t, ph, 50.0, smooth=5)
    assert np.allclose(f[10:-10], 50.5)


def test_comtrade_standard_sample_files() -> None:
    """The IEEE C37.111 sample records shipped with the tests (python
    -comtrade's test files, MIT), when present."""
    data = Path(__file__).parent / "data" / "comtrade"
    cfgs = sorted([*data.glob("*.cfg"), *data.glob("*.cff")])
    assert len(cfgs) >= 8
    recs = {}
    for cfg in cfgs:
        enc = "iso-8859-1" if "iso8859" in cfg.name else "utf-8"
        rec = read_comtrade(cfg, encoding=enc)
        assert rec.t.size > 0
        assert rec.analog
        for v in rec.analog.values():
            assert v.size == rec.t.size
        recs[cfg.name] = rec
    # one record in four encodings: the same samples
    ref = recs["pyc_sample_ascii.cfg"]
    for other in ("pyc_sample_ascii.cff", "rust_sample_2013_ascii.cfg"):
        rec = recs[other]
        assert rec.t.tolist() == pytest.approx(ref.t.tolist())
        for name, v in ref.analog.items():
            assert rec.analog[name].tolist() == pytest.approx(v.tolist())
    assert recs["pyc_sample_bin.cfg"].rev_year == "1999"
    assert recs["rust_sample_2013_bin.cfg"].rev_year == "2013"


# ---- PMU CSV ---------------------------------------------------------------


def test_pmu_csv(tmp_path: Path) -> None:
    ts = pa.array(
        [
            "2021-01-08T13:04:55.000",
            "2021-01-08T13:04:55.020",
            "2021-01-08T13:04:55.020",
            "2021-01-08T13:04:55.040",
            "2021-01-08T13:04:55.060",
        ]
    )
    tab = pa.table(
        {
            "Timestamp": ts,
            "VM": [230.0, 229.0, 229.0, 228.0, None],
            "VA": [179.0, -179.0, -179.0, -178.0, 0.0],
            "F": [50.0, 49.99, 49.99, 49.98, 49.97],
            "IM": [1.0, 1.0, 1.0, 1.0, 1.0],
            "IANG": [179.0, -179.0, -179.0, -178.0, 0.0],
        }
    )
    path = tmp_path / "pmu.csv"
    pacsv.write_csv(tab, path)
    cols = PmuColumns(time="Timestamp", vm="VM", va="VA", f="F", im="IM", ia="IANG")
    s = read_pmu_csv(path, cols, v_base=230.0, s_base=230.0 * 3.0, phases=3)
    assert s.t.tolist() == pytest.approx([0.0, 0.02, 0.04])  # dup + NaN dropped
    assert s.get("va").tolist() == pytest.approx([179.0, 181.0, 182.0])
    assert s.get("vm")[0] == pytest.approx(1.0)
    assert s.get("p")[0] == pytest.approx(1.0)
    assert s.get("q")[0] == pytest.approx(0.0, abs=1e-12)
    with pytest.raises(KeyError, match="time column"):
        read_pmu_csv(path, PmuColumns(time="time"))
    with pytest.raises(KeyError, match="no column 'X'"):
        read_pmu_csv(path, PmuColumns(vm="X"))
    # an explicit strptime format (no fraction)
    tab2 = pa.table(
        {"Timestamp": ["08/01/2021 13:04:55", "08/01/2021 13:04:56"], "VM": [1.0, 1.1]}
    )
    p2 = tmp_path / "pmu2.csv"
    pacsv.write_csv(tab2, p2)
    s2 = read_pmu_csv(p2, PmuColumns(vm="VM"), time_format="%d/%m/%Y %H:%M:%S")
    assert s2.t.tolist() == pytest.approx([0.0, 1.0])
    # fractional seconds (%f) and a repeated header (two-line export)
    tab3 = pa.Table.from_arrays(
        [
            pa.array(["14/04/2022 21:13:00.980", "14/04/2022 21:13:01.000"]),
            pa.array([1.0, 1.1]),
            pa.array([2.0, 2.2]),
        ],
        names=["Timestamp", "VM", "VM"],
    )
    p3 = tmp_path / "pmu3.csv"
    pacsv.write_csv(tab3, p3)
    s3 = read_pmu_csv(
        p3, PmuColumns(vm="VM.1"), v_base=2.0, time_format="%d/%m/%Y %H:%M:%S.%f"
    )
    assert s3.t.tolist() == pytest.approx([0.0, 0.02])
    assert s3.get("vm").tolist() == pytest.approx([1.0, 1.1])


def test_pmu_csv_seconds_and_pq_columns(tmp_path: Path) -> None:
    tab = pa.table(
        {"t": [10.0, 10.1, 10.2], "P": [5.0, 6.0, 7.0], "Q": [1.0, 1.0, 1.0]}
    )
    path = tmp_path / "pq.csv"
    pacsv.write_csv(tab, path)
    s = read_pmu_csv(path, PmuColumns(time="t", p="P", q="Q"), s_base=10.0)
    assert s.t.tolist() == pytest.approx([0.0, 0.1, 0.2])
    assert s.get("p").tolist() == pytest.approx([0.5, 0.6, 0.7])


# ---- alignment ---------------------------------------------------------------


def test_estimate_lag_and_onset() -> None:
    t = np.arange(0.0, 4.0, 0.005)
    ref = np.exp(-((t - 1.5) ** 2) / 0.02) + 0.3 * np.sin(3.0 * t)
    sig = np.interp(t - 0.037, t, ref)  # delayed by 37 ms
    assert estimate_lag(t, ref, t, sig, max_lag=0.2) == pytest.approx(0.037, abs=1e-3)
    assert estimate_lag(t, ref, t, ref, max_lag=0.1) == pytest.approx(0.0, abs=1e-6)
    assert estimate_lag(t, np.ones(t.size), t, sig, max_lag=0.1) == 0.0
    with pytest.raises(ValueError, match="overlap"):
        estimate_lag(t, ref, t + 10.0, sig, max_lag=0.1)
    step = np.where(t < 1.0, 1.0, 0.7)
    assert onset_time(t, step, threshold=0.05) == pytest.approx(1.0)
    assert np.isnan(onset_time(t, np.ones(t.size), threshold=0.05))


# ---- metrics ---------------------------------------------------------------


def test_compare_signal_bands() -> None:
    t = np.arange(0.0, 10.0, 0.01)
    meas = np.where(t < 1.0, 1.0, 1.0 - 0.5 * np.exp(-(t - 1.0)))
    spec = BandSpec(abs_tol=0.01, rel_tol=0.1, t_event=1.0, transient=4.0)
    same = compare_signal("p", t, meas, meas, spec)
    assert same["pass"] is True
    assert same["all_max_abs"] == 0.0
    assert same["excursion_meas"] == pytest.approx(0.5, rel=1e-3)
    assert same["band"] == pytest.approx(0.05, rel=1e-3)
    # 20 % larger response: outside the 10 % band at the peak
    sim = 1.0 + 1.2 * (meas - 1.0)
    big = compare_signal("p", t, meas, sim, spec)
    assert big["peak_err_rel"] == pytest.approx(-0.2, rel=1e-3)
    assert big["pass"] is False
    assert big["t_peak_err_s"] == pytest.approx(0.0)
    # delayed response: timing error of the peak; exclusion around 1.0 s
    late = np.where(t < 1.05, 1.0, 1.0 - 0.5 * np.exp(-(t - 1.05)))
    lt = compare_signal(
        "p", t, meas, late, BandSpec(t_event=1.0, exclude=[1.0], exclude_halfwidth=0.1)
    )
    assert lt["t_peak_err_s"] == pytest.approx(0.05, abs=0.011)
    assert lt["pass"] is True
    nan = compare_signal("p", t, meas, np.where(t < 5.0, meas, np.nan), spec)
    assert nan["samples"] == int((t < 5.0).sum())
    with pytest.raises(ValueError, match="no common"):
        compare_signal("p", t, meas, np.full(t.size, np.nan), spec)


def test_frequency_metrics_definitions() -> None:
    t = np.arange(0.0, 20.0, 0.02)
    # a dip: -0.2 Hz/s for 1 s from t = 2, then recovery to -0.1 Hz
    f = np.full(t.size, 50.0)
    on = (t >= 2.0) & (t < 3.0)
    f[on] = 50.0 - 0.2 * (t[on] - 2.0)
    after = t >= 3.0
    f[after] = 49.9 - 0.1 * np.exp(-(t[after] - 3.0))
    m = frequency_metrics(t, f, t_event=2.0)
    assert m["nadir_hz"] == pytest.approx(49.8, abs=1e-3)
    assert m["t_nadir_s"] == pytest.approx(3.0, abs=0.02)
    assert m["rocof_hz_s"] == pytest.approx(-0.2, abs=1e-6)
    assert m["f_qss_hz"] == pytest.approx(49.9, abs=1e-6)
    d = compare_frequency(t, f, f - 0.01 * (t >= 2.0), t_event=2.0)
    assert d["nadir_err_mhz"] == pytest.approx(-10.0, abs=1e-6)
    # the same deviations from a shifted pre-event value: no model error
    assert d["nadir_dev_err_mhz"] == pytest.approx(0.0, abs=1e-6)
    assert d["traj_max_abs_mhz"] == pytest.approx(0.0, abs=1e-6)
    d2 = compare_frequency(t, f, 50.0 + 1.1 * (f - 50.0), t_event=2.0)
    assert d2["nadir_dev_err_mhz"] == pytest.approx(-20.0, abs=1e-6)
    # rise instead of dip: RoCoF in the rising direction
    up = frequency_metrics(t, 100.0 - f, t_event=2.0)
    assert up["rocof_hz_s"] == pytest.approx(0.2, abs=1e-6)
    short = frequency_metrics(t[:110], f[:110], t_event=2.0, rocof_window=5.0)
    assert np.isnan(short["rocof_hz_s"])
    with pytest.raises(ValueError, match="after the event"):
        frequency_metrics(t, f, t_event=100.0)


def test_report_writes(tmp_path: Path) -> None:
    files = write_metrics(
        [{"signal": "p", "x": 1.0}, {"signal": "q", "y": 2}], tmp_path
    )
    rows = json.loads(files[0].read_text(encoding="utf-8"))
    assert rows[1]["y"] == 2
    back = pacsv.read_csv(files[1])
    assert back.column_names == ["signal", "x", "y"]
    t = np.linspace(0.0, 1.0, 11)
    png = plot_overlay(
        tmp_path / "o.png",
        t,
        {"p": (t, t, 0.1)},
        title="x",
        units={"p": "p.u."},
        t_event=0.5,
    )
    assert png is not None and png.stat().st_size > 0


# ---- CLI -------------------------------------------------------------------


def test_cli_comtrade_compare_frequency(tmp_path: Path) -> None:
    t = np.arange(0.0, 2.0, 1.0 / FS)
    vmag = np.where(t < 0.5, 1.0, 0.9) * 100.0
    data = _three_phase(t, vmag, F_N, 0.0, 1.0, 0.0)
    cfg = _write_comtrade(tmp_path / "ev", t, data, "BINARY", "2013")
    play = tmp_path / "play.csv"
    meas = tmp_path / "meas.parquet"
    rc = cli.main(
        [
            "comtrade",
            str(cfg),
            "--va",
            "VA",
            "--vb",
            "VB",
            "--vc",
            "VC",
            "--ia",
            "IA",
            "--ib",
            "IB",
            "--ic",
            "IC",
            "--v-base",
            "100",
            "--s-base",
            "300",
            "--pre",
            "0.2",
            "--dt",
            "0.005",
            "--playback",
            str(play),
            "--measured",
            str(meas),
        ]
    )
    assert rc == 0
    pl = read_table(play)
    assert list(pl.columns) == ["vm", "va", "f"]
    assert pl.t[0] == pytest.approx(-0.3 + 1.0 / (2 * F_N), abs=0.01)
    ms = read_table(meas)
    assert {"p", "q", "im"} <= ms.columns.keys()
    # a "simulation" equal to the measurement, delayed 10 ms, p sign flipped
    sim = Series(ms.t + 0.01, {"poi.p": -ms.get("p"), "B.vm": ms.get("vm")})
    traj = write_table(tmp_path / "traj.csv", sim)
    out = tmp_path / "cmp"
    rc = cli.main(
        [
            "compare",
            "--measured",
            str(meas),
            "--simulated",
            str(traj),
            "--signal",
            "p=poi.p*-1",
            "--signal",
            "vm=B.vm",
            "--align",
            "xcorr",
            "--align-signal",
            "vm",
            "--max-lag",
            "0.05",
            "--t-event",
            "0.2",
            "--exclude",
            "0.2",
            "--out-dir",
            str(out),
            "--plot",
        ]
    )
    assert rc == 0
    rows = json.loads((out / "metrics.json").read_text(encoding="utf-8"))
    assert rows[0]["lag_s"] == pytest.approx(0.01, abs=2e-3)
    assert (out / "compare.png").exists()
    # frequency: the measured f vs a Δω trace
    fm = Series(ms.t, {"f": 60.0 + 0.0 * ms.t})
    write_table(tmp_path / "fm.csv", fm)
    fs = write_table(tmp_path / "fs.csv", Series(ms.t, {"g.dw": 0.0 * ms.t}))
    rc = cli.main(
        [
            "frequency",
            "--measured",
            str(tmp_path / "fm.csv"),
            "--simulated",
            str(fs),
            "--sim-col",
            "g.dw",
            "--sim-kind",
            "pu_dev",
            "--f-nominal",
            "60",
            "--t-event",
            "0.0",
            "--out-dir",
            str(out),
            "--plot",
        ]
    )
    assert rc == 0
    fr = json.loads((out / "frequency_metrics.json").read_text("utf-8"))
    assert fr[0]["nadir_err_mhz"] == pytest.approx(0.0, abs=1e-9)
    assert (
        cli.main(
            [
                "compare",
                "--measured",
                str(meas),
                "--simulated",
                str(traj),
                "--signal",
                "zz=B.vm",
                "--out-dir",
                str(out),
            ]
        )
        == 2
    )


def test_cli_pmu(tmp_path: Path) -> None:
    tab = pa.table(
        {
            "t": [100.0, 100.5, 101.0, 101.5],
            "V": [1.0, 0.9, 0.95, 1.0],
            "A": [0.0, 1.0, 2.0, 3.0],
            "F": [50.0, 49.9, 49.95, 50.0],
        }
    )
    src = tmp_path / "pmu.csv"
    pacsv.write_csv(tab, src)
    rc = cli.main(
        [
            "pmu",
            str(src),
            "--time-col",
            "t",
            "--vm-col",
            "V",
            "--va-col",
            "A",
            "--f-col",
            "F",
            "--event-time",
            "0.5",
            "--pre",
            "1.0",
            "--playback",
            str(tmp_path / "p.parquet"),
            "--measured",
            str(tmp_path / "m.csv"),
            "--t0",
            "0.0",
        ]
    )
    assert rc == 0
    pl = read_table(tmp_path / "p.parquet")
    assert pl.t.tolist() == pytest.approx([0.5, 1.0, 1.5, 2.0])
    assert (
        cli.main(
            [
                "compare",
                "--measured",
                str(tmp_path / "m.csv"),
                "--simulated",
                str(tmp_path / "m.csv"),
                "--signal",
                "novalue",
                "--out-dir",
                str(tmp_path),
            ]
        )
        == 2
    )
