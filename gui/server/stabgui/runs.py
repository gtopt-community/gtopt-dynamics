# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Engine runs: launch ``gtopt_dyn``, follow progress, collect outputs.

Each run lives in ``<workspace>/runs/<run id>/``: a frozen copy of the two
input documents, ``run.json`` (options and status), ``engine.log``
(stdout + stderr), ``trajectory.csv`` / ``trajectory.parquet`` and the
engine's ``report.json``.  The solve has no timeout; Stop signals the
exact child PID: Stop is SIGTERM (graceful, the engine writes the partial
trajectory and its status), Checkpoint is SIGUSR1, SIGKILL only on an
explicit confirmed request.  Progress comes from the engine's
``solver_status.json`` (gtopt's status document) when present, else from
its ``progress T`` lines.  Core dumps are enabled (``ulimit -c
unlimited``, cwd = run dir).
"""

from __future__ import annotations

import re
import shutil
import signal
import subprocess
import threading
import uuid
from datetime import UTC, datetime
from pathlib import Path
from typing import Any, Literal

import pyarrow.parquet as pq
from gtopt_shared.atomic_write import write_text_atomic
from gtopt_shared.output_reader import read_csv_file
from gtopt_shared.parquet import probe_parquet_codec
from pydantic import BaseModel, Field

from .protections import PROTECTION_DIR, has_protections
from .schema import JsonDict, dumps, engine_flags, read_json_object
from .workspace import (
    DYNAMIC_FILE,
    NETWORK_FILE,
    SEQUENCE_DIR,
    CaseError,
    copy_sequences,
    sequence_files,
)

#: copies of the workspace documents a run's prepared inputs came from
SOURCE_FILES = ("source.network.json", "source.dynamic.dyn.json")

RunState = Literal["queued", "running", "finished", "failed", "stopped", "killed"]
RunAction = Literal["stop", "checkpoint", "kill"]
RUN_FILE = "run.json"
LOG_FILE = "engine.log"
CSV_FILE = "trajectory.csv"
PARQUET_FILE = "trajectory.parquet"
REPORT_FILE = "report.json"
STATUS_FILE = "solver_status.json"
_PROGRESS = re.compile(r"^progress\s+([-+0-9.eE]+)\s*$")
_ID = re.compile(r"^[A-Za-z0-9_-]{1,64}$")


class RunOptions(BaseModel):
    """Engine options exposed by the GUI (``gtopt_dyn --help``)."""

    solver: Literal["bdf", "trap", "cheb"] = "bdf"
    t_end: float = Field(10.0, gt=0)
    dt: float = Field(0.01, gt=0)
    rtol: float | None = Field(None, gt=0)
    atol: float | None = Field(None, gt=0)
    h: float | None = Field(None, gt=0, description="fixed step of trap [s]")
    h_max: float | None = Field(None, gt=0, description="largest BDF step [s]")
    degree: int | None = Field(None, ge=2, description="initial Chebyshev degree")
    window: float | None = Field(None, gt=0, description="Chebyshev window [s]")
    lu: Literal["builtin", "auto", "eigen", "klu", "superlu"] = "builtin"
    label: str = Field("", max_length=80)
    #: id of an operating point of the workspace (gtopt, §4.5) to start from
    operating_point: str | None = None
    #: run although the point's network fingerprint differs (recorded)
    allow_network_mismatch: bool = False

    def args(self) -> list[str]:
        """Command-line options of the engine."""
        out = [
            "--solver",
            self.solver,
            "--t-end",
            repr(self.t_end),
            "--dt",
            repr(self.dt),
            "--lu",
            self.lu,
        ]
        optional = {
            "--rtol": self.rtol,
            "--atol": self.atol,
            "--h": self.h,
            "--h-max": self.h_max,
            "--degree": self.degree,
            "--window": self.window,
        }
        for flag, value in optional.items():
            if value is not None:
                out += [flag, repr(value)]
        return out


class RunInfo(BaseModel):
    """Status of one run (``run.json``)."""

    id: str
    workspace: str
    options: RunOptions
    state: RunState = "queued"
    created: str
    started: str | None = None
    finished: str | None = None
    progress: float = 0.0
    returncode: int | None = None
    pid: int | None = None
    error: str | None = None
    stop: Literal["stop", "kill"] | None = None
    command: list[str] = Field(default_factory=list)
    #: what preparing the inputs did (operating point applied, mismatch allowed)
    notes: list[str] = Field(default_factory=list)
    #: why the run is NOT COHERENT with the case (a fingerprint mismatch
    #: run anyway); shown on every verdict, plot and export of the run
    not_coherent: str | None = None


def _now() -> str:
    return datetime.now(UTC).isoformat(timespec="milliseconds")


# `ulimit -c unlimited` then exec the engine: the shell becomes the engine
# (same PID), so Stop still signals the exact process.
_CORE_WRAPPER = ["sh", "-c", 'ulimit -c unlimited 2>/dev/null; exec "$@"', "sh"]


PHASES = ("load_s", "build_s", "integrate_s", "write_s")


def read_phases(run_dir: Path) -> dict[str, float] | None:
    """Wall time of the engine's phases (``--report`` ``phases``), if written."""
    report = read_json_object(run_dir / REPORT_FILE) or {}
    phases = report.get("phases")
    if not isinstance(phases, dict):
        return None
    out = {
        k: float(v)
        for k, v in phases.items()
        if k in PHASES and isinstance(v, (int, float))
    }
    return out or None


class RunManager:
    """Starts runs and tracks the live ones."""

    def __init__(self, engine: Path | None, nice: int = 0) -> None:
        self.engine = engine
        self.nice = nice
        self._procs: dict[str, subprocess.Popen[str]] = {}
        self._threads: dict[str, threading.Thread] = {}
        self._live: dict[str, RunInfo] = {}
        self._lock = threading.Lock()
        help_text = engine_help(engine)
        # Parquet when the engine's --out takes it (gtopt's writer), else CSV
        self.out_file = PARQUET_FILE if ".parquet" in help_text else CSV_FILE
        # SIGUSR1 kills a process without a handler: only when announced
        self.can_checkpoint = "SIGUSR1" in help_text

    # ---- files --------------------------------------------------------
    @staticmethod
    def run_dir(ws_dir: Path, run_id: str) -> Path:
        """Directory of a run (must exist)."""
        if not _ID.match(run_id):
            raise CaseError(f"bad run id {run_id!r}")
        path = ws_dir / "runs" / run_id
        if not (path / RUN_FILE).is_file():
            raise CaseError(f"no run {run_id}")
        return path

    @staticmethod
    def info(run_dir: Path) -> RunInfo:
        """Saved status of a run."""
        return RunInfo.model_validate_json((run_dir / RUN_FILE).read_text("utf-8"))

    @staticmethod
    def _save(run_dir: Path, info: RunInfo) -> None:
        tmp = run_dir / (RUN_FILE + ".tmp")
        tmp.write_text(info.model_dump_json(indent=2), encoding="utf-8")
        tmp.replace(run_dir / RUN_FILE)

    def list_runs(self, ws_dir: Path) -> list[RunInfo]:
        """Runs of a workspace, newest first."""
        runs_dir = ws_dir / "runs"
        out = [
            self.info(p)
            for p in runs_dir.iterdir()
            if runs_dir.is_dir() and (p / RUN_FILE).is_file()
        ]
        return sorted(out, key=lambda r: r.created, reverse=True)

    # ---- lifecycle ----------------------------------------------------
    def start(
        self,
        ws_id: str,
        ws_dir: Path,
        options: RunOptions,
        inputs: tuple[JsonDict, JsonDict] | None = None,
        notes: list[str] | None = None,
        *,
        not_coherent: str | None = None,
    ) -> RunInfo:
        """Freeze the inputs and launch the engine in a thread."""
        if self.engine is None:
            raise CaseError(
                "gtopt_dyn not found: build the checkout or set GTOPT_DYN_BIN"
            )
        stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%S")
        run_id = f"{stamp}-{uuid.uuid4().hex[:6]}"
        run_dir = ws_dir / "runs" / run_id
        run_dir.mkdir(parents=True)
        if inputs is None:
            shutil.copyfile(ws_dir / NETWORK_FILE, run_dir / NETWORK_FILE)
            shutil.copyfile(ws_dir / DYNAMIC_FILE, run_dir / DYNAMIC_FILE)
        else:
            write_text_atomic(run_dir / NETWORK_FILE, dumps(inputs[0]))
            write_text_atomic(run_dir / DYNAMIC_FILE, dumps(inputs[1]))
            # the workspace documents the inputs were made from (health: current?)
            shutil.copyfile(ws_dir / NETWORK_FILE, run_dir / SOURCE_FILES[0])
            shutil.copyfile(ws_dir / DYNAMIC_FILE, run_dir / SOURCE_FILES[1])
        sequences = sequence_files(ws_dir)
        copy_sequences(sequences, run_dir / SEQUENCE_DIR)
        command = [
            str(self.engine),
            "--case",
            NETWORK_FILE,
            "--dyn",
            DYNAMIC_FILE,
            *(a for f in sequences for a in ("--sc", f"{SEQUENCE_DIR}/{f.name}")),
            *options.args(),
            "--out",
            self.out_file,
            "--report",
            REPORT_FILE,
            "--progress",
            "1",
            *self._protection_args(run_dir),
        ]
        command = [*_CORE_WRAPPER, *command]
        if self.nice > 0:
            command = ["nice", "-n", str(self.nice), *command]
        info = RunInfo(
            id=run_id,
            workspace=ws_id,
            options=options,
            created=_now(),
            command=command,
            notes=list(notes or []),
            not_coherent=not_coherent,
        )
        self._save(run_dir, info)
        thread = threading.Thread(
            target=self._execute, args=(run_dir, info), daemon=True, name=run_id
        )
        with self._lock:
            self._threads[run_id] = thread
            self._live[run_id] = info
        thread.start()
        return info

    def _protection_args(self, run_dir: Path) -> list[str]:
        """``--protection-out`` for a case with protections (newer engines).

        The frequency metrics start at the first scheduled event.
        """
        dyn = read_json_object(run_dir / DYNAMIC_FILE) or {}
        if (
            self.engine is None
            or not has_protections(dyn)
            or "--protection-out" not in engine_flags(str(self.engine))
        ):
            return []
        times = [
            float(e["time"])
            for e in dyn.get("event_array") or []
            if isinstance(e, dict) and isinstance(e.get("time"), (int, float))
        ]
        return [
            "--protection-out",
            PROTECTION_DIR,
            "--t-event",
            repr(min(times, default=0.0)),
        ]

    def _execute(self, run_dir: Path, info: RunInfo) -> None:
        log_path = run_dir / LOG_FILE
        with log_path.open("w", encoding="utf-8") as log:
            try:
                proc = subprocess.Popen(  # pylint: disable=consider-using-with
                    info.command,
                    cwd=run_dir,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                )
            except OSError as exc:
                info.state = "failed"
                info.error = str(exc)
                info.finished = _now()
                self._save(run_dir, info)
                return
            with self._lock:
                self._procs[info.id] = proc
                info.state = "running"
                info.pid = proc.pid
                info.started = _now()
                self._save(run_dir, info)
            assert proc.stdout is not None
            for line in proc.stdout:
                match = _PROGRESS.match(line)
                if match:
                    with self._lock:
                        info.progress = min(
                            1.0, float(match.group(1)) / info.options.t_end
                        )
                        self._save(run_dir, info)
                    continue
                log.write(line)
                log.flush()
            returncode = proc.wait()
        with self._lock:
            self._procs.pop(info.id, None)
            self._live.pop(info.id, None)
            info.returncode = returncode
            info.finished = _now()
            stop = info.stop
            has_traj = trajectory_path(run_dir) is not None
            if stop is None and returncode == 0:
                info.state = "finished"
                info.progress = 1.0
            elif stop is not None:
                # SIGTERM: the engine writes its partial trajectory + status
                info.state = "stopped" if stop == "stop" else "killed"
            else:
                info.state = "failed"
                info.error = _last_lines(log_path) or f"exit code {returncode}"
            if has_traj:
                try:
                    ensure_parquet(run_dir)
                except (OSError, ValueError) as exc:
                    info.state = "failed"
                    info.error = f"trajectory: {exc}"
            self._save(run_dir, info)

    def wait(self, run_id: str) -> None:
        """Block until a run's thread is done (tests, shutdown)."""
        with self._lock:
            thread = self._threads.get(run_id)
        if thread is not None:
            thread.join()

    def signal(self, run_dir: Path, action: RunAction) -> RunInfo:
        """Signal the run's own child (exact PID, never a process group).

        ``stop``: SIGTERM, graceful (partial trajectory + status written);
        ``checkpoint``: SIGUSR1; ``kill``: SIGKILL, only on an explicit,
        confirmed user request (the route demands ``confirm``).
        """
        with self._lock:
            saved = self.info(run_dir)
            info = self._live.get(saved.id, saved)
            proc = self._procs.get(info.id)
            if proc is None or info.state != "running":
                return saved
            if action == "checkpoint":
                if not self.can_checkpoint:
                    raise CaseError("this engine has no SIGUSR1 checkpoint")
                proc.send_signal(signal.SIGUSR1)
                return info
            info.stop = action
            self._save(run_dir, info)
            if action == "kill":
                proc.kill()
            else:
                proc.terminate()
        return info

    def delete(self, run_dir: Path) -> None:
        """Remove a finished run."""
        info = self.info(run_dir)
        if info.state in ("queued", "running"):
            raise CaseError("stop the run before deleting it")
        shutil.rmtree(run_dir)


def engine_help(engine: Path | None) -> str:
    """``gtopt_dyn --help`` (capability probe; empty without an engine)."""
    if engine is None:
        return ""
    try:
        out = subprocess.run(
            [str(engine), "--help"],
            capture_output=True,
            text=True,
            check=False,
            timeout=30,  # admin probe, not a solve
        )
    except (OSError, subprocess.SubprocessError):
        return ""
    return out.stdout


def trajectory_path(run_dir: Path) -> Path | None:
    """The run's trajectory: Parquet first (gtopt's writer), CSV fallback."""
    for name in (PARQUET_FILE, CSV_FILE):
        path = run_dir / name
        if path.is_file() and path.stat().st_size > 0:
            return path
    return None


def ensure_parquet(run_dir: Path) -> Path:
    """The Parquet trajectory, converted once from the CSV when needed."""
    parquet = run_dir / PARQUET_FILE
    if parquet.is_file():
        return parquet
    to_parquet(run_dir / CSV_FILE, parquet)
    return parquet


def read_status(run_dir: Path) -> dict[str, Any] | None:
    """The engine's live ``solver_status.json`` (gtopt's status document,
    the one gtopt_monitor / run_gtopt read), when the engine writes one."""
    for path in (run_dir / STATUS_FILE, run_dir / "output" / STATUS_FILE):
        if path.is_file():
            # None while it is being rewritten: next poll
            return read_json_object(path)
    return None


def status_progress(status: dict[str, Any], t_end: float) -> float | None:
    """Fraction done from a status document (simulated time over t_end)."""
    realtime = status.get("realtime")
    candidates = [status.get("progress"), status.get("sim_time")]
    if isinstance(realtime, dict):
        candidates += [realtime.get("progress"), realtime.get("sim_time")]
    for i, value in enumerate(candidates):
        if isinstance(value, int | float):
            frac = float(value) if i % 2 == 0 else float(value) / t_end
            return max(0.0, min(1.0, frac))
    return None


def to_parquet(csv_path: Path, parquet_path: Path) -> None:
    """Trajectory CSV → Parquet with gtopt's codec convention (zstd)."""
    table = read_csv_file(csv_path)
    pq.write_table(table, parquet_path, compression=probe_parquet_codec("zstd"))


def _last_lines(path: Path, count: int = 5) -> str:
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError:
        return ""
    return "\n".join(lines[-count:])


def read_log(run_dir: Path, offset: int = 0) -> tuple[str, int]:
    """Log text from byte ``offset`` and the new offset."""
    path = run_dir / LOG_FILE
    if not path.is_file():
        return "", offset
    with path.open("rb") as f:
        f.seek(max(0, offset))
        data = f.read()
    return data.decode("utf-8", errors="replace"), offset + len(data)
