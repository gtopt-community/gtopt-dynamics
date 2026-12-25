# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Build and simulate an exported model in OpenModelica (docker).

Two backends, the same steps as ``cases/openipsl_*/reference/
run_openmodelica.sh`` (which keep working on their own):

* ``ompython`` (preferred): OMPython's docker session
  (``OMCProcessDocker`` in OMPython 4, ``OMCSessionDocker`` in 3);
* ``mos``: a ``.mos`` script run by ``omc`` in ``docker run``.

Both use the image ``openmodelica/openmodelica:v1.27.1-minimal``, the
OpenIPSL tree mounted read-only at ``/openipsl`` and the work directory
at ``/work`` (MSL 4.0.0 is installed once into ``<work>/home``).
OMPython is optional (``pip install .[omc]``) and is imported only here.
"""

from __future__ import annotations

import contextlib
import os
import re
import shlex
import subprocess
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path

IMAGE = "openmodelica/openmodelica:v1.27.1-minimal"
MSL_VERSION = "4.0.0"


class OmcError(RuntimeError):
    """OpenModelica did not build or simulate the model."""


@dataclass
class OmcJob:
    """One simulation."""

    model_file: Path  # in the work dir
    model_name: str
    work: Path
    openipsl: Path  # directory holding OpenIPSL/package.mo
    stop_time: float
    intervals: int
    tolerance: float = 1e-6
    variables: Sequence[str] = field(default_factory=list)
    image: str = IMAGE
    prefix: str = "omc"

    @property
    def result_csv(self) -> Path:
        """The CSV result OpenModelica writes."""
        return self.work / f"{self.prefix}_res.csv"

    def variable_filter(self) -> str:
        """The ``variableFilter`` regular expression (``time`` + signals)."""
        if not self.variables:
            return ".*"
        return "|".join(["time", *(re.escape(v) for v in sorted(set(self.variables)))])


def _mos_str(s: str) -> str:
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def mos_script(job: OmcJob) -> str:
    """The ``.mos`` script of *job* (paths as seen in the container)."""
    return "\n".join(
        [
            f'loadModel(Modelica, {{"{MSL_VERSION}"}}); getErrorString();',
            'loadFile("/openipsl/OpenIPSL/package.mo"); getErrorString();',
            f"loadFile({_mos_str('/work/' + job.model_file.name)}); getErrorString();",
            f"simulate({job.model_name}, startTime=0, stopTime={job.stop_time!r}, "
            f"numberOfIntervals={job.intervals}, tolerance={job.tolerance!r}, "
            f'outputFormat="csv", fileNamePrefix={_mos_str(job.prefix)}, '
            f"variableFilter={_mos_str(job.variable_filter())}); getErrorString();",
            "",
        ]
    )


INSTALL_MSL = (
    "updatePackageIndex(); "
    f'installPackage(Modelica, "{MSL_VERSION}"); getErrorString();\n'
)


def docker_command(job: OmcJob, script: str) -> list[str]:
    """``docker run`` of ``omc <script>`` for *job*."""
    uid = os.getuid() if hasattr(os, "getuid") else 1000
    gid = os.getgid() if hasattr(os, "getgid") else 1000
    return [
        "docker",
        "run",
        "--rm",
        "-u",
        f"{uid}:{gid}",
        "-e",
        "HOME=/work/home",
        "-v",
        f"{job.work.resolve()}:/work",
        "-v",
        f"{job.openipsl.resolve()}:/openipsl:ro",
        "-w",
        "/work",
        job.image,
        "omc",
        script,
    ]


def run_mos(job: OmcJob, *, dry_run: bool = False) -> list[list[str]]:
    """Simulate *job* with ``omc`` scripts in docker; the commands run
    (all of them are returned, and only returned with *dry_run*)."""
    job.work.mkdir(parents=True, exist_ok=True)
    (job.work / "home").mkdir(exist_ok=True)
    (job.work / "install_msl.mos").write_text(INSTALL_MSL, encoding="utf-8")
    (job.work / "run_omc.mos").write_text(mos_script(job), encoding="utf-8")
    cmds = []
    msl = job.work / "home" / ".openmodelica" / "libraries" / f"Modelica {MSL_VERSION}"
    if not msl.exists():
        cmds.append(docker_command(job, "install_msl.mos"))
    cmds.append(docker_command(job, "run_omc.mos"))
    if dry_run:
        return cmds
    log = job.work / "omc.log"
    with log.open("w", encoding="utf-8") as fh:
        for c in cmds:
            fh.write("$ " + shlex.join(c) + "\n")
            fh.flush()
            proc = subprocess.run(c, stdout=fh, stderr=subprocess.STDOUT, check=False)
            if proc.returncode != 0:
                raise OmcError(
                    f"{shlex.join(c)} failed (exit {proc.returncode}, log {log})"
                )
    if not job.result_csv.is_file():
        raise OmcError(f"OpenModelica wrote no {job.result_csv.name} (log {log})")
    return cmds


def run_ompython(job: OmcJob) -> None:
    """Simulate *job* through OMPython's docker session."""
    try:
        import OMPython  # pylint: disable=import-outside-toplevel
    except ImportError as exc:
        raise OmcError(
            "OMPython is not installed (pip install '.[omc]'), or use --backend mos"
        ) from exc
    session_cls = getattr(OMPython, "OMCProcessDocker", None) or getattr(
        OMPython, "OMCSessionDocker", None
    )
    if session_cls is None:
        raise OmcError("this OMPython has no docker session; use --backend mos")
    job.work.mkdir(parents=True, exist_ok=True)
    (job.work / "home").mkdir(exist_ok=True)
    session = session_cls(
        docker=job.image,
        dockerExtraArgs=[
            "-e",
            "HOME=/work/home",
            "-v",
            f"{job.work.resolve()}:/work",
            "-v",
            f"{job.openipsl.resolve()}:/openipsl:ro",
            "-w",
            "/work",
        ],
    )
    try:
        script = INSTALL_MSL + mos_script(job)
        for stmt in [s for s in script.split(";") if s.strip()]:
            out = session.sendExpression(stmt.strip())
            if stmt.strip().startswith(("loadModel", "loadFile")) and out is False:
                err = session.sendExpression("getErrorString()")
                raise OmcError(f"{stmt.strip()} failed: {err}")
    finally:
        with contextlib.suppress(Exception):  # the session may be gone
            session.sendExpression("quit()")
    if not job.result_csv.is_file():
        raise OmcError(f"OpenModelica wrote no {job.result_csv.name}")
