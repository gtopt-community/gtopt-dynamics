# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Settings of the GUI backend, from the environment.

Closed by default: the engine is an explicit ``GTOPT_STAB_BIN``, else the
checkout's own build, else the self-contained install prefix
(``GTOPT_STABILITY_PREFIX``, default ``~/opt/gtopt-stability``; never
``~/.local`` or ``/usr/local``), never a ``gtopt_stab`` found on ``PATH``;
cases are opened only below the configured roots.
"""

from __future__ import annotations

import os
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
ENGINE_NAME = "gtopt_stab"
#: the one directory an install of gtopt-dynamics lives in (owner rule)
DEFAULT_PREFIX = "~/opt/gtopt-stability"


@dataclass(frozen=True)
class Settings:
    """Resolved backend settings."""

    repo_root: Path
    engine: Path | None
    workdir: Path
    roots: tuple[Path, ...]
    schema_file: Path
    web_dist: Path
    host: str = "127.0.0.1"
    port: int = 8765
    nice: int = 0
    allowed_hosts: frozenset[str] = frozenset()

    @property
    def cases_root(self) -> Path:
        """The checkout's own example cases."""
        return self.repo_root / "cases"

    @property
    def libraries(self) -> tuple[Path, ...]:
        """Default plant-type libraries offered to every case."""
        return tuple(sorted((self.repo_root / "lib" / "plant_types").glob("*.json")))


def find_engine(repo_root: Path, env: Mapping[str, str]) -> Path | None:
    """The engine binary: ``GTOPT_STAB_BIN``, a build of this checkout, the prefix."""
    explicit = env.get("GTOPT_STAB_BIN", "").strip()
    if explicit:
        path = Path(explicit).expanduser()
        return path if path.is_file() else None
    candidates = [repo_root / "build" / "standalone" / ENGINE_NAME]
    candidates += sorted(repo_root.glob(f"build*/standalone/{ENGINE_NAME}"))
    prefix = env.get("GTOPT_STABILITY_PREFIX", "").strip() or DEFAULT_PREFIX
    candidates.append(Path(prefix).expanduser() / "bin" / ENGINE_NAME)
    for path in candidates:
        if path.is_file():
            return path
    return None


def load_settings(env: Mapping[str, str] | None = None) -> Settings:
    """Settings from ``env`` (default ``os.environ``)."""
    env = os.environ if env is None else env
    repo_root = Path(env.get("STABGUI_REPO_ROOT", str(REPO_ROOT))).resolve()
    default_work = Path.home() / ".cache" / "gtopt-stability-gui"
    workdir = Path(env.get("STABGUI_WORKDIR", str(default_work))).expanduser()
    roots = [repo_root / "cases", repo_root / "lib", workdir]
    extra = env.get("STABGUI_ROOTS", "")
    roots += [Path(p).expanduser() for p in extra.split(os.pathsep) if p.strip()]
    return Settings(
        repo_root=repo_root,
        engine=find_engine(repo_root, env),
        workdir=workdir.resolve(),
        roots=tuple(r.resolve() for r in roots),
        schema_file=repo_root / "schema" / "registry.json",
        web_dist=repo_root / "gui" / "web" / "dist",
        host=env.get("STABGUI_HOST", "127.0.0.1"),
        port=int(env.get("STABGUI_PORT", "8765")),
        nice=int(env.get("STABGUI_NICE", "0")),
        allowed_hosts=frozenset(
            h.strip().lower()
            for h in env.get("GTOPT_GUI_ALLOWED_HOSTS", "").split(",")
            if h.strip()
        ),
    )


def is_within(path: Path, roots: tuple[Path, ...]) -> bool:
    """Whether the resolved ``path`` lies below one of ``roots``."""
    resolved = path.resolve()
    return any(resolved == r or resolved.is_relative_to(r) for r in roots)
