# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Case discovery and workspaces (an editable copy of one case).

A case is a directory with a network ``*.json`` and one or more dynamic
side-cars ``*.dyn.json`` (optionally ``reference/*.csv`` trajectories and
``*.sc.json`` sequence data, the engine's ``--sc``).
A side-car may name more files: ``network`` (a file or a list, like
gtopt's planning files), ``files`` (libraries of plant types, instance
and event files) and ``protection_files``; they are the case's layers,
merged by uid (``case_files.py``).  Opening a case copies every layer into a
workspace ``<workdir>/workspaces/<id>/layers/`` and writes the merged
documents (``network.json``, ``dynamic.dyn.json``: what runs) next to
``reference/``, ``layout.json`` and ``runs/``; edits never touch the
source until "save as".
"""

from __future__ import annotations

import io
import json
import os
import re
import shutil
import tempfile
import uuid
import zipfile
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

from gtopt_shared.atomic_write import write_text_atomic
from gtopt_shared.safe_archive import (
    ArchiveLimitError,
    check_zip,
    extractall_zip,
    safe_member_name,
)
from pydantic import BaseModel, Field

from .case_files import (
    Layer,
    LibraryEdit,
    Merged,
    classify,
    merge,
    split,
)
from .config import is_within
from .diagram import DIAGRAM_FILE, copy_side_car, side_car_candidates
from .protections import ProtectionEdit
from .schema import JsonDict, dumps

NETWORK_FILE = "network.json"
DYNAMIC_FILE = "dynamic.dyn.json"
LAYOUT_FILE = "layout.json"
LAYERS_FILE = "layers.json"
LAYERS_DIR = "layers"
#: sequence data of the unbalanced faults (``gtopt_dyn --sc``), copied as is
SEQUENCE_SUFFIX = ".sc.json"
SEQUENCE_DIR = "sequence"
META_FILE = "meta.json"
MAX_ZIP_BYTES = 512 * 1024 * 1024
MAX_ZIP_MEMBERS = 10_000
_ID = re.compile(r"^[A-Za-z0-9_-]{1,64}$")


class CaseError(Exception):
    """A case or workspace operation that cannot be done."""


class CaseInfo(BaseModel):
    """A case directory on disk."""

    name: str
    path: str
    networks: list[str]
    dynamics: list[str]
    #: sequence data files (``--sc``)
    sequences: list[str] = Field(default_factory=list)
    references: list[str] = Field(default_factory=list)
    readme: str | None = None
    diagram: bool = False


class StoredLayer(BaseModel):
    """A layer of a workspace: the case's file name and its stored copy."""

    layer: Layer
    stored: str
    #: absolute source path (save back / export of outside libraries)
    origin: str | None = None


class WorkspaceMeta(BaseModel):
    """Where a workspace came from."""

    id: str
    name: str
    source: str
    network_file: str
    dynamic_file: str
    created: str


def _is_dynamic(p: Path) -> bool:
    return p.name.endswith(".dyn.json")


_CASE_ARG = re.compile(r"--case\s+(\S+\.json)")


def _readme_networks(path: Path) -> list[str]:
    """Network files named by ``--case FILE`` in the case's README."""
    readme = path / "README.md"
    if not readme.is_file():
        return []
    found = _CASE_ARG.findall(readme.read_text(encoding="utf-8"))
    return [n for n in dict.fromkeys(found) if (path / n).is_file()]


def describe_case(path: Path) -> CaseInfo | None:
    """The case in ``path``, or None when it has no network + side-car."""
    if not path.is_dir():
        return None
    files = sorted(p for p in path.iterdir() if p.is_file())
    dyns = [p.name for p in files if _is_dynamic(p)]
    named: set[str] = set()
    for d in dyns:
        try:
            data = read_json(path / d)
        except CaseError:
            continue
        for key in ("files", "protection_files"):
            value = data.get(key)
            if isinstance(value, list):
                named |= {Path(str(v)).name for v in value if "/" not in str(v)}
    nets = [
        p.name
        for p in files
        if p.suffix == ".json"
        and not _is_dynamic(p)
        # side-cars of other tools, never a network
        and not p.name.endswith((".diagram.json", SEQUENCE_SUFFIX))
        # instance, event and library files of a side-car
        and p.name not in named
    ]
    if not nets and dyns:
        # no network of its own (a side-car on another case's network): the
        # case card offers the networks its README runs with (--case FILE)
        nets = _readme_networks(path)
    if not nets or not dyns:
        return None
    refs = sorted(
        str(p.relative_to(path)) for p in path.glob("reference/*.csv") if p.is_file()
    )
    readme = path / "README.md"
    return CaseInfo(
        name=path.name,
        path=str(path),
        networks=nets,
        dynamics=dyns,
        sequences=[p.name for p in files if p.name.endswith(SEQUENCE_SUFFIX)],
        references=refs,
        readme=readme.read_text(encoding="utf-8") if readme.is_file() else None,
        diagram=any(c.is_file() for c in side_car_candidates(path, dyns + nets)),
    )


def list_cases(roots: tuple[Path, ...], skip: Path | None = None) -> list[CaseInfo]:
    """Cases directly in, or one level below, each root."""
    out: list[CaseInfo] = []
    seen: set[Path] = set()
    for root in roots:
        if not root.is_dir() or (skip is not None and root == skip):
            continue
        for path in [root, *sorted(p for p in root.iterdir() if p.is_dir())]:
            if path in seen:
                continue
            seen.add(path)
            info = describe_case(path)
            if info is not None:
                out.append(info)
    return out


def safe_extract_zip(data: bytes, dest: Path) -> None:
    """Extract an uploaded zip with gtopt_shared's bounded, path-safe helpers."""
    try:
        zf = zipfile.ZipFile(io.BytesIO(data))
    except zipfile.BadZipFile as exc:
        raise CaseError(f"not a zip file: {exc}") from exc
    with zf:
        for m in zf.infolist():
            mode = (m.external_attr >> 16) & 0o170000
            if mode == 0o120000:
                raise CaseError(f"symbolic link in zip: {m.filename}")
        try:
            check_zip(zf, max_bytes=MAX_ZIP_BYTES, max_members=MAX_ZIP_MEMBERS)
            extractall_zip(zf, dest)
        except ArchiveLimitError as exc:
            raise CaseError(str(exc)) from exc


def upload_name(name: str) -> str:
    """One safe path component of an uploaded file name."""
    try:
        base = str(safe_member_name(name.replace("\\", "/")))
    except ArchiveLimitError as exc:
        raise CaseError(str(exc)) from exc
    if base.startswith("."):
        raise CaseError(f"bad file name {name!r}")
    return base


def find_case_dir(root: Path) -> Path:
    """The (only) directory below ``root`` that holds a case."""
    found = [p for p in [root, *sorted(root.rglob("*"))] if describe_case(p)]
    if not found:
        raise CaseError("no network *.json with a *.dyn.json side-car found")
    return found[0]


class WorkspaceStore:
    """Workspaces below ``<workdir>/workspaces``."""

    def __init__(
        self,
        workdir: Path,
        libraries: tuple[Path, ...] = (),
        roots: tuple[Path, ...] | None = None,
    ) -> None:
        self.base = workdir / "workspaces"
        self.base.mkdir(parents=True, exist_ok=True)
        #: default plant-type libraries offered to every case
        self.libraries = libraries
        #: layer files must lie below these (None: anywhere)
        self.roots = roots

    def path(self, ws_id: str) -> Path:
        """Directory of the workspace ``ws_id`` (must exist)."""
        if not _ID.match(ws_id):
            raise CaseError(f"bad workspace id {ws_id!r}")
        path = self.base / ws_id
        if not (path / META_FILE).is_file():
            raise CaseError(f"no workspace {ws_id}")
        return path

    def open_case(  # pylint: disable=too-many-locals
        self, case_dir: Path, network: str | None = None, dynamic: str | None = None
    ) -> WorkspaceMeta:
        """Copy a case (one network + one side-car) into a new workspace."""
        info = describe_case(case_dir)
        if info is None:
            raise CaseError(f"{case_dir} is not a case directory")
        dynamic = dynamic or info.dynamics[0]
        if dynamic not in info.dynamics:
            raise CaseError("unknown network or dynamic file")
        if network is None:
            # A dyn.json v2 names its network file.
            named = read_json(case_dir / dynamic).get("network")
            network = (
                named if named in info.networks else _network_by_name(info, dynamic)
            )
        if network not in info.networks or dynamic not in info.dynamics:
            raise CaseError("unknown network or dynamic file")
        dyn_data = read_json(case_dir / dynamic)
        layers = self._case_layers(case_dir, network, dynamic, dyn_data)
        ws_id = uuid.uuid4().hex[:12]
        path = self.base / ws_id
        path.mkdir(parents=True)
        (path / "runs").mkdir()
        (path / LAYERS_DIR).mkdir()
        ref_src = case_dir / "reference"
        if ref_src.is_dir():
            shutil.copytree(ref_src, path / "reference")
        copy_sequences(
            [case_dir / n for n in _sequences_of(info, dynamic)], path / SEQUENCE_DIR
        )
        ops_src = case_dir / "operating_points"
        if ops_src.is_dir():
            # operating points written by gtopt for this case (§4.5)
            shutil.copytree(ops_src, path / "ops")
        stored = []
        for i, (layer, origin, data) in enumerate(layers):
            name = f"{i:02d}-{Path(layer.name).name}"
            write_text_atomic(path / LAYERS_DIR / name, dumps(data))
            stored.append(StoredLayer(layer=layer, stored=name, origin=str(origin)))
        write_text_atomic(
            path / LAYERS_FILE, dumps({"layers": [s.model_dump() for s in stored]})
        )
        self._write_effective(
            path,
            merge([(s.layer, d) for s, (_, _, d) in zip(stored, layers, strict=True)]),
        )
        planning = dyn_data.get("planning")
        names = [dynamic, network] + ([planning] if isinstance(planning, str) else [])
        copy_side_car(case_dir, names, path)
        stem = dynamic.removesuffix(".dyn.json")
        name = info.name if stem == network.removesuffix(".json") else stem
        meta = WorkspaceMeta(
            id=ws_id,
            name=f"{info.name}" if name == info.name else f"{info.name}/{name}",
            source=str(case_dir),
            network_file=network,
            dynamic_file=dynamic,
            created=datetime.now(UTC).isoformat(timespec="seconds"),
        )
        write_text_atomic(path / META_FILE, meta.model_dump_json(indent=2))
        return meta

    def _layer_path(self, case_dir: Path, name: str) -> Path:
        path = (case_dir / name).resolve()
        roots = self.roots if self.roots is not None else ()
        inside = path.is_relative_to(case_dir.resolve()) or is_within(path, roots)
        if not inside or not path.is_file():
            raise CaseError(f"layer {name!r} is missing or outside the allowed roots")
        return path

    def _case_layers(
        self, case_dir: Path, network: str, dynamic: str, dyn_data: JsonDict
    ) -> list[tuple[Layer, Path, JsonDict]]:
        """The case's files in merge order, plus the default libraries."""
        out: list[tuple[Layer, Path, JsonDict]] = []
        named = dyn_data.get("network")
        nets = [network]
        if isinstance(named, list) and named and named[0] == network:
            nets = [str(n) for n in named]
        for n in nets:
            p = self._layer_path(case_dir, n)
            out.append(
                (Layer(name=n, document="network", kind="instance"), p, read_json(p))
            )
        out.append(
            (
                Layer(name=dynamic, document="dynamic", kind="instance"),
                case_dir / dynamic,
                dyn_data,
            )
        )
        for key in ("files", "protection_files"):
            value = dyn_data.get(key)
            for n in value if isinstance(value, list) else []:
                p = self._layer_path(case_dir, str(n))
                data = read_json(p)
                kind = "library" if key == "protection_files" else classify(data)
                out.append((Layer(name=str(n), document="dynamic", kind=kind), p, data))
        have = {p.resolve() for _, p, _ in out}
        for lib in self.libraries:
            if lib.resolve() in have or not lib.is_file():
                continue
            name = os.path.relpath(lib.resolve(), case_dir.resolve())
            out.append(
                (
                    Layer(name=name, document="dynamic", kind="library", implicit=True),
                    lib.resolve(),
                    read_json(lib),
                )
            )
        return out

    def _stored(self, ws_id: str) -> list[StoredLayer] | None:
        path = self.path(ws_id) / LAYERS_FILE
        if not path.is_file():
            return None
        data = read_json(path)
        return [StoredLayer.model_validate(x) for x in data.get("layers", [])]

    def layers(self, ws_id: str) -> list[tuple[StoredLayer, JsonDict]]:
        """The workspace's layers with their current contents.

        A workspace from before layers has two: its two documents."""
        path = self.path(ws_id)
        stored = self._stored(ws_id)
        if stored is None:
            meta = self.meta(ws_id)
            stored = [
                StoredLayer(
                    layer=Layer(
                        name=meta.network_file, document="network", kind="instance"
                    ),
                    stored=f"../{NETWORK_FILE}",
                ),
                StoredLayer(
                    layer=Layer(
                        name=meta.dynamic_file, document="dynamic", kind="instance"
                    ),
                    stored=f"../{DYNAMIC_FILE}",
                ),
            ]
        return [(s, read_json(path / LAYERS_DIR / s.stored)) for s in stored]

    def case(self, ws_id: str) -> Merged:
        """The merged case: effective documents, provenance, problems."""
        return merge([(s.layer, d) for s, d in self.layers(ws_id)])

    @staticmethod
    def _write_effective(path: Path, merged: Merged) -> None:
        write_text_atomic(path / NETWORK_FILE, dumps(merged.network))
        write_text_atomic(path / DYNAMIC_FILE, dumps(merged.dynamic))

    def save_case(  # pylint: disable=too-many-locals
        self,
        ws_id: str,
        network: JsonDict,
        dynamic: JsonDict,
        instances: list[JsonDict] | None = None,
        library_edits: list[LibraryEdit] | None = None,
        protection_edits: list[ProtectionEdit] | None = None,
    ) -> Merged:
        """Route edited effective documents back to the layer files."""
        path = self.path(ws_id)
        current = self.layers(ws_id)
        pairs = [(s.layer, d) for s, d in current]
        old = merge(pairs)
        insts = old.instances if instances is None else instances
        new = split(
            pairs,
            old,
            {"network": network, "dynamic": dynamic},
            insts,
            library_edits or [],
            protection_edits or [],
        )
        # a default library that a plant now uses becomes part of the case
        used = {
            str(old.plant_types[str(i.get("plant_type"))]["library"])
            for i in insts
            if str(i.get("plant_type")) in old.plant_types
        }
        main = next(
            (i for i, (s, _) in enumerate(current) if s.layer.document == "dynamic"),
            None,
        )
        out: list[tuple[StoredLayer, JsonDict]] = []
        for (s, before), (_, after) in zip(current, new, strict=True):
            if s.layer.implicit and s.layer.name in used:
                s = s.model_copy(
                    update={"layer": s.layer.model_copy(update={"implicit": False})}
                )
            out.append((s, after))
            if after != before:
                write_text_atomic(path / LAYERS_DIR / s.stored, dumps(after))
        if main is not None:
            s, data = out[main]
            files = (
                [str(x) for x in data.get("files", [])]
                if isinstance(data.get("files"), list)
                else []
            )
            libs = [
                x.layer.name
                for x, _ in out
                if x.layer.kind == "library" and not x.layer.implicit
            ]
            wanted = files + [n for n in libs if n not in files and n != s.layer.name]
            wanted = [n for n in wanted if n not in data.get("protection_files", [])]
            if wanted != files:
                data = {**data, "files": wanted}
                out[main] = (s, data)
                write_text_atomic(path / LAYERS_DIR / s.stored, dumps(data))
        if self._stored(ws_id) is not None:
            write_text_atomic(
                path / LAYERS_FILE, dumps({"layers": [s.model_dump() for s, _ in out]})
            )
        merged = merge([(s.layer, d) for s, d in out])
        self._write_effective(path, merged)
        return merged

    def open_upload(self, files: dict[str, bytes]) -> WorkspaceMeta:
        """A workspace from uploaded files: a zip, or a network + side-car."""
        with tempfile.TemporaryDirectory(dir=self.base) as tmp:
            root = Path(tmp)
            for name, data in files.items():
                base = upload_name(name)
                if base.endswith(".zip"):
                    safe_extract_zip(data, root / base.removesuffix(".zip"))
                else:
                    (root / base).write_bytes(data)
            return self.open_case(find_case_dir(root))

    def meta(self, ws_id: str) -> WorkspaceMeta:
        """The metadata of a workspace."""
        text = (self.path(ws_id) / META_FILE).read_text(encoding="utf-8")
        return WorkspaceMeta.model_validate_json(text)

    def list_all(self) -> list[WorkspaceMeta]:
        """Every workspace, newest first."""
        out = []
        for p in self.base.iterdir():
            if (p / META_FILE).is_file():
                out.append(self.meta(p.name))
        return sorted(out, key=lambda m: m.created, reverse=True)

    def read(self, ws_id: str, which: str) -> JsonDict:
        """``network`` | ``dynamic`` document of a workspace."""
        return read_json(self.path(ws_id) / _doc_file(which))

    def write(self, ws_id: str, which: str, data: JsonDict) -> None:
        """Replace an effective document; its elements go back to their files."""
        _doc_file(which)
        other = "dynamic" if which == "network" else "network"
        docs = {which: data, other: self.read(ws_id, other)}
        self.save_case(ws_id, docs["network"], docs["dynamic"])

    def layout(self, ws_id: str) -> dict[str, Any] | None:
        """Saved schematic positions, if any."""
        path = self.path(ws_id) / LAYOUT_FILE
        return read_json(path) if path.is_file() else None

    def write_layout(self, ws_id: str, layout: dict[str, Any]) -> None:
        """Save schematic positions."""
        write_text_atomic(self.path(ws_id) / LAYOUT_FILE, dumps(layout))

    def diagram_path(self, ws_id: str) -> Path | None:
        """The workspace's operator diagram side-car, if it has one."""
        path = self.path(ws_id) / DIAGRAM_FILE
        return path if path.is_file() else None

    def references(self, ws_id: str) -> list[str]:
        """Reference CSV files of the workspace (relative paths)."""
        ref = self.path(ws_id) / "reference"
        if not ref.is_dir():
            return []
        return sorted(p.name for p in ref.glob("*.csv"))

    def sequences(self, ws_id: str) -> list[Path]:
        """Sequence data files of the workspace (the engine's ``--sc``)."""
        return sequence_files(self.path(ws_id))

    def add_reference(self, ws_id: str, name: str, data: bytes) -> str:
        """Store an uploaded reference CSV."""
        base = upload_name(name)
        if not base.endswith(".csv"):
            raise CaseError("reference must be a .csv file")
        ref = self.path(ws_id) / "reference"
        ref.mkdir(exist_ok=True)
        (ref / base).write_bytes(data)
        return base

    def reference_path(self, ws_id: str, name: str) -> Path:
        """Path of a reference CSV of the workspace."""
        if name not in self.references(ws_id):
            raise CaseError(f"no reference {name!r}")
        return self.path(ws_id) / "reference" / name

    def _case_files(
        self, ws_id: str, outside: Any
    ) -> list[tuple[StoredLayer, str, JsonDict]]:
        """Layers to write as a case: (layer, file name, contents).

        Implicit libraries are left out; a network of another case becomes
        a file of this one (never written back there); any other layer
        outside the case directory is named by ``outside(stored layer)``
        and the side-car's ``files`` list follows the new names."""
        meta = self.meta(ws_id)
        out: list[tuple[StoredLayer, str, JsonDict]] = []
        renamed: dict[str, str] = {}
        for s, data in self.layers(ws_id):
            if s.layer.implicit:
                continue
            name = s.layer.name
            if name.startswith(("/", "..")):
                new = Path(name).name if s.layer.document == "network" else outside(s)
                renamed[name] = new
                name = new
            out.append((s, name, data))
        for k, (s, name, data) in enumerate(out):
            if s.layer.name == meta.dynamic_file:
                for key in ("files", "protection_files"):
                    if isinstance(data.get(key), list):
                        data = {
                            **data,
                            key: [renamed.get(str(n), n) for n in data[key]],
                        }
                out[k] = (s, name, data)
        return out

    def export_zip(self, ws_id: str) -> bytes:
        """The case (every layer with its name; outside libraries under ``lib/``)."""
        meta = self.meta(ws_id)
        path = self.path(ws_id)
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as zf:
            for _, name, data in self._case_files(
                ws_id, lambda s: f"lib/{Path(s.layer.name).name}"
            ):
                zf.writestr(name, dumps(data))
            for seq in self.sequences(ws_id):
                zf.write(seq, seq.name)
            for ref in self.references(ws_id):
                zf.write(path / "reference" / ref, f"reference/{ref}")
            if (path / DIAGRAM_FILE).is_file():
                stem = meta.dynamic_file.removesuffix(".dyn.json")
                zf.write(path / DIAGRAM_FILE, f"{stem}.diagram.json")
        return buf.getvalue()

    def save_as(
        self, ws_id: str, dest: Path, roots: tuple[Path, ...], overwrite: bool
    ) -> list[str]:
        """Write the case files into ``dest`` (below an allowed root).

        Libraries outside the case stay where they are (the side-car names
        them relative to ``dest``); an edited one is written back there."""
        if not is_within(dest, roots):
            raise CaseError(f"{dest} is outside the allowed roots")
        dest.mkdir(parents=True, exist_ok=True)

        def outside(s: StoredLayer) -> str:
            origin = Path(s.origin or s.layer.name)
            return os.path.relpath(origin.resolve(), dest.resolve())

        files = self._case_files(ws_id, outside)
        sequences = self.sequences(ws_id)
        for seq in sequences:
            if (dest / seq.name).exists() and not overwrite:
                raise CaseError(f"{dest / seq.name} exists (overwrite not requested)")
        targets = [(dest / name).resolve() for _, name, _ in files]
        for (s, _, data), target in zip(files, targets, strict=True):
            external = not target.is_relative_to(dest.resolve())
            if external:
                if target.is_file() and read_json(target) == data:
                    continue
                if not is_within(target, roots):
                    raise CaseError(f"library {target} is outside the allowed roots")
            elif target.exists() and not overwrite:
                raise CaseError(f"{target} exists (overwrite not requested)")
            del s
        written = []
        for (_, _, data), target in zip(files, targets, strict=True):
            outside_dest = not target.is_relative_to(dest.resolve())
            if outside_dest and target.is_file() and read_json(target) == data:
                continue
            target.parent.mkdir(parents=True, exist_ok=True)
            write_text_atomic(target, dumps(data))
            written.append(str(target))
        copy_sequences(sequences, dest)
        return written + [str(dest / seq.name) for seq in sequences]

    def delete(self, ws_id: str) -> None:
        """Remove a workspace and its runs."""
        shutil.rmtree(self.path(ws_id))


def _network_by_name(info: CaseInfo, dynamic: str) -> str:
    """The network with the side-car's name, else the first one.

    ``nordic_b.gov.dyn.json`` goes with ``nordic_b.net.json``.
    """
    stem = dynamic.removesuffix(".dyn.json")
    own = {
        n.removesuffix(".json").removesuffix(".net"): n for n in reversed(info.networks)
    }
    while stem:
        if stem in own:
            return own[stem]
        stem = stem.rpartition(".")[0]
    return info.networks[0]


def _sequences_of(info: CaseInfo, dynamic: str) -> list[str]:
    """The side-car's own sequence file (same stem), else all of the case."""
    own = dynamic.removesuffix(".dyn.json") + SEQUENCE_SUFFIX
    return [own] if own in info.sequences else info.sequences


def sequence_files(path: Path) -> list[Path]:
    """Sequence data files kept in a workspace or run directory."""
    return sorted((path / SEQUENCE_DIR).glob(f"*{SEQUENCE_SUFFIX}"))


def copy_sequences(files: list[Path], dest: Path) -> None:
    """Copy sequence data files into ``dest`` (made only when there are any)."""
    if files:
        dest.mkdir(parents=True, exist_ok=True)
    for f in files:
        write_text_atomic(dest / f.name, f.read_text(encoding="utf-8"))


def _doc_file(which: str) -> str:
    if which == "network":
        return NETWORK_FILE
    if which == "dynamic":
        return DYNAMIC_FILE
    raise CaseError(f"unknown document {which!r}")


def read_json(path: Path) -> JsonDict:
    """A JSON object file (CaseError when unreadable or not an object)."""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise CaseError(f"{path.name}: {exc}") from exc
    if not isinstance(data, dict):
        raise CaseError(f"{path.name}: not a JSON object")
    return data
