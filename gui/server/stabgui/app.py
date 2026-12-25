# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""FastAPI application of the gtopt-dynamics GUI."""

from __future__ import annotations

from pathlib import Path
from typing import Annotated, Any, Literal

from fastapi import APIRouter, Body, FastAPI, File, HTTPException, Query, UploadFile
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from gtopt_shared import gui_security as gsec
from pydantic import BaseModel, Field

from . import __version__
from .case_files import LibraryEdit
from .checks import (
    EngineInputChecker,
    InputChecker,
    InputReport,
    OutputChecker,
    SchemaInputChecker,
    ScreeningOutputChecker,
)
from .coherence import coherence
from .config import Settings, is_within
from .diagram import DiagramError, diagram_index, diagram_page
from .fingerprint import GTOPT_ALGO, Fingerprinter
from .layout import bus_positions
from .oppoints import PointError, PointStore, apply_point
from .protections import ProtectionEdit, read_protection_results
from .results import (
    CompareRequest,
    SeriesRef,
    catalog,
    compare,
    export,
    load_trajectory,
    operating_point,
    read_reference,
    select,
    to_arrow_ipc,
    transform,
)
from .runs import (
    RunAction,
    RunManager,
    RunOptions,
    read_log,
    read_phases,
    read_status,
    status_progress,
)
from .schema import JsonDict, SchemaRegistry, json_schema, load_registry
from .security import GuardMiddleware
from .verdicts import run_health
from .workspace import (
    DYNAMIC_FILE,
    NETWORK_FILE,
    CaseError,
    WorkspaceStore,
    list_cases,
    read_json,
    upload_name,
)

ARROW_MIME = "application/vnd.apache.arrow.stream"


class OpenCase(BaseModel):
    """Open a case directory below an allowed root."""

    path: str
    network: str | None = None
    dynamic: str | None = None


class SaveAs(BaseModel):
    """Write the workspace documents into a directory."""

    path: str
    overwrite: bool = False


class Documents(BaseModel):
    """Both documents, for validation without saving."""

    network: JsonDict
    dynamic: JsonDict


class CaseEdit(BaseModel):
    """Edited effective documents, plant instances and asked library edits."""

    network: JsonDict
    dynamic: JsonDict
    instances: list[JsonDict] | None = None
    library_edits: list[LibraryEdit] = Field(default_factory=list)
    protection_edits: list[ProtectionEdit] = Field(default_factory=list)


class ImportPoints(BaseModel):
    """Operating points of a gtopt output directory or file (allowed roots)."""

    path: str


class SignalRequest(BaseModel):
    """Stop (SIGTERM), checkpoint (SIGUSR1) or kill (SIGKILL, confirmed)."""

    action: RunAction
    confirm: bool = False


class State:
    """Everything the routes share."""

    def __init__(
        self,
        settings: Settings,
        registry: SchemaRegistry,
        input_checker: InputChecker | None = None,
        output_checker: OutputChecker | None = None,
    ) -> None:
        self.settings = settings
        self.registry = registry
        self.store = WorkspaceStore(
            settings.workdir, settings.libraries, settings.roots
        )
        self.runs = RunManager(settings.engine, settings.nice)
        self.input_checker = input_checker or SchemaInputChecker(registry)
        #: the engine's own verdict (gtopt_dyn --check), when it has one
        self.fingerprints = Fingerprinter(settings.engine)
        self.engine_checker = (
            EngineInputChecker(settings.engine) if settings.engine else None
        )
        self.output_checker = output_checker or ScreeningOutputChecker(registry)
        self.settings_token: str | None = None

    def check(self, ws_id: str, net: JsonDict, dyn: JsonDict) -> InputReport:
        """Input check of the effective documents plus the merge problems."""
        report = self.input_checker.check(net, dyn)
        merged = self.store.case(ws_id)
        issues = merged.issues + report.issues
        checker = report.checker
        if self.engine_checker is not None and self.engine_checker.available:
            # what the engine loads: the files concatenated (conflicts kept)
            eng = self.engine_checker.check(
                merged.raw_network, merged.raw_dynamic, self.store.sequences(ws_id)
            )
            merge_arrays = {i.path for i in merged.issues}
            issues += [
                i
                for i in eng.issues
                # a duplicate the merge already reported, with both file names
                if not (
                    (i.rule or "").startswith("unique.") and (i.element in merge_arrays)
                )
            ]
            checker = f"{checker}+engine"
        return InputReport(checker=checker, issues=issues)

    def case_info(self, ws_id: str) -> JsonDict:
        """Layers, provenance, plant instances and types of a workspace."""
        merged = self.store.case(ws_id)
        return {
            "layers": [s.layer.model_dump() for s, _ in self.store.layers(ws_id)],
            "elements": {k: v.model_dump() for k, v in merged.elements.items()},
            "fields": merged.fields,
            "instances": merged.instances,
            "plant_types": merged.plant_types,
            "issues": [i.model_dump() for i in merged.issues],
            "protection_overrides": merged.protection_overrides,
        }

    def docs(self, ws_id: str) -> tuple[JsonDict, JsonDict]:
        """Network and dynamic documents of a workspace."""
        return self.store.read(ws_id, "network"), self.store.read(ws_id, "dynamic")

    def run_dir(self, ws_id: str, run_id: str) -> Path:
        """Directory of a run of a workspace."""
        return self.runs.run_dir(self.store.path(ws_id), run_id)

    def run_docs(self, ws_id: str, run_id: str) -> tuple[Path, JsonDict, JsonDict]:
        """A run's directory and its frozen input documents."""
        run_dir = self.run_dir(ws_id, run_id)
        net = read_json(run_dir / NETWORK_FILE)
        dyn = read_json(run_dir / DYNAMIC_FILE)
        return run_dir, net, dyn


#: response header of an export of a run NOT COHERENT with its case
COHERENCE_HEADER = "X-GTOpt-Coherence"


def _bad(exc: Exception, status: int = 400) -> HTTPException:
    return HTTPException(status_code=status, detail=str(exc))


def build_router(state: State) -> APIRouter:
    """Every ``/api`` route (one flat route table)."""
    # pylint: disable=too-many-locals,too-many-statements
    api = APIRouter(prefix="/api")
    st = state

    @api.get("/health")
    def health() -> JsonDict:
        return {
            "version": __version__,
            "engine": str(st.settings.engine) if st.settings.engine else None,
            "schema_source": st.registry.source,
            "roots": [str(r) for r in st.settings.roots],
            "trajectory_format": st.runs.out_file.rsplit(".", 1)[-1],
            "can_checkpoint": st.runs.can_checkpoint,
        }

    @api.get("/schema")
    def schema() -> JsonDict:
        return st.registry.model_dump()

    @api.get("/schema/{document}")
    def schema_document(document: Literal["network", "dynamic"]) -> JsonDict:
        return json_schema(st.registry.document(document))

    @api.get("/cases")
    def cases() -> list[JsonDict]:
        skip = st.settings.workdir
        return [c.model_dump() for c in list_cases(st.settings.roots, skip)]

    # ---- workspaces ----------------------------------------------------
    @api.get("/workspaces")
    def workspaces() -> list[JsonDict]:
        return [m.model_dump() for m in st.store.list_all()]

    @api.post("/workspaces")
    def open_case(req: OpenCase) -> JsonDict:
        path = Path(req.path).expanduser()
        if not is_within(path, st.settings.roots):
            raise HTTPException(403, f"{path} is outside the allowed roots")
        try:
            return st.store.open_case(
                path.resolve(), req.network, req.dynamic
            ).model_dump()
        except CaseError as exc:
            raise _bad(exc) from exc

    @api.post("/workspaces/upload")
    async def upload(files: Annotated[list[UploadFile], File()]) -> JsonDict:
        data = {f.filename or "upload": await f.read() for f in files}
        try:
            return st.store.open_upload(data).model_dump()
        except CaseError as exc:
            raise _bad(exc) from exc

    @api.get("/workspaces/{ws_id}")
    def workspace(ws_id: str) -> JsonDict:
        try:
            net, dyn = st.docs(ws_id)
            report = st.check(ws_id, net, dyn)
            return {
                "meta": st.store.meta(ws_id).model_dump(),
                "network": net,
                "dynamic": dyn,
                "case": st.case_info(ws_id),
                "layout": bus_positions(net, st.store.layout(ws_id)),
                "references": st.store.references(ws_id),
                "check": report.summary(),
            }
        except CaseError as exc:
            raise _bad(exc, 404) from exc

    @api.delete("/workspaces/{ws_id}")
    def delete_workspace(ws_id: str) -> JsonDict:
        try:
            st.store.delete(ws_id)
        except CaseError as exc:
            raise _bad(exc, 404) from exc
        return {"deleted": ws_id}

    @api.put("/workspaces/{ws_id}/case")
    def save_case(ws_id: str, edit: CaseEdit) -> JsonDict:
        try:
            st.store.save_case(
                ws_id,
                edit.network,
                edit.dynamic,
                edit.instances,
                edit.library_edits,
                edit.protection_edits,
            )
            net, dyn = st.docs(ws_id)
            return {
                "network": net,
                "dynamic": dyn,
                "case": st.case_info(ws_id),
                "check": st.check(ws_id, net, dyn).summary(),
            }
        except CaseError as exc:
            raise _bad(exc) from exc

    @api.put("/workspaces/{ws_id}/{document}")
    def save_document(
        ws_id: str,
        document: Literal["network", "dynamic"],
        data: Annotated[JsonDict, Body()],
    ) -> JsonDict:
        try:
            st.store.write(ws_id, document, data)
            net, dyn = st.docs(ws_id)
            return st.check(ws_id, net, dyn).summary()
        except CaseError as exc:
            raise _bad(exc) from exc

    @api.post("/validate")
    def validate_documents(docs: Documents) -> JsonDict:
        return st.input_checker.check(docs.network, docs.dynamic).summary()

    @api.put("/workspaces/{ws_id}/layout/positions")
    def save_layout(ws_id: str, layout: Annotated[JsonDict, Body()]) -> JsonDict:
        try:
            st.store.write_layout(ws_id, layout)
            return bus_positions(st.store.read(ws_id, "network"), layout)
        except CaseError as exc:
            raise _bad(exc) from exc

    @api.get("/workspaces/{ws_id}/export.zip")
    def export_zip(ws_id: str) -> Response:
        try:
            data = st.store.export_zip(ws_id)
            name = st.store.meta(ws_id).name.replace("/", "_")
        except CaseError as exc:
            raise _bad(exc, 404) from exc
        return Response(
            data,
            media_type="application/zip",
            headers={"Content-Disposition": f'attachment; filename="{name}.zip"'},
        )

    @api.post("/workspaces/{ws_id}/save-as")
    def save_as(ws_id: str, req: SaveAs) -> JsonDict:
        try:
            written = st.store.save_as(
                ws_id, Path(req.path).expanduser(), st.settings.roots, req.overwrite
            )
        except CaseError as exc:
            raise _bad(exc) from exc
        return {"written": written}

    # ---- operator diagrams (pf2gtopt side-car) ---------------------------
    @api.get("/workspaces/{ws_id}/diagram")
    def diagram(ws_id: str) -> JsonDict:
        try:
            path = st.store.diagram_path(ws_id)
            if path is None:
                raise HTTPException(404, "this case has no operator diagram")
            return diagram_index(path).model_dump()
        except (CaseError, DiagramError) as exc:
            raise _bad(exc, 404) from exc

    @api.get("/workspaces/{ws_id}/diagram/pages/{page_id}")
    def diagram_page_route(ws_id: str, page_id: str) -> JsonDict:
        try:
            path = st.store.diagram_path(ws_id)
            if path is None:
                raise HTTPException(404, "this case has no operator diagram")
            return diagram_page(path, page_id)
        except (CaseError, DiagramError) as exc:
            raise _bad(exc, 404) from exc

    # ---- references -----------------------------------------------------
    @api.get("/workspaces/{ws_id}/references/{name}")
    def reference(ws_id: str, name: str) -> JsonDict:
        try:
            table = read_reference(st.store.reference_path(ws_id, name))
        except CaseError as exc:
            raise _bad(exc, 404) from exc
        return {"name": name, "columns": table.column_names, "rows": table.num_rows}

    @api.post("/workspaces/{ws_id}/references")
    async def add_reference(
        ws_id: str, file: Annotated[UploadFile, File()]
    ) -> JsonDict:
        try:
            name = st.store.add_reference(ws_id, file.filename or "", await file.read())
            table = read_reference(st.store.reference_path(ws_id, name))
        except CaseError as exc:
            raise _bad(exc) from exc
        return {"name": name, "columns": table.column_names, "rows": table.num_rows}

    # ---- runs ------------------------------------------------------------
    @api.post("/workspaces/{ws_id}/runs", response_model=None)
    def start_run(ws_id: str, options: RunOptions) -> JsonDict | JSONResponse:
        try:
            net, dyn = st.docs(ws_id)
            report = st.check(ws_id, net, dyn)
            if not report.ok:
                return JSONResponse(
                    {"detail": "input check failed", "check": report.summary()},
                    status_code=422,
                )
            if options.operating_point is None:
                return st.runs.start(ws_id, st.store.path(ws_id), options).model_dump()
            points = PointStore(st.store.path(ws_id))
            point = points.get(options.operating_point)
            case_fp, why_not = st.fingerprints.case_or_none(net)
            match, point_fp = points.verdict(case_fp, point)
            notes = [f"operating point {options.operating_point}"]
            not_coherent = None
            if match != "match":
                why = (
                    f"differs from the case's ({case_fp})"
                    if match == "mismatch"
                    else f"cannot be verified ({why_not or 'other algorithm'})"
                )
                text = (
                    f"the network fingerprint of the operating point "
                    f"({point_fp or 'none'}) {why}"
                )
                if not options.allow_network_mismatch:
                    return JSONResponse(
                        {"detail": f"refused: {text}", "match": match}, status_code=409
                    )
                notes.append(f"network mismatch allowed: {text}")
                not_coherent = text
            net2, dyn2, more = apply_point(net, dyn, point)
            return st.runs.start(
                ws_id,
                st.store.path(ws_id),
                options,
                (net2, dyn2),
                notes + more,
                not_coherent=not_coherent,
            ).model_dump()
        except PointError as exc:
            raise _bad(exc) from exc
        except CaseError as exc:
            raise _bad(exc) from exc

    # ---- operating points (gtopt --emit-operating-points, §4.5) --------------
    @api.get("/workspaces/{ws_id}/operating-points")
    def operating_points(ws_id: str) -> JsonDict:
        try:
            net, _ = st.docs(ws_id)
            case_fp, why_not = st.fingerprints.case_or_none(net)
            points = PointStore(st.store.path(ws_id)).listing(case_fp)
        except CaseError as exc:
            raise _bad(exc, 404) from exc
        return {
            "case_fingerprint": case_fp,
            "algorithm": GTOPT_ALGO,
            #: why the case's fingerprint is unknown (engine without the flag)
            "unavailable": why_not,
            "points": [p.model_dump() for p in points],
        }

    @api.post("/workspaces/{ws_id}/operating-points/upload")
    async def upload_points(
        ws_id: str, file: Annotated[UploadFile, File()]
    ) -> JsonDict:
        try:
            ps = PointStore(st.store.path(ws_id))
            added = ps.add(
                upload_name(file.filename or "points.json"), await file.read()
            )
        except (CaseError, PointError) as exc:
            raise _bad(exc) from exc
        return {"added": len(added)}

    @api.post("/workspaces/{ws_id}/operating-points/import")
    def import_points(ws_id: str, req: ImportPoints) -> JsonDict:
        path = Path(req.path).expanduser()
        if not is_within(path, st.settings.roots):
            raise HTTPException(403, f"{path} is outside the allowed roots")
        try:
            added = PointStore(st.store.path(ws_id)).import_path(path.resolve())
        except (CaseError, PointError) as exc:
            raise _bad(exc) from exc
        return {"added": added}

    @api.get("/workspaces/{ws_id}/coherence")
    def coherence_checks(ws_id: str, point: str | None = None) -> JsonDict:
        try:
            return coherence(
                PointStore(st.store.path(ws_id)), point or None
            ).model_dump()
        except CaseError as exc:
            raise _bad(exc, 404) from exc
        except PointError as exc:
            raise _bad(exc) from exc

    @api.get("/workspaces/{ws_id}/runs")
    def runs(ws_id: str) -> list[JsonDict]:
        try:
            return [r.model_dump() for r in st.runs.list_runs(st.store.path(ws_id))]
        except CaseError as exc:
            raise _bad(exc, 404) from exc

    @api.get("/workspaces/{ws_id}/runs/{run_id}")
    def run(ws_id: str, run_id: str, log_offset: int = 0) -> JsonDict:
        try:
            run_dir = st.run_dir(ws_id, run_id)
        except CaseError as exc:
            raise _bad(exc, 404) from exc
        info = st.runs.info(run_dir)
        status = read_status(run_dir)
        if status is not None:
            frac = status_progress(status, info.options.t_end)
            if frac is not None:
                info.progress = frac
        text, offset = read_log(run_dir, log_offset)
        secrets = [st.settings_token] if st.settings_token else []
        out = info.model_dump()
        out.update(
            {
                "status": status,
                "log": gsec.redact(text, secrets),
                "log_offset": offset,
                "phases": None
                if info.state in ("queued", "running")
                else read_phases(run_dir),
                # the trajectory is complete only once the run has ended
                "output_check": None
                if info.state in ("queued", "running")
                else _output_check(st, run_dir),
            }
        )
        return out

    @api.get("/workspaces/{ws_id}/runs/{run_id}/protection")
    def run_protection(ws_id: str, run_id: str) -> JsonDict:
        """Events, shed by stage and frequency metrics of the run."""
        try:
            run_dir = st.run_dir(ws_id, run_id)
        except CaseError as exc:
            raise _bad(exc, 404) from exc
        res = read_protection_results(run_dir)
        if res is None:
            raise HTTPException(404, "the run wrote no protection outputs")
        return res.model_dump()

    @api.post("/workspaces/{ws_id}/runs/{run_id}/signal")
    def signal_run(ws_id: str, run_id: str, req: SignalRequest) -> JsonDict:
        if req.action == "kill" and not req.confirm:
            raise HTTPException(400, "kill (SIGKILL) needs confirm=true")
        try:
            run_dir = st.run_dir(ws_id, run_id)
        except CaseError as exc:
            raise _bad(exc, 404) from exc
        try:
            return st.runs.signal(run_dir, req.action).model_dump()
        except CaseError as exc:
            raise _bad(exc, 409) from exc

    @api.delete("/workspaces/{ws_id}/runs/{run_id}")
    def delete_run(ws_id: str, run_id: str) -> JsonDict:
        try:
            st.runs.delete(st.run_dir(ws_id, run_id))
        except CaseError as exc:
            raise _bad(exc, 409) from exc
        return {"deleted": run_id}

    @api.get("/workspaces/{ws_id}/runs/{run_id}/columns")
    def columns(ws_id: str, run_id: str) -> list[JsonDict]:
        try:
            run_dir, net, dyn = st.run_docs(ws_id, run_id)
            traj = load_trajectory(run_dir, net, dyn)
        except CaseError as exc:
            raise _bad(exc, 404) from exc
        cols = catalog(traj.table.column_names, net, dyn, st.registry)
        return [c.model_dump() for c in cols]

    @api.get("/workspaces/{ws_id}/runs/{run_id}/trajectory")
    def trajectory(
        ws_id: str,
        run_id: str,
        columns: Annotated[list[str], Query()],
        max_points: int | None = 5000,
        fmt: Literal["arrow", "csv", "parquet"] = "arrow",
    ) -> Response:
        try:
            run_dir, net, dyn = st.run_docs(ws_id, run_id)
            traj = load_trajectory(run_dir, net, dyn)
            table = select(traj, columns, max_points if fmt == "arrow" else None)
        except CaseError as exc:
            raise _bad(exc) from exc
        if fmt == "arrow":
            return Response(to_arrow_ipc(table), media_type=ARROW_MIME)
        media = "text/csv" if fmt == "csv" else "application/vnd.apache.parquet"
        reason = RunManager.info(run_dir).not_coherent
        name = f"{run_id}.NOT_COHERENT.{fmt}" if reason else f"{run_id}.{fmt}"
        headers = {"Content-Disposition": f'attachment; filename="{name}"'}
        if reason:
            headers[COHERENCE_HEADER] = "NOT COHERENT with case"
        return Response(export(table, fmt, reason), media_type=media, headers=headers)

    @api.get("/workspaces/{ws_id}/runs/{run_id}/health")
    def health_route(ws_id: str, run_id: str) -> JsonDict:
        try:
            run_dir = st.run_dir(ws_id, run_id)
            ws_dir = st.store.path(ws_id)
            saved = (ws_dir / NETWORK_FILE, ws_dir / DYNAMIC_FILE)
            return run_health(run_dir, st.registry, saved).model_dump()
        except CaseError as exc:
            raise _bad(exc, 404) from exc

    @api.get("/workspaces/{ws_id}/runs/{run_id}/operating-point")
    def op_point(ws_id: str, run_id: str) -> JsonDict:
        try:
            run_dir, net, dyn = st.run_docs(ws_id, run_id)
        except CaseError as exc:
            raise _bad(exc, 404) from exc
        return operating_point(run_dir, net, dyn).model_dump()

    @api.post("/workspaces/{ws_id}/compare")
    def compare_series(ws_id: str, req: CompareRequest) -> JsonDict:
        try:
            ta, ya = _series(st, ws_id, req.a)
            tb, yb = _series(st, ws_id, req.b)
            result = compare(ta, ya, tb, yb, req.max_points or 2000)
        except CaseError as exc:
            raise _bad(exc) from exc
        return result.model_dump()

    return api


def _series(st: State, ws_id: str, ref: SeriesRef) -> tuple[Any, Any]:
    if ref.source == "run":
        if not ref.run:
            raise CaseError("run series needs 'run'")
        run_dir, net, dyn = st.run_docs(ws_id, ref.run)
        traj = load_trajectory(run_dir, net, dyn)
        return traj.t, transform(ref, traj.column(ref.column))
    if not ref.file:
        raise CaseError("reference series needs 'file'")
    table = read_reference(st.store.reference_path(ws_id, ref.file))
    if ref.column not in table.column_names:
        raise CaseError(f"no column {ref.column!r} in {ref.file}")
    t = table.column("t").to_numpy().astype(float)
    y = table.column(ref.column).to_numpy().astype(float)
    return t, transform(ref, y)


def _output_check(st: State, run_dir: Path) -> JsonDict | None:
    report = st.output_checker.check(run_dir)
    return report.model_dump() if report is not None else None


def create_app(
    settings: Settings,
    registry: SchemaRegistry | None = None,
    token: str | None = None,
    csrf: bool = True,
) -> FastAPI:
    """The application (API, guards and, when built, the frontend)."""
    registry = registry or load_registry(settings.engine, settings.schema_file)
    state = State(settings, registry)
    state.settings_token = token
    app = FastAPI(title="gtopt-dynamics GUI", version=__version__, docs_url="/api/docs")
    app.state.gui = state
    app.include_router(build_router(state))
    app.add_middleware(
        GuardMiddleware,
        bind_host=settings.host,
        token=token,
        csrf=csrf,
        allowed_hosts=settings.allowed_hosts,
    )
    dist = settings.web_dist
    if (dist / "index.html").is_file():
        app.mount("/assets", StaticFiles(directory=dist / "assets"), name="assets")

        @app.get("/{path:path}", include_in_schema=False)
        def spa(path: str) -> FileResponse:
            target = (dist / path).resolve()
            if path and target.is_file() and target.is_relative_to(dist.resolve()):
                return FileResponse(target)
            return FileResponse(dist / "index.html")

    return app


__all__ = ["create_app"]
