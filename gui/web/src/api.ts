// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Thin client of the FastAPI backend (same origin, CSRF header on all calls). */

import { tableFromIPC, type Table } from "apache-arrow";

import type { CheckReport, Document, DocumentSchema, Element, Issue, JsonValue, Role } from "./schema/types";

const HEADERS = { "X-GTOpt-GUI": "1" };

export class ApiError extends Error {
  constructor(
    readonly status: number,
    message: string,
    readonly body: unknown,
  ) {
    super(message);
  }
}

async function request<T>(method: string, url: string, body?: unknown): Promise<T> {
  const init: RequestInit = { method, headers: { ...HEADERS }, credentials: "same-origin" };
  if (body instanceof FormData) init.body = body;
  else if (body !== undefined) {
    init.body = JSON.stringify(body);
    (init.headers as Record<string, string>)["Content-Type"] = "application/json";
  }
  const res = await fetch(url, init);
  const text = await res.text();
  const data: unknown = text ? JSON.parse(text) : null;
  if (!res.ok) {
    const detail = (data as { detail?: unknown } | null)?.detail;
    throw new ApiError(res.status, typeof detail === "string" ? detail : res.statusText, data);
  }
  return data as T;
}

export interface Health {
  version: string;
  engine: string | null;
  schema_source: string;
  roots: string[];
  trajectory_format: string;
  can_checkpoint: boolean;
}

export interface CaseInfo {
  name: string;
  path: string;
  networks: string[];
  dynamics: string[];
  references: string[];
  readme?: string | null;
}

export interface WorkspaceMeta {
  id: string;
  name: string;
  source: string;
  network_file: string;
  dynamic_file: string;
  created: string;
}

export type Positions = Record<string, [number, number]>;
export interface Layout {
  mode: "schematic" | "geo";
  buses: Positions;
}

/** One file of a multi-file case (docs/gtopt-integration.md §4.1). */
export interface CaseLayer {
  name: string;
  document: "network" | "dynamic";
  kind: "instance" | "library" | "events";
  /** a default library offered by the GUI, not (yet) named by the case */
  implicit: boolean;
}

/** Where an effective element comes from. */
export interface Origin {
  file: string;
  kind: CaseLayer["kind"];
  /** plant instance uid when the element was expanded from a plant type */
  plant: number | null;
  plant_type: string | null;
  library: string | null;
  role: string | null;
  /** field -> "type" | "override" | "derived" (expanded devices) */
  fields: Record<string, string>;
}

export interface PlantTypeDevice {
  role: Role;
  model: string;
  suffix: string;
  values: Element;
}

/** A named plant type of a library (machine + controllers). */
export interface PlantType {
  name: string;
  title?: string;
  description?: string;
  reference?: string;
  pf?: number;
  devices: PlantTypeDevice[];
  /** library file it comes from */
  library: string;
}

/** A plant instance: generator uid -> plant type, with overrides. */
export interface PlantInstance {
  uid: number;
  name?: string;
  generator: number;
  plant_type: string;
  overrides?: Record<string, JsonValue>;
  /** instance file it comes from (absent for new ones) */
  file?: string;
}

export interface LibraryEdit {
  plant_type: string;
  role: string;
  field: string;
  value: JsonValue;
}

/** Change a protection record in its library file (asked first). */
export interface ProtectionEdit {
  array: string;
  record: number;
  field: string;
  value: JsonValue;
}

/** An instance-file change of one library protection setting. */
export interface ProtectionOverride {
  uid?: number;
  array: string;
  record: number;
  field: string;
  value: number;
  reason?: string | null;
}

/** One row of the engine's events.csv (switching and protection log). */
export interface ProtectionEvent {
  t_s: number;
  device: string;
  stage: number;
  action: string;
  target: string;
  amount_mw: number;
  detail: string | null;
}

export interface StageShed {
  stage: number;
  shed_mw: number;
  t_first_s: number;
  t_last_s: number;
  operations: number;
}

/** One row of frequency_metrics.csv: a meter ("<m>.f") or machine speed. */
export interface FrequencyMetric {
  signal: string;
  f0_hz: number;
  nadir_hz: number;
  t_nadir_s: number;
  zenith_hz: number;
  t_zenith_s: number;
  rocof_hz_s: number;
  t_rocof_s: number;
  f_qss_hz: number;
  [threshold: string]: number | string;
}

export interface ProtectionResults {
  events: ProtectionEvent[];
  shed_by_stage: StageShed[];
  frequency_metrics: FrequencyMetric[];
}

export interface CaseLayers {
  layers: CaseLayer[];
  /** "<document>:<array key>/<uid>" -> origin */
  elements: Record<string, Origin>;
  /** "<document>:<member>.<field>" -> file */
  fields: Record<string, string>;
  instances: PlantInstance[];
  plant_types: Record<string, PlantType>;
  issues: Issue[];
  protection_overrides?: ProtectionOverride[];
}

export interface Workspace {
  meta: WorkspaceMeta;
  network: Document;
  dynamic: Document;
  case: CaseLayers;
  layout: Layout;
  references: string[];
  check: CheckReport;
}

export interface RunOptions {
  solver: "bdf" | "trap" | "cheb";
  t_end: number;
  dt?: number | null;
  rtol?: number | null;
  atol?: number | null;
  h?: number | null;
  h_max?: number | null;
  degree?: number | null;
  window?: number | null;
  lu: string;
  label?: string | null;
  /** operating point of the workspace to start from (gtopt, §4.5) */
  operating_point?: string | null;
  /** run although its network fingerprint differs (recorded in the run) */
  allow_network_mismatch?: boolean;
}

export type FingerprintMatch = "match" | "mismatch" | "unknown";

/** A listed operating point (gtopt --emit-operating-points). */
export interface OpPointInfo {
  id: string;
  source: string;
  scenario: number | null;
  stage: number | null;
  block: number | null;
  fingerprint: string;
  match: FingerprintMatch;
  /** the case's fingerprint (the engine's; empty when unknown) */
  case_fingerprint: string;
  generators: number;
  demands: number;
  out_of_service: number;
}

export type CoherenceStatus = "good" | "warning" | "critical" | "not_available";

/** One coherence check V1..V7 (docs/gtopt-integration.md §4.3). */
export interface CoherenceRow {
  id: string;
  title: string;
  what: string;
  status: CoherenceStatus;
  /** "gtopt" (its report) or "" (nothing yet) */
  source: string;
  summary: string;
  issues: Issue[];
}

export interface Coherence {
  point: string | null;
  report: string | null;
  rows: CoherenceRow[];
}

export interface OpPointList {
  /** the engine's (gtopt_stab --fingerprint); null when it cannot give one */
  case_fingerprint: string | null;
  algorithm: string;
  /** why the case's fingerprint is unknown (null: known) */
  unavailable?: string | null;
  points: OpPointInfo[];
}

export type RunState = "queued" | "running" | "finished" | "failed" | "stopped" | "killed";

export interface RunInfo {
  id: string;
  workspace: string;
  options: RunOptions;
  state: RunState;
  created: string;
  started?: string | null;
  finished?: string | null;
  progress: number;
  returncode?: number | null;
  error?: string | null;
  command: string[];
  /** what preparing the inputs did (operating point, allowed mismatch) */
  notes?: string[];
  /** why the run is NOT COHERENT with its case (mismatch run anyway) */
  not_coherent?: string | null;
}

export interface RunDetail extends RunInfo {
  status: Record<string, unknown> | null;
  log: string;
  log_offset: number;
  output_check: OutputCheck | null;
  /** engine wall time per phase [s] (`--report` phases; newer engines) */
  phases?: { load_s?: number; build_s?: number; integrate_s?: number; write_s?: number } | null;
}

export type VerdictStatus = "good" | "warning" | "serious" | "critical" | "info";

/** One screening (or engine) indicator of a finished run. */
export interface Verdict {
  id: string;
  label: string;
  value?: number | null;
  unit?: string;
  status: VerdictStatus;
  detail?: string;
  element?: string | null;
  t?: number | null;
}

export interface HealthCheck {
  status: VerdictStatus;
  detail: string;
  value?: number | null;
}

/** Per-element health of one run (`/runs/{id}/health`). */
export interface RunHealth {
  run: string;
  has_events: boolean;
  /** the run's inputs are the workspace's saved documents */
  current: boolean;
  machines: Record<string, { init: HealthCheck; response: HealthCheck }>;
  buses: Record<string, HealthCheck>;
  /** why the run is NOT COHERENT with its case (mismatch run anyway) */
  not_coherent?: string | null;
}

export interface OutputCheck {
  checker: string;
  verdicts?: Verdict[];
  issues?: CheckReport["issues"];
}

export interface Column {
  name: string;
  element: string;
  variable: string;
  kind: string;
  unit?: string | null;
  derived: boolean;
}

export interface SeriesRef {
  source: "run" | "reference";
  run?: string;
  file?: string;
  column: string;
  scale?: number;
  offset?: number;
  unwrap?: boolean;
}

export interface CompareResult {
  t: number[];
  a: number[];
  b: number[];
  error: number[];
  max_abs: number;
  rms: number;
  mean_abs: number;
  t_at_max: number;
  samples: number;
}

export type Row = Record<string, string | number | null>;

export interface OperatingPoint {
  report: Record<string, unknown> | null;
  buses: Row[];
  generators: Row[];
  demands: Row[];
  lines: Row[];
}

export interface DiagramElement {
  class: string;
  array?: string;
  uid?: number;
  name?: string;
  uids?: number[];
}

export interface DiagramSymbol {
  id: string;
  symbol: string;
  x: number;
  y: number;
  rot: number;
  w: number;
  h: number;
  visible?: boolean;
  element: DiagramElement | null;
}

export interface DiagramConnector {
  id: string;
  points: [number, number][];
  from: string | null;
  to: string | null;
  element: DiagramElement | null;
}

export interface DiagramPage {
  id: string;
  name: string;
  kind: string;
  extent?: [number, number, number, number] | null;
  symbols: DiagramSymbol[];
  connectors: DiagramConnector[];
}

export interface PageInfo {
  id: string;
  name: string;
  kind: string;
  substation?: string | null;
  symbols: number;
  elements: string[];
}

export interface GeoSubstation {
  name: string;
  lat: number;
  lon: number;
  buses: number[];
}

export interface DiagramIndex {
  pages: PageInfo[];
  geo?: { substations?: GeoSubstation[] } | null;
  coverage?: Record<string, unknown> | null;
}

const ws = (id: string) => `/api/workspaces/${encodeURIComponent(id)}`;

export const api = {
  health: () => request<Health>("GET", "/api/health"),
  schema: (doc: "network" | "dynamic") => request<DocumentSchema>("GET", `/api/schema/${doc}`),
  cases: () => request<CaseInfo[]>("GET", "/api/cases"),
  workspaces: () => request<WorkspaceMeta[]>("GET", "/api/workspaces"),
  openCase: (path: string) => request<WorkspaceMeta>("POST", "/api/workspaces", { path }),
  upload: (files: File[]) => {
    const form = new FormData();
    for (const f of files) form.append("files", f, f.name);
    return request<WorkspaceMeta>("POST", "/api/workspaces/upload", form);
  },
  workspace: (id: string) => request<Workspace>("GET", ws(id)),
  deleteWorkspace: (id: string) => request<unknown>("DELETE", ws(id)),
  save: (id: string, doc: "network" | "dynamic", data: Document) =>
    request<CheckReport>("PUT", `${ws(id)}/${doc}`, data),
  saveCase: (
    id: string,
    body: {
      network: Document;
      dynamic: Document;
      instances: PlantInstance[];
      library_edits: LibraryEdit[];
      protection_edits?: ProtectionEdit[];
    },
  ) =>
    request<{ network: Document; dynamic: Document; case: CaseLayers; check: CheckReport }>(
      "PUT",
      `${ws(id)}/case`,
      body,
    ),
  validate: (network: Document, dynamic: Document) =>
    request<CheckReport>("POST", "/api/validate", { network, dynamic }),
  saveLayout: (id: string, layout: Record<string, unknown>) =>
    request<Layout>("PUT", `${ws(id)}/layout/positions`, layout),
  exportUrl: (id: string) => `${ws(id)}/export.zip`,
  saveAs: (id: string, path: string, overwrite = false) =>
    request<{ written: string[] }>("POST", `${ws(id)}/save-as`, { path, overwrite }),
  reference: (id: string, name: string) =>
    request<{ name: string; columns: string[]; rows: number }>(
      "GET",
      `${ws(id)}/references/${encodeURIComponent(name)}`,
    ),
  addReference: (id: string, file: File) => {
    const form = new FormData();
    form.append("file", file, file.name);
    return request<{ name: string; columns: string[] }>("POST", `${ws(id)}/references`, form);
  },
  startRun: (id: string, options: RunOptions) => request<RunInfo>("POST", `${ws(id)}/runs`, options),
  runs: (id: string) => request<RunInfo[]>("GET", `${ws(id)}/runs`),
  run: (id: string, run: string, logOffset = 0) =>
    request<RunDetail>("GET", `${ws(id)}/runs/${run}?log_offset=${logOffset}`),
  signal: (id: string, run: string, action: "stop" | "checkpoint" | "kill", confirm = false) =>
    request<RunInfo>("POST", `${ws(id)}/runs/${run}/signal`, { action, confirm }),
  deleteRun: (id: string, run: string) => request<unknown>("DELETE", `${ws(id)}/runs/${run}`),
  columns: (id: string, run: string) => request<Column[]>("GET", `${ws(id)}/runs/${run}/columns`),
  trajectoryUrl: (id: string, run: string, columns: string[], fmt: "arrow" | "csv" | "parquet", maxPoints = 5000) => {
    const q = new URLSearchParams();
    for (const c of columns) q.append("columns", c);
    q.set("fmt", fmt);
    q.set("max_points", String(maxPoints));
    return `${ws(id)}/runs/${run}/trajectory?${q.toString()}`;
  },
  trajectory: async (id: string, run: string, columns: string[], maxPoints = 5000): Promise<Table> => {
    const res = await fetch(api.trajectoryUrl(id, run, columns, "arrow", maxPoints), {
      headers: HEADERS,
      credentials: "same-origin",
    });
    if (!res.ok) throw new ApiError(res.status, res.statusText, null);
    return tableFromIPC(new Uint8Array(await res.arrayBuffer()));
  },
  diagram: (id: string) => request<DiagramIndex>("GET", `${ws(id)}/diagram`),
  diagramPage: (id: string, page: string) =>
    request<DiagramPage>("GET", `${ws(id)}/diagram/pages/${encodeURIComponent(page)}`),
  coherence: (id: string, point?: string | null) =>
    request<Coherence>("GET", `${ws(id)}/coherence${point ? `?point=${encodeURIComponent(point)}` : ""}`),
  operatingPoints: (id: string) => request<OpPointList>("GET", `${ws(id)}/operating-points`),
  uploadPoints: (id: string, file: File) => {
    const form = new FormData();
    form.append("file", file, file.name);
    return request<{ added: number }>("POST", `${ws(id)}/operating-points/upload`, form);
  },
  importPoints: (id: string, path: string) =>
    request<{ added: number }>("POST", `${ws(id)}/operating-points/import`, { path }),
  protection: (id: string, run: string) =>
    request<ProtectionResults>("GET", `${ws(id)}/runs/${run}/protection`),
  runHealth: (id: string, run: string) => request<RunHealth>("GET", `${ws(id)}/runs/${run}/health`),
  operatingPoint: (id: string, run: string) =>
    request<OperatingPoint>("GET", `${ws(id)}/runs/${run}/operating-point`),
  compare: (id: string, a: SeriesRef, b: SeriesRef, maxPoints = 2000) =>
    request<CompareResult>("POST", `${ws(id)}/compare`, { a, b, max_points: maxPoints }),
};
