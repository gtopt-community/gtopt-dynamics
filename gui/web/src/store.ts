// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Application state: the two documents (with undo), selection, focus, checks. */

import { temporal } from "zundo";
import { create } from "zustand";

import {
  api,
  type CaseLayers,
  type DiagramIndex,
  type Health,
  type Layout,
  type LibraryEdit,
  type PlantInstance,
  type ProtectionEdit,
  type RunHealth,
  type RunOptions,
  type WorkspaceMeta,
} from "./api";
import { type DocName, type ElementRef, items, refId } from "./model/case";
import { originOf, propagateTypeEdit } from "./model/layers";
import { isProtectionKey } from "./model/protections";
import { newElement, withValue } from "./schema/form";
import { assignSlots } from "./viz/palette";
import type { CheckReport, Document, DocumentSchema, Element, JsonValue, ModelSchema } from "./schema/types";

export type FocusKind = "plant" | "blocks" | "neighbourhood" | "diagram" | "map" | "events" | "protections" | "table";

export interface Focus {
  kind: FocusKind;
  /** plant: generator ref id; neighbourhood: element ref id; diagram: page id; table: array key */
  target: string | null;
  k: number;
}

export type Dock = "problems" | "run" | "plots" | "compare" | "oppoint" | "coherence" | "changes";

interface Docs {
  network: Document;
  dynamic: Document;
}

/** What one undo step restores: the documents, plant instances, asked type edits. */
interface Edits extends Docs {
  instances: PlantInstance[];
  libraryEdits: LibraryEdit[];
}

export interface AppState extends Docs {
  health: Health | null;
  schemas: Record<DocName, DocumentSchema> | null;
  meta: WorkspaceMeta | null;
  saved: Edits | null;
  /** files of the case, provenance, plant types (multi-file cases) */
  caseInfo: CaseLayers | null;
  instances: PlantInstance[];
  libraryEdits: LibraryEdit[];
  /** asked edits of library protection records (else: instance overrides) */
  protectionEdits: ProtectionEdit[];
  /** element ids whose edits change their plant type / library (asked first) */
  libraryUnlocked: string[];
  layout: Layout | null;
  /** operator diagram index (pf2gtopt side-car), null when the case has none */
  diagram: DiagramIndex | null;
  references: string[];
  check: CheckReport | null;
  selected: string | null;
  focus: Focus;
  dock: Dock;
  paletteOpen: boolean;
  busy: string | null;
  error: string | null;
  plotColumns: string[];
  plotSlots: Map<string, number>;
  activeRun: string | null;
  /** per-element health of the latest finished run */
  runHealth: RunHealth | null;
  /** options of the Run panel (null = its defaults) */
  runOptions: RunOptions | null;
  scrubT: number | null;

  init(): Promise<void>;
  open(id: string): Promise<void>;
  close(): void;
  select(id: string | null): void;
  setFocus(f: Partial<Focus>): void;
  setDock(d: Dock): void;
  setPalette(open: boolean): void;
  setField(ref: ElementRef, name: string, value: JsonValue | undefined): void;
  /** after the user agreed: edits of this element change its library */
  unlockLibrary(id: string): void;
  /** replace the dynamic document and the plant instances (one undo step) */
  setPlants(dynamic: Document, instances: PlantInstance[]): void;
  setElement(ref: ElementRef, element: Element): void;
  /** replace a whole document (one undo step) */
  replaceDocument(doc: DocName, document: Document): void;
  addElement(doc: DocName, model: ModelSchema, overrides?: Element): ElementRef;
  removeElement(ref: ElementRef): void;
  validate(): Promise<void>;
  save(): Promise<void>;
  revert(): void;
  setError(msg: string | null): void;
  setPlotColumns(cols: string[]): void;
  togglePlotColumn(col: string): void;
  /** Health of `run`, else of the newest finished run. */
  loadHealth(run?: string): Promise<void>;
  setRunOptions(o: RunOptions): void;
  setActiveRun(id: string | null): void;
  setScrub(t: number | null): void;
}

const EMPTY: Docs = { network: {}, dynamic: {} };

function replaceAt(doc: Document, key: string, index: number, element: Element | null): Document {
  const list = [...items(doc, key)];
  if (element === null) list.splice(index, 1);
  else list[index] = element;
  return { ...doc, [key]: list };
}

/** Changes closer than this merge into one undo step. */
export const UNDO_GROUP_MS = 800;

let validateTimer: ReturnType<typeof setTimeout> | undefined;

export const RUN_DEFAULTS: RunOptions = { solver: "bdf", t_end: 10, lu: "builtin", rtol: null, atol: null, h_max: null };

/** A horizon that lets a disturbance at `t` settle (10 s after it, at least 10 s). */
export const settleHorizon = (t: number) => Math.max(10, Math.ceil(t + 10));

export const useApp = create<AppState>()(
  temporal(
    (set, get) => ({
      ...EMPTY,
      health: null,
      schemas: null,
      meta: null,
      saved: null,
      layout: null,
      diagram: null,
      references: [],
      check: null,
      selected: null,
      focus: { kind: "plant", target: null, k: 2 },
      dock: "problems",
      paletteOpen: false,
      busy: null,
      error: null,
      plotColumns: [],
      plotSlots: new Map(),
      activeRun: null,
      runHealth: null,
      caseInfo: null,
      instances: [],
      libraryEdits: [],
      protectionEdits: [],
      libraryUnlocked: [],
      runOptions: null,
      scrubT: null,

      async init() {
        const [health, network, dynamic] = await Promise.all([
          api.health(),
          api.schema("network"),
          api.schema("dynamic"),
        ]);
        set({ health, schemas: { network, dynamic } });
      },

      async open(id) {
        set({ busy: "opening" });
        try {
          const [w, diagram] = await Promise.all([api.workspace(id), api.diagram(id).catch(() => null)]);
          set({
            meta: w.meta,
            network: w.network,
            dynamic: w.dynamic,
            saved: { network: w.network, dynamic: w.dynamic, instances: w.case.instances, libraryEdits: [] },
            caseInfo: w.case,
            instances: w.case.instances,
            libraryEdits: [],
            protectionEdits: [],
            libraryUnlocked: [],
            layout: w.layout,
            diagram,
            references: w.references,
            check: w.check,
            selected: null,
            focus: { kind: "plant", target: null, k: 2 },
            activeRun: null,
            runHealth: null,
            plotColumns: [],
            error: null,
          });
          useApp.temporal.getState().clear();
          void get().loadHealth();
          const url = new URL(window.location.href);
          url.searchParams.set("ws", id);
          window.history.replaceState(null, "", url);
        } finally {
          set({ busy: null });
        }
      },

      close() {
        set({ ...EMPTY, meta: null, saved: null, check: null, selected: null });
        const url = new URL(window.location.href);
        url.search = "";
        window.history.replaceState(null, "", url);
      },

      select(id) {
        set({ selected: id });
      },
      setFocus(f) {
        set({ focus: { ...get().focus, ...f } });
      },
      setDock(dock) {
        set({ dock });
      },
      setPalette(paletteOpen) {
        set({ paletteOpen });
      },

      setField(ref, name, value) {
        const list = items(get()[ref.doc], ref.key);
        const current = list[ref.index];
        if (!current) return;
        const { caseInfo, libraryUnlocked, instances, libraryEdits, protectionEdits } = get();
        const origin = caseInfo ? originOf(caseInfo, ref.doc, ref.key, current) : null;
        if (
          origin?.kind === "library" &&
          isProtectionKey(ref.key) &&
          libraryUnlocked.includes(refId(ref)) &&
          typeof current.uid === "number"
        ) {
          // the user chose to change the library record, not to override it
          const edit = { array: ref.key, record: current.uid, field: name, value: value ?? null };
          set({
            protectionEdits: [
              ...protectionEdits.filter((e) => !(e.array === edit.array && e.record === edit.record && e.field === name)),
              edit,
            ],
          });
        }
        if (caseInfo && origin?.plant_type && origin.role && libraryUnlocked.includes(refId(ref))) {
          // a plant-type edit: every plant of the type that does not override it follows
          const edit = { plant_type: origin.plant_type, role: origin.role, field: name, value: value ?? null };
          const dynamic = propagateTypeEdit(get().dynamic, caseInfo, instances, edit, ref, libraryEdits);
          set({
            dynamic,
            libraryEdits: [
              ...libraryEdits.filter((e) => !(e.plant_type === edit.plant_type && e.role === edit.role && e.field === name)),
              edit,
            ],
          });
        } else {
          set({ [ref.doc]: replaceAt(get()[ref.doc], ref.key, ref.index, withValue(current, name, value)) });
        }
        get().validate();
      },

      unlockLibrary(id) {
        set({ libraryUnlocked: [...get().libraryUnlocked, id] });
      },

      setPlants(dynamic, instances) {
        set({ dynamic, instances });
        get().validate();
      },

      setElement(ref, element) {
        set({ [ref.doc]: replaceAt(get()[ref.doc], ref.key, ref.index, element) });
        get().validate();
      },

      replaceDocument(doc, document) {
        set({ [doc]: document });
        get().validate();
      },

      addElement(doc, model, overrides = {}) {
        const key = model["x-key"];
        const list = items(get()[doc], key);
        const element = newElement(model, list, overrides);
        set({ [doc]: { ...get()[doc], [key]: [...list, element] } });
        const ref = { doc, key, index: list.length };
        set({ selected: refId(ref) });
        get().validate();
        return ref;
      },

      removeElement(ref) {
        set({ [ref.doc]: replaceAt(get()[ref.doc], ref.key, ref.index, null), selected: null });
        get().validate();
      },

      async validate() {
        clearTimeout(validateTimer);
        await new Promise<void>((resolve) => {
          validateTimer = setTimeout(resolve, 250);
        });
        const { network, dynamic, caseInfo } = get();
        try {
          const report = await api.validate(network, dynamic);
          // problems of the files (duplicate uids, unknown plant types) stay until saved away
          const fileIssues = caseInfo?.issues ?? [];
          set({
            check: fileIssues.length
              ? { ...report, ok: report.ok && !fileIssues.some((i) => i.severity === "error"), issues: [...fileIssues, ...report.issues] }
              : report,
          });
        } catch (e) {
          set({ error: `validation failed: ${String(e)}` });
        }
      },

      async save() {
        const { meta, network, dynamic, instances, libraryEdits, protectionEdits } = get();
        if (!meta) return;
        set({ busy: "saving" });
        try {
          const r = await api.saveCase(meta.id, {
            network,
            dynamic,
            instances,
            library_edits: libraryEdits,
            protection_edits: protectionEdits,
          });
          // the server re-merges: expanded devices may get new uids
          set({
            network: r.network,
            dynamic: r.dynamic,
            caseInfo: r.case,
            instances: r.case.instances,
            libraryEdits: [],
            protectionEdits: [],
            libraryUnlocked: [],
            saved: { network: r.network, dynamic: r.dynamic, instances: r.case.instances, libraryEdits: [] },
            check: r.check,
          });
        } finally {
          set({ busy: null });
        }
      },

      revert() {
        const saved = get().saved;
        if (saved) {
          set({ network: saved.network, dynamic: saved.dynamic, instances: saved.instances, libraryEdits: [], protectionEdits: [] });
          get().validate();
        }
      },

      setError(error) {
        set({ error });
      },
      setPlotColumns(plotColumns) {
        set({ plotColumns, plotSlots: assignSlots(get().plotSlots, plotColumns) });
      },
      togglePlotColumn(col) {
        const cols = get().plotColumns;
        get().setPlotColumns(cols.includes(col) ? cols.filter((c) => c !== col) : [...cols, col]);
      },
      setRunOptions(runOptions) {
        set({ runOptions });
      },
      async loadHealth(run) {
        const meta = get().meta;
        if (!meta) return;
        try {
          let id = run;
          if (!id) {
            const runs = await api.runs(meta.id);
            id = runs.find((r) => r.state === "finished" || r.state === "stopped")?.id;
          }
          const runHealth = id ? await api.runHealth(meta.id, id) : null;
          if (get().meta?.id === meta.id) set({ runHealth });
        } catch {
          set({ runHealth: null });
        }
      },
      setActiveRun(activeRun) {
        set({ activeRun, scrubT: null });
      },
      setScrub(scrubT) {
        set({ scrubT });
      },
    }),
    {
      // Undo covers the documents only; selection, focus and view state are not edits.
      partialize: (s): Edits => ({ network: s.network, dynamic: s.dynamic, instances: s.instances, libraryEdits: s.libraryEdits }),
      equality: (a, b) =>
        a.network === b.network && a.dynamic === b.dynamic && a.instances === b.instances && a.libraryEdits === b.libraryEdits,
      limit: 200,
      // Typing into a field is one undo step: keep the state before the
      // first change of a burst, drop the intermediate keystrokes.
      handleSet: (handleSet) => {
        let last = 0;
        return (...args: Parameters<typeof handleSet>) => {
          const now = Date.now();
          const empty = useApp.temporal.getState().pastStates.length === 0;
          if (empty || now - last > UNDO_GROUP_MS) handleSet(...args);
          last = now;
        };
      },
    },
  ),
);

export const undo = () => useApp.temporal.getState().undo();
export const redo = () => useApp.temporal.getState().redo();

/** Fields that differ from the saved documents: "doc:key/index/field". */
export function changes(saved: Docs | null, current: Docs): string[] {
  if (!saved) return [];
  const out: string[] = [];
  for (const doc of ["network", "dynamic"] as const) {
    const keys = new Set([...Object.keys(saved[doc]), ...Object.keys(current[doc])]);
    for (const key of keys) {
      const a = saved[doc][key];
      const b = current[doc][key];
      if (a === b) continue;
      if (!Array.isArray(a) || !Array.isArray(b)) {
        if (JSON.stringify(a) !== JSON.stringify(b)) out.push(`${doc}:${key}`);
        continue;
      }
      const n = Math.max(a.length, b.length);
      for (let i = 0; i < n; i++) {
        const ea = a[i];
        const eb = b[i];
        if (ea === eb) continue;
        if (!ea || !eb) {
          out.push(`${doc}:${key}/${i}`);
          continue;
        }
        for (const f of new Set([...Object.keys(ea), ...Object.keys(eb)])) {
          if (ea[f] !== eb[f]) out.push(`${doc}:${key}/${i}/${f}`);
        }
      }
    }
  }
  return out;
}
