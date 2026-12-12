// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Shell: top bar, navigator | focus view | inspector, bottom dock. */

import { useEffect, useState } from "react";
import { useStore } from "zustand";

import { api } from "./api";
import { CaseBrowser } from "./components/CaseBrowser";
import { Coherence } from "./components/Coherence";
import { Compare } from "./components/Compare";
import { EventsView } from "./components/EventsView";
import { Inspector } from "./components/Inspector";
import { ModelTable } from "./components/ModelTable";
import { BlockDiagram } from "./components/BlockDiagram";
import { GeoOverview } from "./components/GeoOverview";
import { Navigator } from "./components/Navigator";
import { OperatorPage } from "./components/OperatorPage";
import { NeighbourhoodView } from "./components/NeighbourhoodView";
import { OpPoint } from "./components/OpPoint";
import { Palette } from "./components/Palette";
import { PlantFrame } from "./components/PlantFrame";
import { Plots } from "./components/Plots";
import { Changes, Problems } from "./components/Problems";
import { RunPanel } from "./components/RunPanel";
import { Tour } from "./components/Tour";
import { useBusValues } from "./components/useBusValues";
import { useChanges, useDocs, useIssues, usePlants } from "./hooks";
import { elementAt, label, parseRefId, refId, type DocName } from "./model/case";
import { KUNDUR_TOUR } from "./model/tour";
import { redo, undo, useApp, type Dock, type FocusKind } from "./store";
import { ProtectionsView } from "./components/ProtectionsView";

const FOCUS: [FocusKind, string][] = [
  ["plant", "Plant"],
  ["blocks", "Block diagram"],
  ["neighbourhood", "Neighbourhood"],
  ["diagram", "Operator page"],
  ["map", "Map"],
  ["events", "Events"],
  ["protections", "Protections"],
  ["table", "Table"],
];

function TopBar({ onTour }: { onTour: (() => void) | null }) {
  const meta = useApp((s) => s.meta);
  const focus = useApp((s) => s.focus);
  const busy = useApp((s) => s.busy);
  const save = useApp((s) => s.save);
  const close = useApp((s) => s.close);
  const setPalette = useApp((s) => s.setPalette);
  const setDock = useApp((s) => s.setDock);
  const docs = useDocs();
  const { errors, warnings } = useIssues();
  const nChanges = useChanges().length;
  const past = useStore(useApp.temporal, (s) => s.pastStates.length);
  const future = useStore(useApp.temporal, (s) => s.futureStates.length);
  if (!meta) return null;
  const ref = focus.target ? parseRefId(focus.target) : null;
  const target = ref ? label(elementAt(docs, ref)) : null;
  const kind = FOCUS.find(([k]) => k === focus.kind)?.[1] ?? "";

  return (
    <header className="topbar">
      <button type="button" className="case-name" onClick={close} title="Close and pick another case">
        {meta.name}
      </button>
      <nav className="crumbs" aria-label="Breadcrumbs">
        <span>System</span>
        <span>{kind}</span>
        {target && <strong>{target}</strong>}
        {focus.kind === "table" && focus.target && <strong>{focus.target.split(":")[1]}</strong>}
      </nav>
      <span className="grow" />
      {onTour && (
        <button type="button" onClick={onTour} title="Guided tour of this case">
          Tour
        </button>
      )}
      <button type="button" className="palette-btn" onClick={() => setPalette(true)}>
        Find or do… <kbd>Ctrl K</kbd>
      </button>
      <button type="button" onClick={undo} disabled={!past} aria-label="Undo" title="Undo (Ctrl+Z)">
        ↶
      </button>
      <button type="button" onClick={redo} disabled={!future} aria-label="Redo" title="Redo (Ctrl+Shift+Z)">
        ↷
      </button>
      <button type="button" className="counts" onClick={() => setDock("problems")} aria-label={`${errors} errors, ${warnings} warnings`}>
        <span className="badge error">{errors}</span>
        <span className="badge warning">{warnings}</span>
      </button>
      <button type="button" onClick={() => setDock("changes")} disabled={!nChanges}>
        {nChanges} changes
      </button>
      <button type="button" className="primary" onClick={() => void save()} disabled={!nChanges || busy !== null}>
        {busy === "saving" ? "Saving…" : "Save"}
      </button>
      <a className="button" href={api.exportUrl(meta.id)}>
        Export zip
      </a>
    </header>
  );
}

function FocusView() {
  const focus = useApp((s) => s.focus);
  const setFocus = useApp((s) => s.setFocus);
  const selected = useApp((s) => s.selected);
  const plants = usePlants();
  const values = useBusValues();
  const diagram = useApp((s) => s.diagram);
  const hasGeo = (diagram?.geo?.substations?.length ?? 0) > 0;
  const tabs = FOCUS.filter(([k]) => (k === "diagram" ? diagram !== null : k === "map" ? hasGeo : true));
  const open = (kind: FocusKind) => {
    if (kind === "plant") {
      const ref = selected ? parseRefId(selected) : null;
      const target = ref?.key === "generator_array" ? selected : plants[0] ? refId(plants[0].generator) : null;
      setFocus({ kind, target });
    } else if (kind === "neighbourhood") setFocus({ kind, target: selected ?? focus.target });
    else if (kind === "table") setFocus({ kind, target: "network:bus_array" });
    else if (kind === "diagram") setFocus({ kind, target: null });
    else if (kind === "blocks") setFocus({ kind, target: selected?.startsWith("dynamic:") ? selected : null });
    else setFocus({ kind, target: null });
  };
  let body;
  if (focus.kind === "plant") body = <PlantFrame />;
  else if (focus.kind === "neighbourhood") body = <NeighbourhoodView values={values} />;
  else if (focus.kind === "blocks") body = <BlockDiagram />;
  else if (focus.kind === "diagram") body = <OperatorPage values={values} />;
  else if (focus.kind === "map") body = <GeoOverview />;
  else if (focus.kind === "events") body = <EventsView />;
  else if (focus.kind === "protections") body = <ProtectionsView />;
  else {
    const [doc, key] = (focus.target ?? "network:bus_array").split(":");
    body = <ModelTable doc={(doc ?? "network") as DocName} arrayKey={key ?? "bus_array"} />;
  }
  return (
    <main className="focus">
      <div className="tabs" role="tablist" aria-label="Focus view">
        {tabs.map(([k, name]) => (
          <button key={k} type="button" role="tab" aria-selected={focus.kind === k} className={focus.kind === k ? "active" : ""} onClick={() => open(k)}>
            {name}
          </button>
        ))}
      </div>
      <div className="focus-body">{body}</div>
    </main>
  );
}

const DOCK: [Dock, string][] = [
  ["problems", "Problems"],
  ["run", "Run"],
  ["plots", "Plots"],
  ["compare", "Compare"],
  ["oppoint", "Operating point"],
  ["coherence", "Coherence"],
  ["changes", "Changes"],
];

const DOCK_KEY = "stabgui.dockHeight";

/** Drag (or arrow keys) to resize the dock; the height is remembered. */
function DockResizer() {
  const [height, setHeight] = useState(() => Number(localStorage.getItem(DOCK_KEY)) || 340);
  useEffect(() => {
    document.documentElement.style.setProperty("--dock-h", `${height}px`);
    localStorage.setItem(DOCK_KEY, String(height));
  }, [height]);
  const clamp = (h: number) => Math.max(120, Math.min(window.innerHeight - 160, h));
  return (
    <div
      className="dock-resizer"
      role="separator"
      aria-orientation="horizontal"
      aria-label="Resize the dock"
      aria-valuenow={height}
      tabIndex={0}
      onPointerDown={(e) => {
        const startY = e.clientY;
        const start = height;
        const move = (ev: PointerEvent) => setHeight(clamp(start + startY - ev.clientY));
        const up = () => {
          window.removeEventListener("pointermove", move);
          window.removeEventListener("pointerup", up);
        };
        window.addEventListener("pointermove", move);
        window.addEventListener("pointerup", up);
      }}
      onKeyDown={(e) => {
        if (e.key === "ArrowUp") setHeight((h) => clamp(h + 40));
        if (e.key === "ArrowDown") setHeight((h) => clamp(h - 40));
      }}
    />
  );
}

function DockPanel() {
  const dock = useApp((s) => s.dock);
  const setDock = useApp((s) => s.setDock);
  const { errors } = useIssues();
  return (
    <section className="dock">
      <DockResizer />
      <div className="tabs" role="tablist" aria-label="Dock">
        {DOCK.map(([k, name]) => (
          <button key={k} type="button" role="tab" aria-selected={dock === k} className={dock === k ? "active" : ""} onClick={() => setDock(k)}>
            {name}
            {k === "problems" && errors > 0 && <span className="badge error">{errors}</span>}
          </button>
        ))}
      </div>
      <div className="dock-body">
        {dock === "problems" && <Problems />}
        {dock === "run" && <RunPanel />}
        {dock === "plots" && <Plots />}
        {dock === "compare" && <Compare />}
        {dock === "oppoint" && <OpPoint />}
        {dock === "coherence" && <Coherence />}
        {dock === "changes" && <Changes />}
      </div>
    </section>
  );
}

function useShortcuts() {
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      const s = useApp.getState();
      const typing = e.target instanceof HTMLElement && /^(INPUT|SELECT|TEXTAREA)$/.test(e.target.tagName);
      const mod = e.ctrlKey || e.metaKey;
      if (mod && e.key.toLowerCase() === "k") {
        e.preventDefault();
        s.setPalette(!s.paletteOpen);
      } else if (mod && e.key.toLowerCase() === "s") {
        e.preventDefault();
        void s.save();
      } else if (mod && e.key.toLowerCase() === "z" && !typing) {
        e.preventDefault();
        if (e.shiftKey) redo();
        else undo();
      } else if (mod && e.key.toLowerCase() === "y" && !typing) {
        e.preventDefault();
        redo();
      } else if (e.key === "Escape" && !typing && !s.paletteOpen) {
        s.select(null);
      }
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, []);
}

export function App() {
  const meta = useApp((s) => s.meta);
  const schemas = useApp((s) => s.schemas);
  const error = useApp((s) => s.error);
  const setError = useApp((s) => s.setError);
  const init = useApp((s) => s.init);
  const open = useApp((s) => s.open);
  const setDock = useApp((s) => s.setDock);
  const setFocus = useApp((s) => s.setFocus);
  const [tour, setTour] = useState(false);
  const hasTour = meta?.name.startsWith("kundur") ?? false;
  useShortcuts();

  useEffect(() => {
    init().then(
      () => {
        const ws = new URL(window.location.href).searchParams.get("ws");
        if (ws) open(ws).catch(() => undefined);
      },
      (e: unknown) => setError(`backend unreachable: ${String(e)}`),
    );
  }, [init, open, setError]);

  const actions = [
    { id: "run", label: "Run the case", run: () => setDock("run") },
    { id: "plots", label: "Plot results", run: () => setDock("plots") },
    { id: "compare", label: "Compare with reference", run: () => setDock("compare") },
    { id: "problems", label: "Show problems", run: () => setDock("problems") },
    { id: "events", label: "Edit events", run: () => setFocus({ kind: "events", target: null }) },
    { id: "save", label: "Save", run: () => void useApp.getState().save() },
    { id: "revert", label: "Revert to saved", run: () => useApp.getState().revert() },
  ];

  return (
    <div className={`app ${meta ? "editing" : "browsing"}`}>
      {error && (
        <div className="toast" role="alert">
          {error}
          <button type="button" onClick={() => setError(null)} aria-label="Dismiss">
            ×
          </button>
        </div>
      )}
      {!schemas ? (
        <main className="browser">
          <p className="meta">Connecting to the backend…</p>
        </main>
      ) : !meta ? (
        <CaseBrowser />
      ) : (
        <>
          <TopBar onTour={hasTour ? () => setTour(true) : null} />
          <Navigator />
          <FocusView />
          <Inspector />
          <DockPanel />
          <Palette actions={hasTour ? [...actions, { id: "tour", label: "Guided tour", run: () => setTour(true) }] : actions} />
          {tour && hasTour && <Tour steps={KUNDUR_TOUR} onClose={() => setTour(false)} />}
        </>
      )}
    </div>
  );
}
