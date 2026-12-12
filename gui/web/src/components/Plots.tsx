// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Results: column picker (by element), charts grouped by unit (one axis
 * each, synced cursors), time scrubber, CSV / Parquet export.
 */

import type { Table } from "apache-arrow";
import { useEffect, useMemo, useState } from "react";

import { api, type Column } from "../api";
import { useApp } from "../store";
import { angleAxisLabel, inertiaWeights, relativeAngles, type AngleMode } from "../viz/angles";
import { groupByUnit, MAX_SERIES, seriesColour } from "../viz/palette";
import { TimeChart, type Series } from "../viz/TimeChart";
import { useNotCoherent } from "../model/oppoints";
import { NotCoherentBadge } from "./NotCoherent";

const PRESETS: [string, (c: Column) => boolean][] = [
  ["Rotor angles", (c) => c.variable === "delta"],
  ["Speeds", (c) => c.variable === "dw" || c.variable === "w" || c.variable === "omega"],
  ["Bus voltages", (c) => c.kind === "bus" && c.variable === "vm"],
  ["Field voltages", (c) => c.variable === "efd"],
  ["Mechanical power", (c) => c.variable === "pm"],
  ["Line flows", (c) => c.kind === "line" && c.variable === "p"],
];

export function Plots() {
  const meta = useApp((s) => s.meta);
  const run = useApp((s) => s.activeRun);
  const picked = useApp((s) => s.plotColumns);
  const setPicked = useApp((s) => s.setPlotColumns);
  const toggle = useApp((s) => s.togglePlotColumn);
  const scrubT = useApp((s) => s.scrubT);
  const setScrub = useApp((s) => s.setScrub);
  const setError = useApp((s) => s.setError);
  const [columns, setColumns] = useState<Column[]>([]);
  const [angleMode, setAngleMode] = useState<AngleMode>({ kind: "coi" });
  const network = useApp((s) => s.network);
  const dynamic = useApp((s) => s.dynamic);
  const schemas = useApp((s) => s.schemas);
  const weights = useMemo(
    () => (schemas ? inertiaWeights(network, dynamic, schemas.dynamic) : new Map<string, number>()),
    [network, dynamic, schemas],
  );
  const [filter, setFilter] = useState("");
  const [loaded, setLoaded] = useState<{ key: string; table: Table } | null>(null);
  const slots = useApp((s) => s.plotSlots);
  const notCoherent = useNotCoherent(run);

  useEffect(() => {
    if (!meta || !run) return;
    api.columns(meta.id, run).then(setColumns, (e: unknown) => setError(String(e)));
  }, [meta, run, setError]);

  const shown = picked.filter((c) => columns.some((x) => x.name === c)).slice(0, 4 * MAX_SERIES);
  const angleCols = columns.filter((c) => c.variable === "delta").map((c) => c.name);
  const showsAngles = shown.some((c) => angleCols.includes(c));
  // A relative angle needs every machine's angle (COI) or the reference machine's.
  const extra = showsAngles && angleMode.kind !== "absolute" ? angleCols.filter((c) => !shown.includes(c)) : [];
  const key = [...shown, ...extra].join(",");
  const loadKey = `${run ?? ""}|${key}`;
  const table = loaded?.key === loadKey ? loaded.table : null;
  useEffect(() => {
    if (!meta || !run || !key) return;
    let live = true;
    api.trajectory(meta.id, run, key.split(",")).then(
      (t) => live && setLoaded({ key: `${run}|${key}`, table: t }),
      (e: unknown) => setError(String(e)),
    );
    return () => {
      live = false;
    };
  }, [meta, run, key, setError]);

  const t = useMemo(() => (table ? (table.getChild("t")?.toArray() as Float64Array) : null), [table]);
  const charts = useMemo(() => {
    if (!table || !t) return [];
    const raw = (name: string) => (table.getChild(name)?.toArray() as Float64Array | undefined) ?? new Float64Array();
    const angles = new Map(angleCols.filter((c) => table.getChild(c)).map((c) => [c, raw(c)] as const));
    const relative = relativeAngles(angles, weights, angleMode);
    const cols = shown.flatMap((n) => columns.filter((c) => c.name === n));
    const groups = groupByUnit(cols.map((c) => ({ ...c, unit: c.variable === "delta" ? `angle:${c.unit ?? "rad"}` : c.unit })));
    return groups.map(([unit, cs]) => ({
      unit: unit.startsWith("angle:") ? angleAxisLabel(unit.slice(6), angleMode) : unit,
      series: cs.slice(0, MAX_SERIES).map(
        (c): Series => ({
          label: c.name,
          colour: seriesColour(slots.get(c.name) ?? 0),
          values: (c.variable === "delta" ? relative.get(c.name) : undefined) ?? raw(c.name),
        }),
      ),
      dropped: Math.max(0, cs.length - MAX_SERIES),
    }));
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [table, t, columns, slots, angleMode, weights]);

  if (!meta || !run) return <p className="meta">Run the case first, or pick a run in the Run tab.</p>;
  const tEnd = t && t.length ? (t[t.length - 1] ?? 0) : 0;
  const elements = new Map<string, Column[]>();
  for (const c of columns) {
    if (filter && !c.name.toLowerCase().includes(filter.toLowerCase())) continue;
    elements.set(c.element, [...(elements.get(c.element) ?? []), c]);
  }

  return (
    <div className="plots">
      <aside className="picker" aria-label="Signals">
        <input type="search" id="col-filter" placeholder="Filter signals…" value={filter} onChange={(e) => setFilter(e.target.value)} />
        <div className="presets">
          {PRESETS.map(([name, pred]) => {
            const cs = columns.filter(pred).map((c) => c.name);
            return (
              <button key={name} type="button" disabled={!cs.length} onClick={() => setPicked(cs)}>
                {name}
              </button>
            );
          })}
          <button type="button" onClick={() => setPicked([])}>
            Clear
          </button>
        </div>
        <div className="cols">
          {[...elements.entries()].map(([el, cs]) => (
            <details key={el} open={cs.some((c) => picked.includes(c.name)) || filter !== ""}>
              <summary>
                {el} <small>{cs[0]?.kind}</small>
              </summary>
              {cs.map((c) => (
                <label key={c.name} className="col">
                  <input type="checkbox" checked={picked.includes(c.name)} onChange={() => toggle(c.name)} />
                  {c.variable}
                  {c.unit && <small> {c.unit}</small>}
                  {c.derived && <small className="derived"> derived</small>}
                </label>
              ))}
            </details>
          ))}
        </div>
      </aside>
      <section className="charts">
        <div className="charts-bar">
          <label htmlFor="scrub">Time</label>
          <input
            id="scrub"
            type="range"
            min={0}
            max={tEnd || 1}
            step={(tEnd || 1) / 1000}
            value={scrubT ?? 0}
            onChange={(e) => setScrub(Number(e.target.value))}
            disabled={!tEnd}
          />
          <span className="num">{(scrubT ?? 0).toFixed(3)} s</span>
          {showsAngles && (
            <>
              <label htmlFor="angle-ref">Angles</label>
              <select
                id="angle-ref"
                value={angleMode.kind === "machine" ? angleMode.ref : angleMode.kind}
                onChange={(e) => {
                  const v = e.target.value;
                  setAngleMode(v === "coi" || v === "absolute" ? { kind: v } : { kind: "machine", ref: v });
                }}
              >
                <option value="coi">relative to COI</option>
                {angleCols.map((c) => (
                  <option key={c} value={c}>
                    relative to {c.slice(0, c.lastIndexOf("."))}
                  </option>
                ))}
                <option value="absolute">absolute</option>
              </select>
            </>
          )}
          <span className="sep" />
          <NotCoherentBadge reason={notCoherent} />
          <a className="button" href={shown.length ? api.trajectoryUrl(meta.id, run, shown, "csv") : undefined} aria-disabled={!shown.length}>
            CSV{notCoherent ? " (NOT COHERENT)" : ""}
          </a>
          <a className="button" href={shown.length ? api.trajectoryUrl(meta.id, run, shown, "parquet") : undefined} aria-disabled={!shown.length}>
            Parquet{notCoherent ? " (NOT COHERENT)" : ""}
          </a>
        </div>
        {!shown.length && <p className="meta">Pick signals on the left, a preset, or click an element in the diagram.</p>}
        {t &&
          charts.map((c) => (
            <div key={c.unit} className={notCoherent ? "chart-nc" : undefined}>
              <NotCoherentBadge reason={notCoherent} compact />
              <TimeChart title={c.series.map((s) => s.label).join(", ")} unit={c.unit} t={t} series={c.series} marker={scrubT} onPick={setScrub} />
              {c.dropped > 0 && <p className="msg warning">{c.dropped} more signals in {c.unit} not drawn: at most {MAX_SERIES} per chart.</p>}
            </div>
          ))}
      </section>
    </div>
  );
}
