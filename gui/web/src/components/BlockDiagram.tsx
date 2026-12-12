// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Controller block diagram of one device, drawn from the engine's own
 * block graph (`x-blocks`).  Parameters show the element's values;
 * clicking a block selects the device and focuses that parameter in the
 * inspector, so the diagram and the form edit the same field.
 */

import { useEffect, useMemo, useState } from "react";

import { api } from "../api";
import { useDocs, usePlants } from "../hooks";
import { type BlockLayout, type BlockNode, blockFormula, layoutBlocks, paramValue, sumAngles, unknownParams } from "../model/blocks";
import { signalColumns, wireKey } from "../model/blockvalues";
import { elementAt, items, label, parseRefId, refId } from "../model/case";
import { fieldsOf } from "../schema/form";
import type { BlockGraph, Element } from "../schema/types";
import { useApp } from "../store";
import { valueAt } from "../viz/palette";

const COL = 196;
const ROW = 96;
const BW = 136;
const SUM_R = 16;
const BH = 50;
const PAD = 24;
const LIMIT_KIND: Record<string, string> = {
  nonwindup: "non-windup limit",
  windup: "windup limit",
  output: "output limit",
};

/** Value text on a wire: 4 significant digits, e-notation when tiny. */
function formatLive(v: number | null | undefined): string {
  if (v === null || v === undefined || !Number.isFinite(v)) return "—";
  const a = Math.abs(v);
  return (a !== 0 && (a < 1e-3 || a >= 1e5) ? v.toExponential(2) : String(Number(v.toPrecision(4)))).replaceAll("-", "−");
}

interface Live {
  run: string;
  t0: number;
  t1: number;
  at: number;
  /** wire key -> value at `at` */
  wires: Map<string, number | null>;
  columns: Map<string, string>;
}

/**
 * Values of the diagram's signals from the active run (else the latest
 * finished one) at the result cursor (else the end of the run).
 */
function useLiveValues(target: string | null, graph: BlockGraph | undefined, layout: BlockLayout | null, element: Element | undefined): Live | null {
  const meta = useApp((s) => s.meta);
  const activeRun = useApp((s) => s.activeRun);
  const runHealth = useApp((s) => s.runHealth);
  const scrubT = useApp((s) => s.scrubT);
  const docs = useDocs();
  const plantsList = usePlants();
  const run = activeRun ?? runHealth?.run ?? null;
  const cols = useMemo(() => {
    if (!graph || !layout || !target) return null;
    const plant = plantsList.find((p) => p.devices.some((d) => refId(d.ref) === target));
    if (!plant) return null;
    const slots: Record<string, string> = {};
    for (const d of plant.devices) slots[d.role] = label(elementAt(docs, d.ref));
    const bus = items(docs.network, "bus_array").find((b) => b.uid === plant.bus);
    return signalColumns(graph, layout.wires, {
      device: label(elementAt(docs, parseRefId(target) ?? plant.generator)),
      generator: plant.name,
      bus: bus ? label(bus) : null,
      slots,
    }, element ?? {});
  }, [graph, layout, target, plantsList, docs, element]);
  const wanted = useMemo(() => [...new Set(cols ? cols.wires.values() : [])].sort().join(","), [cols]);
  const [data, setData] = useState<{ key: string; t: Float64Array; series: Map<string, Float64Array> } | null>(null);
  useEffect(() => {
    if (!meta || !run || !wanted) return;
    let alive = true;
    const key = `${run}|${wanted}`;
    void (async () => {
      try {
        const available = new Set((await api.columns(meta.id, run)).map((c) => c.name));
        const names = wanted.split(",").filter((c) => available.has(c));
        if (!names.length) return;
        const table = await api.trajectory(meta.id, run, names, 2000);
        const t = table.getChild("t")?.toArray() as Float64Array | undefined;
        if (!alive || !t) return;
        const series = new Map(names.map((n) => [n, (table.getChild(n)?.toArray() as Float64Array | undefined) ?? new Float64Array()]));
        setData({ key, t, series });
      } catch {
        // a run without these columns simply shows no values
      }
    })();
    return () => {
      alive = false;
    };
  }, [meta, run, wanted]);
  if (!cols || !data || !run || data.key !== `${run}|${wanted}` || !data.t.length) return null;
  const t0 = data.t[0] ?? 0;
  const t1 = data.t[data.t.length - 1] ?? 0;
  const at = scrubT === null ? t1 : Math.min(t1, Math.max(t0, scrubT));
  const wires = new Map<string, number | null>();
  const columns = new Map<string, string>();
  for (const [k, c] of cols.wires) {
    const y = data.series.get(c);
    if (!y) continue;
    wires.set(k, valueAt(data.t, y, at));
    columns.set(k, c);
  }
  return { run, t0, t1, at, wires, columns };
}

export function BlockDiagram() {
  const focus = useApp((s) => s.focus);
  const schemas = useApp((s) => s.schemas);
  const select = useApp((s) => s.select);
  const setScrub = useApp((s) => s.setScrub);
  const docs = useDocs();
  const ref = focus.target ? parseRefId(focus.target) : null;
  const model = ref && schemas ? Object.values(schemas[ref.doc].$defs).find((m) => m["x-key"] === ref.key) : undefined;
  const graph = model?.["x-blocks"];
  const element = ref ? elementAt(docs, ref) : undefined;
  // The inspector shows the controller the diagram is of.
  const target = focus.target;
  useEffect(() => {
    if (target) select(target);
  }, [target, select]);
  const layout = useMemo(() => (graph ? layoutBlocks(graph) : null), [graph]);
  const defaults = useMemo(() => Object.fromEntries((model ? fieldsOf(model) : []).map((f) => [f.name, f.default])), [model]);
  const live = useLiveValues(focus.target, graph, layout, element);

  if (!ref || !model) return <div className="focus-empty">Pick a controller (AVR, PSS, governor) in the plant view to see its block diagram.</div>;
  if (!graph || !layout) return <div className="focus-empty">The engine declares no block diagram for {model.title} yet.</div>;

  const unknown = unknownParams(graph, Object.keys(model.properties));
  const width = PAD * 2 + layout.layers * COL;
  const height = PAD * 2 + layout.rows * ROW + 40;
  const at = (n: BlockNode) => ({ x: PAD + n.layer * COL + (COL - BW) / 2, y: PAD + n.row * ROW + (ROW - BH) / 2 });
  const byId = new Map(layout.nodes.map((n) => [n.id, n]));
  const sums = new Map(layout.nodes.filter((n) => n.block?.type === "sum").map((n) => [n.id, sumAngles(layout, n.id)]));
  const portY = (n: BlockNode, port: number) => at(n).y + (BH * (port + 1)) / (Math.max(1, n.ports) + 1);
  const isSum = (n: BlockNode) => n.block?.type === "sum";
  /** Where a wire leaves a node and where it enters one (sums: on the circle). */
  const outPoint = (n: BlockNode): [number, number] => {
    const p = at(n);
    if (n.kind === "input") return [p.x + BW - 18, p.y + BH / 2];
    return [isSum(n) ? p.x + BW / 2 + SUM_R : p.x + BW, p.y + BH / 2];
  };
  /** Sum inputs well above / below the centre come in vertically. */
  const entersVertically = (n: BlockNode, port: number) => isSum(n) && Math.abs(inPoint(n, port)[1] - at(n).y - BH / 2) > SUM_R * 0.6;
  const inPoint = (n: BlockNode, port: number): [number, number] => {
    const p = at(n);
    if (n.kind === "output") return [p.x + 18, p.y + BH / 2];
    if (isSum(n)) {
      const k = Math.max(1, n.ports);
      const deg = sums.get(n.id)?.get(port) ?? 90 + (180 * (port + 1)) / (k + 1);
      const angle = (deg * Math.PI) / 180;
      return [p.x + BW / 2 + SUM_R * Math.cos(angle), p.y + BH / 2 - SUM_R * Math.sin(angle)];
    }
    return [p.x, portY(n, port)];
  };
  const bottom = PAD + layout.rows * ROW + 12;

  const focusField = (field: string | undefined) => {
    select(focus.target);
    if (!field) return;
    // Inspector fields have ids f-<key>-<index>-<field>; it renders after the selection.
    requestAnimationFrame(() => document.getElementById(`f-${ref.key}-${ref.index}-${field}`)?.focus());
  };

  return (
    <div className="blockdiagram">
      <header>
        <strong>
          {model.title} · {label(element)}
        </strong>
        {graph.reference && <span className="meta">{graph.reference}</span>}
        {unknown.length > 0 && <span className="badge warning">unknown parameters: {unknown.join(", ")}</span>}
        {live && (
          <label className="bd-scrub">
            t
            <input
              type="range"
              aria-label="Time of the values shown"
              min={live.t0}
              max={live.t1}
              step={(live.t1 - live.t0) / 1000 || 0.001}
              value={live.at}
              onChange={(e) => setScrub(Number(e.target.value))}
            />
            <span className="meta">
              {live.at.toFixed(3)} s · run {live.run}
            </span>
          </label>
        )}
      </header>
      <svg viewBox={`0 0 ${width} ${height}`} role="img" aria-label={`${model.title} block diagram`} data-testid="block-diagram">
        <defs>
          <marker id="bd-arrow" viewBox="0 0 8 8" refX="8" refY="4" markerWidth="7" markerHeight="7" orient="auto-start-reverse">
            <path d="M0 0L8 4L0 8Z" className="bd-arrowhead" />
          </marker>
        </defs>
        {layout.wires.map((w, i) => {
          const a = byId.get(w.from);
          const b = byId.get(w.to);
          if (!a || !b) return null;
          const [x1, y1] = outPoint(a);
          const [x2, y2] = inPoint(b, w.port);
          // Into a sum from below / above: come in vertically for the last leg.
          const entry = entersVertically(b, w.port);
          const d = w.back
            ? entry
              ? `M${x1} ${y1}H${x1 + 14}V${bottom + i * 6}H${x2}V${y2}`
              : `M${x1} ${y1}H${x1 + 14}V${bottom + i * 6}H${x2 - 14 - w.port * 4}V${y2}H${x2}`
            : entry
              ? `M${x1} ${y1}H${x2}V${y2}`
              : `M${x1} ${y1}H${b.layer - a.layer > 1 ? x2 - 16 - w.port * 5 : (x1 + x2) / 2}V${y2}H${x2}`;
          return (
            <g key={`${w.from}-${w.to}-${w.port}`} className={`bd-wire ${w.back ? "back" : ""}`}>
              <path d={d} markerEnd="url(#bd-arrow)" />
              {live?.wires.has(wireKey(w)) ? (
                <text x={x1 + 5} y={y1 - 5} className="bd-live">
                  {formatLive(live.wires.get(wireKey(w)))}
                  <title>{live.columns.get(wireKey(w))}</title>
                </text>
              ) : (
                w.state && (
                  <text x={(x1 + x2) / 2 + 4} y={Math.min(y1, y2) - 4}>
                    {w.state}
                  </text>
                )
              )}
            </g>
          );
        })}
        {layout.nodes.map((n) => {
          const p = at(n);
          if (n.kind !== "block" || !n.block) {
            const sig = [...graph.inputs, ...graph.outputs].find((s) => s.id === n.id);
            if (n.kind === "input" && sig?.select && sig.choices) {
              // Selector: the record's field picks the source; the other choices greyed out.
              const field = sig.select;
              const chosen = String(element?.[field] ?? defaults[field] ?? "");
              const entries = Object.entries(sig.choices);
              const source = sig.choices[chosen];
              const lines = 2 + entries.length + (sig.param !== undefined ? 1 : 0);
              const h = 14 * lines + 6;
              const x0 = p.x - 14;
              const x1 = p.x + BW - 18;
              const y0 = p.y + BH / 2 - h / 2;
              return (
                <g key={n.id} className="bd-selector hit" role="button" aria-label={`${n.label} selector ${field}`} onClick={() => focusField(field)}>
                  <title>{`${n.label}: picked by ${field}`}</title>
                  <rect x={x0} y={y0} width={x1 - x0} height={h} rx={3} />
                  <text x={x0 + 5} y={y0 + 15} className="bd-sel-head">
                    {n.label}
                  </text>
                  <text x={x0 + 5} y={y0 + 29} className="bd-sel-pick">
                    {`${field} = ${chosen || "—"} → ${source === undefined ? "invalid" : source || "unsupported"}`}
                  </text>
                  {entries.map(([k, e], i) => (
                    <text key={k} x={x0 + 9} y={y0 + 43 + 14 * i} className={`bd-choice ${k === chosen ? "on" : "off"}`}>
                      {`${k} ${e || "unsupported"}`}
                    </text>
                  ))}
                  {sig.param !== undefined && (
                    <text x={x0 + 5} y={y0 + 43 + 14 * entries.length} className="bd-param">
                      {`param ${String(sig.param)} = ${paramValue(String(sig.param), element, defaults)}`}
                    </text>
                  )}
                </g>
              );
            }
            return (
              <g key={n.id} className={`bd-signal ${n.kind}`}>
                <text x={n.kind === "input" ? p.x + BW - 22 : p.x + 22} y={p.y + BH / 2 + 4} textAnchor={n.kind === "input" ? "end" : "start"}>
                  {n.label}
                  {sig?.optional ? " (opt.)" : ""}
                </text>
                <title>{`${n.label}: ${sig?.source ?? sig?.sink ?? ""}${sig?.unit ? ` [${sig.unit}]` : ""}`}</title>
              </g>
            );
          }
          const b = n.block;
          const params = Object.entries(b.params ?? {});
          const first = params[0]?.[1];
          const field = first && !first.startsWith("=") ? first : undefined;
          if (b.type === "sum") {
            const cx = p.x + BW / 2;
            const cy = p.y + BH / 2;
            return (
              <g key={n.id} className="bd-block sum">
                <circle cx={cx} cy={cy} r={SUM_R} />
                <text x={cx} y={cy + 5} textAnchor="middle" className="bd-tf">
                  Σ
                </text>
                {[...(b.signs ?? "")].map((sign, i) => {
                  // Next to the arrowhead of input i: beside a vertical
                  // arrow, above a horizontal one.
                  const [x, y] = inPoint(n, i);
                  const vertical = entersVertically(n, i);
                  // vertical arrows left of the centre carry their sign on the left
                  const tx = vertical ? (x < cx - 1 ? x - 13 : x + 6) : x - 13;
                  const ty = vertical ? (y < cy ? y - 6 : y + 15) : y - 6;
                  return (
                    <text key={i} x={tx} y={ty} className={`bd-sign ${sign === "-" ? "minus" : "plus"}`} aria-label={`input ${i + 1} ${sign === "-" ? "minus" : "plus"}`}>
                      {sign === "-" ? "−" : "+"}
                    </text>
                  );
                })}
              </g>
            );
          }
          return (
            <g key={n.id} className="bd-block hit" onClick={() => focusField(field)} role="button" aria-label={`${n.id} ${b.type}`}>
              <title>{`${b.id} (${b.type})${b.state ? ` · state ${b.state}` : ""}`}</title>
              <rect x={p.x} y={p.y} width={BW} height={BH} rx={3} />
              <text x={p.x + BW / 2} y={p.y + BH / 2 + 5} textAnchor="middle" className="bd-tf">
                {blockFormula(b)}
              </text>
              <text x={p.x + 3} y={p.y - 4} className="bd-id">
                {b.id}
              </text>
              {b.limits && (
                <>
                  <text x={p.x + BW} y={p.y - 4} textAnchor="end" className="bd-lim">
                    max {paramValue(b.limits.max ?? "—", element, defaults)}
                  </text>
                  <text x={p.x + BW} y={p.y + BH + 13} textAnchor="end" className="bd-lim">
                    min {paramValue(b.limits.min ?? "—", element, defaults)}
                  </text>
                  {b.limits.kind && (
                    <text x={p.x + BW} y={p.y + BH + 25} textAnchor="end" className="bd-lim bd-limkind">
                      {LIMIT_KIND[b.limits.kind] ?? b.limits.kind}
                    </text>
                  )}
                  <path d={`M${p.x + BW - 30} ${p.y + BH - 12}h7l10 -${BH - 24}h7`} className="bd-limline" />
                </>
              )}
              {params.map(([k, v], i) => (
                <text key={k} x={p.x + 2} y={p.y + BH + 13 + i * 12} className="bd-param">
                  {`${k.toUpperCase()} = ${paramValue(v, element, defaults)}`}
                </text>
              )).slice(0, 3)}
            </g>
          );
        })}
      </svg>
    </div>
  );
}
