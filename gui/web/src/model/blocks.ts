// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Controller block diagrams from the engine's own block graph
 * (`x-blocks` of a model schema).  Pure: a deterministic layered layout
 * (inputs left, outputs right, feedback wires below), the transfer
 * function shown in each block, and its parameters resolved against an
 * element.  The engine keeps the maths; this is display only.
 */

import type { BlockGraph, BlockSpec, Element, JsonValue } from "../schema/types";

export type NodeKind = "input" | "block" | "output";

export interface BlockNode {
  id: string;
  kind: NodeKind;
  layer: number;
  row: number;
  /** number of input ports (blocks), 1 for outputs, 0 for inputs */
  ports: number;
  block?: BlockSpec;
  label: string;
}

export interface Wire {
  from: string;
  to: string;
  /** input port of the target (0-based) */
  port: number;
  /** goes right to left (a feedback loop) */
  back: boolean;
  state?: string;
}

export interface BlockLayout {
  nodes: BlockNode[];
  wires: Wire[];
  layers: number;
  rows: number;
}

/** "<block>.in3" → ["block", 2]; "vt" → ["vt", 0]; "x.out" → ["x", 0]. */
export function splitPort(port: string): [string, number] {
  const dot = port.lastIndexOf(".");
  if (dot < 0) return [port, 0];
  const name = port.slice(0, dot);
  const m = /^in(\d*)$/.exec(port.slice(dot + 1));
  return [name, m ? (m[1] ? Number(m[1]) - 1 : 0) : 0];
}

export function layoutBlocks(g: BlockGraph): BlockLayout {
  const nodes = new Map<string, BlockNode>();
  const add = (id: string, kind: NodeKind, label: string, block?: BlockSpec) => {
    if (!nodes.has(id)) nodes.set(id, { id, kind, layer: 0, row: 0, ports: kind === "input" ? 0 : 1, label, ...(block ? { block } : {}) });
  };
  for (const s of g.inputs) add(s.id, "input", s.label);
  for (const b of g.blocks) add(b.id, "block", b.label ?? b.type, b);
  for (const s of g.outputs) add(s.id, "output", s.label);

  const wires: Wire[] = [];
  for (const e of g.edges) {
    const [from] = splitPort(e.from);
    const [to, port] = splitPort(e.to);
    const target = nodes.get(to);
    if (!nodes.has(from) || !target) continue;
    if (target.kind === "block") target.ports = Math.max(target.ports, port + 1);
    wires.push({ from, to, port, back: false, ...(e.state ? { state: e.state } : {}) });
  }
  for (const b of g.blocks) {
    const n = nodes.get(b.id);
    if (n) n.ports = Math.max(n.ports, b.signs?.length ?? 0, b.inputs?.length ?? 0);
  }

  // Back edges: DFS from the inputs, then from blocks in declaration order.
  const out = new Map<string, Wire[]>();
  for (const w of wires) out.set(w.from, [...(out.get(w.from) ?? []), w]);
  const state = new Map<string, 1 | 2>();
  const visit = (id: string) => {
    state.set(id, 1);
    for (const w of out.get(id) ?? []) {
      const s = state.get(w.to);
      if (s === 1) w.back = true;
      else if (s === undefined) visit(w.to);
    }
    state.set(id, 2);
  };
  for (const n of nodes.values()) if (n.kind === "input" && !state.has(n.id)) visit(n.id);
  for (const n of nodes.values()) if (!state.has(n.id)) visit(n.id);

  // Longest-path layers over the forward wires.
  const order = [...nodes.values()];
  for (let pass = 0; pass < order.length; pass++) {
    let moved = false;
    for (const w of wires) {
      if (w.back) continue;
      const a = nodes.get(w.from);
      const b = nodes.get(w.to);
      if (a && b && b.layer < a.layer + 1) {
        b.layer = a.layer + 1;
        moved = true;
      }
    }
    if (!moved) break;
  }
  let maxBlock = 0;
  for (const n of order) if (n.kind !== "output") maxBlock = Math.max(maxBlock, n.layer);
  for (const n of order) if (n.kind === "input") n.layer = 0;
  for (const n of order) if (n.kind === "output") n.layer = maxBlock + 1;
  const layers = maxBlock + 2;
  // Rows: declaration order, then two barycentric sweeps (blocks by the
  // ports they are fed from, inputs by the ports they feed) to untangle.
  const byLayer = (k: number) => order.filter((n) => n.layer === k);
  const place = (k: number, key: (n: BlockNode) => number) => {
    const list = byLayer(k);
    const keys = new Map(list.map((n, i) => [n.id, Number.isNaN(key(n)) ? i : key(n)]));
    list.sort((a, b) => (keys.get(a.id) ?? 0) - (keys.get(b.id) ?? 0));
    list.forEach((n, i) => (n.row = i));
  };
  for (let k = 0; k < layers; k++) byLayer(k).forEach((n, i) => (n.row = i));
  const forward = wires.filter((w) => !w.back);
  const mean = (xs: number[]) => (xs.length ? xs.reduce((a, b) => a + b, 0) / xs.length : NaN);
  const rowOf = (id: string) => nodes.get(id)?.row ?? 0;
  const portFrac = (w: Wire) => w.port / ((nodes.get(w.to)?.ports ?? 1) + 1);
  const fromPreds = (n: BlockNode) => mean(forward.filter((w) => w.to === n.id).map((w) => rowOf(w.from)));
  const fromSuccs = (n: BlockNode) => mean(forward.filter((w) => w.from === n.id).map((w) => rowOf(w.to) + portFrac(w)));
  // The main chain (back from the first output, deepest feeder first, the
  // lowest port on ties) stays on the top row.
  const chain = new Set<string>();
  let cur = order.find((n) => n.kind === "output");
  while (cur && !chain.has(cur.id)) {
    chain.add(cur.id);
    const id: string = cur.id;
    const feeders = forward
      .filter((w) => w.to === id)
      .sort((a, b) => (nodes.get(b.from)?.layer ?? 0) - (nodes.get(a.from)?.layer ?? 0) || a.port - b.port);
    cur = feeders[0] ? nodes.get(feeders[0].from) : undefined;
  }
  const top = (key: (n: BlockNode) => number) => (n: BlockNode) => (chain.has(n.id) ? -1 : key(n));
  for (let k = 1; k < layers; k++) place(k, top(fromPreds));
  place(0, top(fromSuccs));
  for (let k = 1; k < layers; k++) place(k, top(fromPreds));
  const rows = Math.max(1, ...Array.from({ length: layers }, (_, k) => byLayer(k).length));
  return { nodes: order, wires, layers, rows };
}

/** Transfer function of a block in the usual notation. */
export function blockFormula(b: BlockSpec): string {
  const p = b.params ?? {};
  const k = p.k ? "K" : "";
  switch (b.type) {
    case "gain":
      return "K";
    case "sum":
      return "Σ";
    case "mult":
      return "×";
    case "div":
      return "÷";
    case "lag":
      return `${k || "1"}/(1+sT)`;
    case "lead_lag":
      return `${k}(1+sT1)/(1+sT2)`;
    case "washout":
      return `${k ? "sK" : "sT"}/(1+sT)`;
    case "integrator":
      return p.t ? `${k || "1"}/(sT)` : `${k || "1"}/s`;
    case "pi":
      return "Kp + Ki/s";
    case "pid":
      return "Kp + Ki/s + sKd";
    case "limiter":
      return "limit";
    case "rate_limiter":
      return "d/dt limit";
    case "deadband":
      return "dead band";
    case "delay":
      return "e^(−sT)";
    default:
      return b.label ?? b.type;
  }
}

type Values = Record<string, JsonValue | undefined>;

/** A point of REEC_D's VDL tables: `vq3` is the third value of `vq`. */
const VDL_POINT = /^(vq|iq|vp|ip)([1-9]|10)$/;

/**
 * Point `name` of a VDL table given as arrays (`vq` / `iq`, `vp` / `ip`),
 * padded as the engine does: missing points continue the last one flat, x
 * one p.u. apart; an empty table is flat at 99 p.u.
 */
function vdlPoint(name: string, element: Element | undefined): number | undefined {
  const m = VDL_POINT.exec(name);
  if (!m?.[1]) return undefined;
  const axis = m[1][1] ?? "";
  const xs = element?.[`v${axis}`];
  const ys = element?.[`i${axis}`];
  if (!Array.isArray(xs) && !Array.isArray(ys)) return undefined;
  const k = Number(m[2]) - 1;
  const n = Math.min(Array.isArray(xs) ? xs.length : 0, Array.isArray(ys) ? ys.length : 0);
  const isY = m[1].startsWith("i");
  if (n === 0) return isY ? 99 : k;
  const v = ((isY ? ys : xs) as JsonValue[])[Math.min(k, n - 1)];
  if (typeof v !== "number") return undefined;
  return isY ? v : v + Math.max(0, k - n + 1);
}

function valueOf(name: string, element: Element | undefined, defaults: Values): JsonValue | undefined {
  return element?.[name] ?? defaults[name] ?? vdlPoint(name, element);
}

function numberOf(name: string, element: Element | undefined, defaults: Values): number | undefined {
  if (/^\d/.test(name)) return Number(name);
  const v = valueOf(name, element, defaults);
  return typeof v === "number" ? v : undefined;
}

/**
 * Value of a display expression "=-a", "=a*b", "=1/r" (products and
 * quotients of fields and numbers, optional leading minus); undefined
 * when it is anything else or a field has no value.
 */
export function evalExpression(expr: string, element: Element | undefined, defaults: Values): number | undefined {
  const m = /^=\s*(-?)\s*([\w.]+(?:\s*[*/]\s*[\w.]+)*)\s*$/.exec(expr);
  if (!m?.[2]) return undefined;
  const parts = m[2].split(/\s*([*/])\s*/);
  let acc = numberOf(parts[0] ?? "", element, defaults);
  for (let i = 1; i + 1 < parts.length && acc !== undefined; i += 2) {
    const v = numberOf(parts[i + 1] ?? "", element, defaults);
    acc = v === undefined ? undefined : parts[i] === "*" ? acc * v : acc / v;
  }
  return acc === undefined || !Number.isFinite(acc) ? undefined : m[1] ? -acc : acc;
}

const fmt = (v: number) => String(Number(v.toPrecision(4)));

/** Value text of a block parameter: the field's value (or default), an evaluated "=expr", or "—". */
export function paramValue(ref: string, element: Element | undefined, defaults: Values): string {
  if (ref.startsWith("=")) {
    const v = evalExpression(ref, element, defaults);
    return v === undefined ? ref.slice(1) : `${fmt(v)} (${ref.slice(1)})`;
  }
  if (/^-?\d/.test(ref)) return ref;
  const v = valueOf(ref, element, defaults);
  return v === undefined || v === null ? "—" : String(v);
}

/** Parameter / limit names a graph uses that the model has no field for. */
export function unknownParams(g: BlockGraph, fields: string[]): string[] {
  const have = new Set(fields);
  const known = (r: string) => have.has(r) || have.has(VDL_POINT.exec(r)?.[1] ?? "");
  const bad = new Set<string>();
  for (const b of g.blocks) {
    const refs = [...Object.values(b.params ?? {}), b.limits?.min, b.limits?.max];
    for (const r of refs) if (r && !r.startsWith("=") && !/^-?\d/.test(r) && !known(r)) bad.add(r);
  }
  return [...bad];
}

/**
 * Where each input of a summing junction meets the circle [degrees, 0 =
 * right, 90 = top]: the input coming from the sum's own row enters from
 * the left, the ones from above at 135° / 90°, from below (and feedback,
 * which runs below the diagram) at 225° / 270°, nearest first, so wires
 * do not cross.  More than two on a side: evenly spread by row.
 */
export function sumAngles(l: BlockLayout, sumId: string): Map<number, number> {
  const sum = l.nodes.find((n) => n.id === sumId);
  const rowOf = new Map(l.nodes.map((n) => [n.id, n.row]));
  const into = l.wires
    .filter((w) => w.to === sumId)
    .map((w) => ({ port: w.port, key: w.back ? Number.POSITIVE_INFINITY : (rowOf.get(w.from) ?? 0) + w.port * 1e-3 }))
    .sort((a, b) => a.key - b.key || a.port - b.port);
  const out = new Map<number, number>();
  if (!sum || !into.length) return out;
  let c = 0;
  into.forEach((e, i) => {
    if (Math.abs(e.key - sum.row) < Math.abs((into[c]?.key ?? 0) - sum.row)) c = i;
  });
  const above = into.slice(0, c).reverse();
  const below = into.slice(c + 1);
  if (above.length > 2 || below.length > 2) {
    into.forEach((e, i) => out.set(e.port, 90 + (180 * (i + 1)) / (into.length + 1)));
    return out;
  }
  const centre = into[c];
  if (centre) out.set(centre.port, 180);
  above.forEach((e, i) => out.set(e.port, [135, 90][i] ?? 90));
  below.forEach((e, i) => out.set(e.port, [225, 270][i] ?? 270));
  return out;
}
