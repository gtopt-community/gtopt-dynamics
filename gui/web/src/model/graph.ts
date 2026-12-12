// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Graph of a focus view (pure): nodes and edges before layout. */

import { items, label, neighbourhood, refId } from "./case";
import type { Document, Element } from "../schema/types";

export type NodeKind = "bus" | "generator" | "demand" | "stub";

export interface GNode {
  id: string;
  kind: NodeKind;
  label: string;
  sub: string;
  ref: string | null;
  width: number;
  height: number;
}

export interface GEdge {
  id: string;
  source: string;
  target: string;
  label: string;
  ref: string | null;
  /** hover text: kind and electrical data */
  info: string;
}

export interface Graph {
  nodes: GNode[];
  edges: GEdge[];
}

const SIZE: Record<NodeKind, [number, number]> = {
  bus: [132, 34],
  generator: [92, 40],
  demand: [92, 40],
  stub: [96, 26],
};

const node = (id: string, kind: NodeKind, text: string, sub: string, ref: string | null): GNode => ({
  id,
  kind,
  label: text,
  sub,
  ref,
  width: SIZE[kind][0],
  height: SIZE[kind][1],
});

/** Buses within k hops of the seeds, their injections, lines, and stubs to the rest. */
export function neighbourhoodGraph(network: Document, seeds: number[], k: number): Graph {
  const inside = neighbourhood(network, seeds, k);
  const nodes: GNode[] = [];
  const edges: GEdge[] = [];
  const busName = new Map<number, string>();
  items(network, "bus_array").forEach((b, index) => {
    if (typeof b.uid !== "number") return;
    busName.set(b.uid, label(b));
    if (!inside.has(b.uid)) return;
    const kv = b.voltage !== undefined ? `${String(b.voltage)} kV` : "";
    const sub = [kv, typeof b.type === "string" ? b.type.toUpperCase() : ""].filter(Boolean).join(" · ");
    nodes.push(node(`b${b.uid}`, "bus", label(b), sub, refId({ doc: "network", key: "bus_array", index })));
  });
  for (const [key, kind, unitField] of [
    ["generator_array", "generator", "pgen"],
    ["demand_array", "demand", "p"],
  ] as const) {
    items(network, key).forEach((e, index) => {
      if (typeof e.bus !== "number" || !inside.has(e.bus)) return;
      const id = `${kind[0]}${String(e.uid ?? index)}`;
      const p = e[unitField];
      nodes.push(node(id, kind, label(e), p !== undefined ? `${String(p)} MW` : "", refId({ doc: "network", key, index })));
      edges.push({
        id: `e-${id}`,
        source: kind === "generator" ? id : `b${e.bus}`,
        target: kind === "generator" ? `b${e.bus}` : id,
        label: "",
        ref: null,
        info: "",
      });
    });
  }
  const kv = new Map<number, number>();
  for (const b of items(network, "bus_array")) {
    if (typeof b.uid === "number" && typeof b.voltage === "number") kv.set(b.uid, b.voltage);
  }
  items(network, "line_array").forEach((l, index) => {
    const a = l.bus_a;
    const b = l.bus_b;
    if (typeof a !== "number" || typeof b !== "number") return;
    const ia = inside.has(a);
    const ib = inside.has(b);
    if (!ia && !ib) return;
    const ref = refId({ doc: "network", key: "line_array", index });
    const id = `l${String(l.uid ?? index)}`;
    const info = branchInfo(l, kv.get(a), kv.get(b));
    if (ia && ib) {
      edges.push({ id, source: `b${a}`, target: `b${b}`, label: label(l), ref, info });
      return;
    }
    const [from, far] = ia ? [a, b] : [b, a];
    const stub = `s${id}`;
    nodes.push(node(stub, "stub", `→ ${busName.get(far) ?? String(far)}`, label(l), ref));
    edges.push({ id, source: `b${from}`, target: stub, label: "", ref, info });
  });
  return { nodes, edges };
}

const num = (v: unknown) => (typeof v === "number" ? String(v) : null);

/** "transformer 20/230 kV · x 0.15 p.u. · tap 1.0" style summary of a branch. */
export function branchInfo(l: Element, kvA?: number, kvB?: number): string {
  const transformer = l.tap !== undefined || l.shift !== undefined || (kvA !== undefined && kvB !== undefined && kvA !== kvB);
  const parts = [transformer ? "transformer" : "line"];
  if (kvA !== undefined && kvB !== undefined) parts[0] += kvA === kvB ? ` ${kvA} kV` : ` ${kvA}/${kvB} kV`;
  for (const [f, unit] of [
    ["r", "p.u."],
    ["x", "p.u."],
    ["b", "p.u."],
    ["tap", ""],
    ["shift", "deg"],
    ["rating", "MVA"],
  ] as const) {
    const v = num(l[f]);
    if (v !== null) parts.push(`${f} ${v}${unit ? ` ${unit}` : ""}`);
  }
  if (l.active === false) parts.push("out of service");
  return parts.join(" · ");
}
