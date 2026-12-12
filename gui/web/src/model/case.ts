// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Case model helpers (pure): element references, plants (a generator and
 * every dynamic device attached to it), topology, k-hop neighbourhoods,
 * issue lookup by element and completeness.
 */

import { arrayModels } from "../schema/form";
import type { Document, DocumentSchema, Element, Issue, ModelSchema, Role } from "../schema/types";

export type DocName = "network" | "dynamic";

/** Address of one element: document, array key and index. */
export interface ElementRef {
  doc: DocName;
  key: string;
  index: number;
}

export const refId = (r: ElementRef) => `${r.doc}:${r.key}/${r.index}`;

export function parseRefId(id: string): ElementRef | null {
  const m = /^(network|dynamic):([^/]+)\/(\d+)$/.exec(id);
  if (!m?.[1] || !m[2] || !m[3]) return null;
  return { doc: m[1] as DocName, key: m[2], index: Number(m[3]) };
}

export function items(doc: Document, key: string): Element[] {
  const v = doc[key];
  return Array.isArray(v) ? v : [];
}

export function elementAt(docs: Record<DocName, Document>, r: ElementRef): Element | undefined {
  return items(docs[r.doc], r.key)[r.index];
}

export const label = (e: Element | undefined, fallback = "?") =>
  e ? String(e.name ?? e.uid ?? fallback) : fallback;

/** A dynamic device attached to an owner (generator or demand). */
export interface Device {
  ref: ElementRef;
  model: ModelSchema;
  role: Role;
}

export interface Plant {
  generator: ElementRef;
  uid: number;
  name: string;
  bus: number | null;
  devices: Device[];
}

/** Roles of the slot frame, in drawing order. */
export const SLOT_ROLES: Role[] = ["machine", "exciter", "pss", "governor", "ibr", "controller"];

export function plants(network: Document, dynamic: Document, schema: DocumentSchema): Plant[] {
  const byGen = new Map<number, Device[]>();
  for (const model of arrayModels(schema)) {
    if (model["x-attach"] !== "generator") continue;
    items(dynamic, model["x-key"]).forEach((e, index) => {
      const g = e.generator;
      if (typeof g !== "number") return;
      const list = byGen.get(g) ?? [];
      list.push({ ref: { doc: "dynamic", key: model["x-key"], index }, model, role: model["x-role"] });
      byGen.set(g, list);
    });
  }
  return items(network, "generator_array").map((g, index) => {
    const uid = typeof g.uid === "number" ? g.uid : -1;
    return {
      generator: { doc: "network", key: "generator_array", index },
      uid,
      name: label(g),
      bus: typeof g.bus === "number" ? g.bus : null,
      devices: byGen.get(uid) ?? [],
    };
  });
}

/** Undirected bus adjacency from the line array (by bus uid). */
export function adjacency(network: Document): Map<number, Set<number>> {
  const adj = new Map<number, Set<number>>();
  for (const b of items(network, "bus_array")) {
    if (typeof b.uid === "number") adj.set(b.uid, new Set());
  }
  for (const l of items(network, "line_array")) {
    const a = l.bus_a;
    const b = l.bus_b;
    if (typeof a !== "number" || typeof b !== "number") continue;
    adj.get(a)?.add(b);
    adj.get(b)?.add(a);
  }
  return adj;
}

/** Buses within k hops of the seeds (breadth first). */
export function neighbourhood(network: Document, seeds: number[], k: number): Set<number> {
  const adj = adjacency(network);
  const seen = new Set(seeds.filter((s) => adj.has(s)));
  let frontier = [...seen];
  for (let hop = 0; hop < k && frontier.length; hop++) {
    const next: number[] = [];
    for (const b of frontier) {
      for (const n of adj.get(b) ?? []) {
        if (!seen.has(n)) {
          seen.add(n);
          next.push(n);
        }
      }
    }
    frontier = next;
  }
  return seen;
}

/** Bus uid an element sits at (bus itself, generator / demand bus, device owner bus). */
export function busOf(docs: Record<DocName, Document>, r: ElementRef): number[] {
  const e = elementAt(docs, r);
  if (!e) return [];
  if (r.key === "bus_array") return typeof e.uid === "number" ? [e.uid] : [];
  if (typeof e.bus_a === "number" && typeof e.bus_b === "number") return [e.bus_a, e.bus_b];
  if (typeof e.bus === "number") return [e.bus];
  for (const [owner, key] of [
    ["generator", "generator_array"],
    ["demand", "demand_array"],
  ] as const) {
    const uid = e[owner];
    if (typeof uid !== "number") continue;
    const o = items(docs.network, key).find((x) => x.uid === uid);
    if (o && typeof o.bus === "number") return [o.bus];
  }
  return [];
}

/** Issues grouped by element ref id ("dynamic:sexs_array/0"), field in `.field`. */
export function issuesByElement(issues: Issue[]): Map<string, Issue[]> {
  const out = new Map<string, Issue[]>();
  for (const issue of issues) {
    const [key, index, field] = issue.path.split("/");
    if (!key || index === undefined || !/^\d+$/.test(index)) continue;
    const id = `${issue.document}:${key}/${index}`;
    const list = out.get(id) ?? [];
    list.push({ ...issue, field: issue.field ?? field ?? null });
    out.set(id, list);
  }
  return out;
}

export interface SearchEntry {
  id: string;
  text: string;
  label: string;
  kind: string;
}

/** One entry per element of both documents (command-palette search). */
export function searchEntries(
  docs: Record<DocName, Document>,
  schemas: Record<DocName, DocumentSchema>,
): SearchEntry[] {
  const out: SearchEntry[] = [];
  for (const doc of ["network", "dynamic"] as const) {
    for (const model of arrayModels(schemas[doc])) {
      items(docs[doc], model["x-key"]).forEach((e, index) => {
        const name = label(e);
        out.push({
          id: refId({ doc, key: model["x-key"], index }),
          label: name,
          kind: model.title,
          text: `${name} ${model.title} ${model["x-role"]} ${String(e.uid ?? "")}`,
        });
      });
    }
  }
  return out;
}
