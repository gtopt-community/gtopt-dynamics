// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Which trajectory column carries each node and wire of a block diagram,
 * so a run's values can be shown on the drawing.  Columns are
 * "<element name>.<variable>" (engine states of a device, machine
 * delta / dw, derived bus vm); a signal with no column stays blank.
 */

import type { BlockGraph, BlockSignal } from "../schema/types";
import type { Wire } from "./blocks";

export interface SignalContext {
  /** device (controller) element name, e.g. "G1.avr" */
  device: string;
  /** generator name, e.g. "G1" (machine columns) */
  generator: string;
  /** name of the generator's bus (terminal voltage) */
  bus: string | null;
  /** device name per role of the same plant, e.g. { pss: "G1.pss" } */
  slots: Record<string, string>;
}

/** Column of an input signal's source, if the output has one. */
export function sourceColumn(sig: BlockSignal, ctx: SignalContext, chosen?: string): string | null {
  const src = sig.select && sig.choices && chosen !== undefined ? sig.choices[chosen] : sig.source;
  if (!src) return null;
  const [scope, a, b] = src.split(".");
  if (scope === "machine") {
    if (a === "dw" || a === "delta") return `${ctx.generator}.${a}`;
    if (a === "vt") return ctx.bus ? `${ctx.bus}.vm` : null;
    if (a === "efd") return ctx.slots.exciter ? `${ctx.slots.exciter}.efd` : null;
    if (a === "pm") return ctx.slots.governor ? `${ctx.slots.governor}.pm` : null;
    // pe, pacc, ifd, vt_re/vt_im, it_re/it_im: machine outputs "<gen>.<name>"
    // (blank until the engine writes them: only existing columns are fetched)
    return a ? `${ctx.generator}.${a}` : null;
  }
  if (scope === "slot" && a && b) return ctx.slots[a] ? `${ctx.slots[a]}.${b}` : null;
  if (scope === "bus" && (a === "vm" || a === "f")) return ctx.bus ? `${ctx.bus}.${a}` : null;
  return null;
}

export interface SignalColumns {
  /** node id -> column (inputs: their source, blocks: their state, outputs: device.output) */
  nodes: Map<string, string>;
  /** wire key (`wireKey`) -> column */
  wires: Map<string, string>;
}

export const wireKey = (w: Pick<Wire, "from" | "to" | "port">) => `${w.from}->${w.to}:${w.port}`;

export function signalColumns(
  g: BlockGraph,
  wires: Wire[],
  ctx: SignalContext,
  values: Record<string, unknown> = {},
): SignalColumns {
  const nodes = new Map<string, string>();
  for (const s of g.inputs) {
    const chosen = s.select ? String(values[s.select] ?? "") : undefined;
    const c = sourceColumn(s, ctx, chosen);
    if (c) nodes.set(s.id, c);
  }
  for (const b of g.blocks) if (b.state) nodes.set(b.id, `${ctx.device}.${b.state}`);
  for (const s of g.outputs) nodes.set(s.id, `${ctx.device}.${s.id}`);
  const out = new Map<string, string>();
  for (const w of wires) {
    const edge = g.edges.find((e) => e.from.split(".")[0] === w.from && e.to.startsWith(w.to) && (e.state ?? null) !== null);
    const c = edge?.state ? `${ctx.device}.${edge.state}` : nodes.get(w.from);
    if (c) out.set(wireKey(w), c);
  }
  return { nodes, wires: out };
}
