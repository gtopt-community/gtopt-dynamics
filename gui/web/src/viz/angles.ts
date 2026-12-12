// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Rotor-angle references.  Absolute angles of all machines drift together
 * after a disturbance (the system frequency moves); the swing that
 * matters is relative: to the centre of inertia (H·S weighted mean) or
 * to one reference machine.
 */

import { arrayModels } from "../schema/form";
import type { Document, DocumentSchema } from "../schema/types";

export type AngleMode = { kind: "coi" } | { kind: "machine"; ref: string } | { kind: "absolute" };

/** H · S_base per generator name, from the machine models of the dynamic document. */
export function inertiaWeights(network: Document, dynamic: Document, schema: DocumentSchema): Map<string, number> {
  const genName = new Map<number, string>();
  const gens = network.generator_array;
  if (Array.isArray(gens)) {
    for (const g of gens) if (typeof g.uid === "number") genName.set(g.uid, String(g.name ?? g.uid));
  }
  const out = new Map<string, number>();
  for (const m of arrayModels(schema, "machine")) {
    const list = dynamic[m["x-key"]];
    if (!Array.isArray(list)) continue;
    for (const e of list) {
      const name = typeof e.generator === "number" ? genName.get(e.generator) : undefined;
      if (!name) continue;
      const h = typeof e.h === "number" && e.h > 0 ? e.h : 1;
      const s = typeof e.mbase === "number" && e.mbase > 0 ? e.mbase : 1;
      out.set(name, h * s);
    }
  }
  return out;
}

/** Element of an angle column ("G1.delta" -> "G1"). */
export const angleElement = (column: string) => column.slice(0, column.lastIndexOf("."));

/**
 * Angles relative to the mode's reference, sample by sample.  `angles`
 * holds every machine's angle column (all are needed for the COI even
 * when only some are drawn).  Machines without a weight count with 1.
 */
export function relativeAngles(
  angles: Map<string, ArrayLike<number>>,
  weights: Map<string, number>,
  mode: AngleMode,
): Map<string, Float64Array> {
  const out = new Map<string, Float64Array>();
  const cols = [...angles.entries()];
  const n = Math.min(...cols.map(([, v]) => v.length));
  if (!cols.length || !Number.isFinite(n)) return out;
  const ref = new Float64Array(n);
  if (mode.kind === "coi") {
    let total = 0;
    for (const [name, v] of cols) {
      const w = weights.get(angleElement(name)) ?? 1;
      total += w;
      for (let i = 0; i < n; i++) ref[i] = (ref[i] ?? 0) + w * (v[i] ?? 0);
    }
    for (let i = 0; i < n; i++) ref[i] = (ref[i] ?? 0) / total;
  } else if (mode.kind === "machine") {
    const v = angles.get(mode.ref);
    if (v) for (let i = 0; i < n; i++) ref[i] = v[i] ?? 0;
  }
  for (const [name, v] of cols) {
    const r = new Float64Array(n);
    for (let i = 0; i < n; i++) r[i] = (v[i] ?? 0) - (ref[i] ?? 0);
    out.set(name, r);
  }
  return out;
}

export function angleAxisLabel(unit: string, mode: AngleMode): string {
  if (mode.kind === "coi") return `${unit}, relative to COI`;
  if (mode.kind === "machine") return `${unit}, relative to ${angleElement(mode.ref)}`;
  return `${unit}, absolute`;
}

/** |V| band for colouring buses: diverging around 1 p.u. */
export type VoltageBand = "low2" | "low1" | "normal" | "high1" | "high2";

export function voltageBand(vm: number): VoltageBand {
  if (vm < 0.9) return "low2";
  if (vm < 0.95) return "low1";
  if (vm <= 1.05) return "normal";
  if (vm <= 1.1) return "high1";
  return "high2";
}
