// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Protection records of the side-car (include/gtopt_stability/protection.hpp):
 * relays, frequency meters and the EDAC / EDAG / ERAG tables, plus the run
 * outputs of `--protection-out`.  The library / override rule is the
 * server's (gui/server/stabgui/protections.py): a changed setting of a
 * library record is saved as an instance override unless the user chose to
 * edit the library.
 */

import type { FrequencyMetric, ProtectionEvent, ProtectionOverride, StageShed } from "../api";
import type { Document, Element } from "../schema/types";
import { items } from "./case";

export const PROTECTION_KEYS = [
  "frequency_meter_array",
  "frequency_relay_array",
  "voltage_relay_array",
  "generator_protection_array",
  "edac_array",
  "edag_array",
] as const;

/** Numeric settings an override may change (ProtectionOverride). */
export const OVERRIDABLE = new Set([
  "f_hz",
  "rocof_hz_s",
  "delay",
  "breaker_time",
  "shed_fraction",
  "v_pu",
  "tf",
  "t_rocof",
  "tms",
  "k",
  "alpha",
  "over_speed_hz",
  "under_speed_hz",
  "pole_slip_deg",
  "efd_max",
  "efd_min",
  "p_mw",
  "fraction",
]);

export const isProtectionKey = (key: string) => (PROTECTION_KEYS as readonly string[]).includes(key);

export const hasProtections = (dyn: Document) => PROTECTION_KEYS.some((k) => items(dyn, k).length > 0);

const num = (v: unknown): number | null => (typeof v === "number" && Number.isFinite(v) ? v : null);
const fmt = (v: number, digits = 2) => String(Number(v.toFixed(digits)));

/** "f < 49.3 Hz and df/dt < −0.6 Hz/s" (an EDAC row or a frequency relay). */
export function conditionText(e: Element): string {
  const over = e.mode === "over" || e.f_mode === "over";
  const parts: string[] = [];
  const f = num(e.f_hz);
  if (f !== null) parts.push(`f ${over ? ">" : "<"} ${fmt(f, 3)} Hz`);
  const r = num(e.rocof_hz_s);
  if (r !== null) parts.push(`df/dt ${r < 0 ? "<" : ">"} ${fmt(r)} Hz/s`.replace("-", "−"));
  const v = num(e.v_pu);
  if (v !== null && v > 0) parts.push(`v ${e.mode === "over" ? ">" : "<"} ${fmt(v, 3)} p.u.`);
  const p = num(e.p_mw);
  if (p !== null) parts.push(`|P| > ${fmt(p, 1)} MW`);
  if (e.trigger === "line_open") parts.push("line opens");
  return parts.join(" and ") || "—";
}

/** "0.1 s + 0.08 s" (intentional delay + breaker). */
export function timingText(e: Element): string {
  const d = num(e.delay) ?? 0;
  const b = num(e.breaker_time) ?? 0;
  return b ? `${fmt(d, 3)} s + ${fmt(b, 3)} s` : `${fmt(d, 3)} s`;
}

export interface StageRow {
  scheme: string;
  stage: number;
  condition: string;
  timing: string;
  /** demand uid -> (record index in edac_array, shed fraction) */
  cells: Map<number, { index: number; fraction: number }>;
  /** shed at the demands' initial P [MW] */
  mw: number;
  /** some row of the stage has another condition or timing */
  mixed: boolean;
}

export interface StageTable {
  demands: { uid: number; name: string; p: number }[];
  rows: StageRow[];
  /** rows that name a bus (every demand of the bus) instead of a demand */
  byBus: number[];
}

/**
 * The EDAC table as stages × demands (one row per scheme and stage, the
 * shed fraction in each cell), ordered by scheme then stage.
 */
export function edacTable(dyn: Document, net: Document): StageTable {
  const demandsByUid = new Map(items(net, "demand_array").map((d) => [num(d.uid) ?? -1, d]));
  const rows = new Map<string, StageRow>();
  const used = new Set<number>();
  const byBus: number[] = [];
  items(dyn, "edac_array").forEach((e, index) => {
    const demand = num(e.demand);
    if (demand === null) {
      byBus.push(index);
      return;
    }
    const scheme = typeof e.scheme === "string" && e.scheme ? e.scheme : "edac";
    const stage = num(e.stage) ?? 1;
    const key = `${scheme}\u0000${String(stage).padStart(6, "0")}`;
    const condition = conditionText(e);
    const timing = timingText(e);
    let row = rows.get(key);
    if (!row) {
      row = { scheme, stage, condition, timing, cells: new Map(), mw: 0, mixed: false };
      rows.set(key, row);
    }
    if (row.condition !== condition || row.timing !== timing) row.mixed = true;
    const fraction = num(e.shed_fraction) ?? 0;
    row.cells.set(demand, { index, fraction });
    row.mw += fraction * (num(demandsByUid.get(demand)?.p) ?? 0);
    used.add(demand);
  });
  const demands = [...used]
    .sort((a, b) => a - b)
    .map((uid) => {
      const d = demandsByUid.get(uid);
      return { uid, name: typeof d?.name === "string" ? d.name : `demand ${uid}`, p: num(d?.p) ?? 0 };
    });
  return { demands, rows: [...rows.entries()].sort(([a], [b]) => a.localeCompare(b)).map(([, r]) => r), byBus };
}

/** Demand uids a protection can shed (EDAC rows and relays' shed_demand). */
export function shedDemands(dyn: Document): Set<number> {
  const out = new Set<number>();
  for (const e of items(dyn, "edac_array")) {
    const d = num(e.demand);
    if (d !== null) out.add(d);
  }
  for (const key of ["frequency_relay_array", "voltage_relay_array"]) {
    for (const e of items(dyn, key)) {
      for (const d of Array.isArray(e.shed_demand) ? e.shed_demand : []) if (typeof d === "number") out.add(d);
    }
  }
  return out;
}

/** Overrides of one record, by field. */
export function overridesOf(overrides: ProtectionOverride[] | undefined, key: string, uid: unknown): Map<string, ProtectionOverride> {
  return new Map((overrides ?? []).filter((o) => o.array === key && o.record === uid).map((o) => [o.field, o]));
}

// ---- run outputs ------------------------------------------------------

export interface FrequencySummary {
  nadir: FrequencyMetric | null;
  rocof: FrequencyMetric | null;
  final: FrequencyMetric | null;
  shedMw: number;
}

/**
 * Headline numbers: the lowest nadir and the steepest RoCoF over the bus
 * meters ("<m>.f"; machine speeds only when there is no meter), the final
 * (quasi-steady-state) frequency of the meter with the lowest nadir, and
 * the MW shed over all stages.
 */
export function frequencySummary(metrics: FrequencyMetric[], shed: StageShed[]): FrequencySummary {
  const meters = metrics.filter((m) => m.signal.endsWith(".f"));
  const pool = meters.length ? meters : metrics;
  const pick = (better: (a: FrequencyMetric, b: FrequencyMetric) => boolean) =>
    pool.reduce<FrequencyMetric | null>((best, m) => (best === null || better(m, best) ? m : best), null);
  const nadir = pick((a, b) => a.nadir_hz < b.nadir_hz);
  const rocof = pick((a, b) => Math.abs(a.rocof_hz_s) > Math.abs(b.rocof_hz_s));
  return { nadir, rocof, final: nadir, shedMw: shed.reduce((s, x) => s + x.shed_mw, 0) };
}

/** The kinds of the event log, each with its timeline lane. */
export const EVENT_KINDS = [
  { kind: "switch", label: "switching", actions: ["open_branch", "close_branch", "island", "island_deenergised", "island_energised"] },
  { kind: "generation", label: "generation", actions: ["trip_generator", "reduce_generation"] },
  { kind: "load", label: "load", actions: ["shed_load", "reconnect_load"] },
  { kind: "relay", label: "relay", actions: ["pickup", "reset", "trip"] },
] as const;

export type EventKind = (typeof EVENT_KINDS)[number]["kind"];

export function eventKind(action: string): EventKind {
  return EVENT_KINDS.find((k) => (k.actions as readonly string[]).includes(action))?.kind ?? "switch";
}

/** Events that act on the system (no relay pickups / resets). */
export const actingEvents = (events: ProtectionEvent[]) => events.filter((e) => e.action !== "pickup" && e.action !== "reset");
