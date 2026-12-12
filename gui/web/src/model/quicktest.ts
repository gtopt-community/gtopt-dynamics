// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Quick tests: event sequences for the usual first checks of a case
 * (bolted fault cleared after a few cycles, optionally opening a line;
 * line trip; load step).  Pure: they return event members, the store
 * adds them (uids come from newElement).
 */

import type { Element } from "../schema/types";

export type QuickTest = "fault" | "fault_trip" | "line_trip" | "load_step";

export interface QuickTestInput {
  kind: QuickTest;
  /** start of the disturbance [s] */
  time: number;
  /** bus uid (fault, load step) */
  bus?: number;
  busName?: string;
  /** branch uid (line trip, fault with trip) */
  line?: number;
  lineName?: string;
  /** fault duration [s] */
  clear?: number;
  /** load step conductance [p.u. on the system base] */
  g?: number;
}

/** Bolted fault conductance [p.u.] (the engine's own convention). */
export const BOLTED_G = 1e6;

const round = (t: number) => Math.round(t * 1e6) / 1e6;

/** Events of a quick test, or an error message when an input is missing. */
export function quickTestEvents(q: QuickTestInput): Element[] | string {
  if (!(q.time >= 0)) return "start time must be ≥ 0 s";
  const needBus = q.kind === "fault" || q.kind === "fault_trip" || q.kind === "load_step";
  const needLine = q.kind === "line_trip" || q.kind === "fault_trip";
  if (needBus && q.bus === undefined) return "select a bus";
  if (needLine && q.line === undefined) return "select a line";
  const bus = q.busName ?? String(q.bus);
  const line = q.lineName ?? String(q.line);
  switch (q.kind) {
    case "fault":
    case "fault_trip": {
      const clear = q.clear ?? 0.1;
      if (!(clear > 0)) return "clearing time must be > 0 s";
      const t1 = round(q.time + clear);
      const out: Element[] = [
        { name: `fault_${bus}`, time: q.time, type: "bus_fault", bus: q.bus ?? 0, g: BOLTED_G },
        { name: `clear_${bus}`, time: t1, type: "clear_fault", bus: q.bus ?? 0 },
      ];
      if (q.kind === "fault_trip") out.push({ name: `open_${line}`, time: t1, type: "line_trip", line: q.line ?? 0 });
      return out;
    }
    case "line_trip":
      return [{ name: `trip_${line}`, time: q.time, type: "line_trip", line: q.line ?? 0 }];
    case "load_step": {
      const g = q.g ?? 0.1;
      if (!Number.isFinite(g) || g === 0) return "load step must be a non-zero conductance";
      return [{ name: `step_${bus}`, time: q.time, type: "load_step", bus: q.bus ?? 0, g }];
    }
  }
}
