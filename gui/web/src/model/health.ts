// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Health of plants and zones: three steps each, on the verdict status
 * scale.  Plants: inputs validated, initialised in equilibrium (last
 * run), quick test passed (last run with a disturbance).  Zones: inputs
 * validated, final voltages, plants inside passed.  A run whose inputs
 * are not the current ones says so instead of judging.
 */

import type { DiagramIndex, RunHealth, VerdictStatus } from "../api";
import type { Document, Issue } from "../schema/types";
import { items, type Plant, refId } from "./case";

export interface Step {
  id: string;
  label: string;
  status: VerdictStatus;
  detail: string;
}

const RANK: Record<VerdictStatus, number> = { info: 0, good: 1, warning: 2, serious: 3, critical: 4 };

export function worstOf(list: VerdictStatus[]): VerdictStatus {
  return list.reduce<VerdictStatus>((a, b) => (RANK[b] > RANK[a] ? b : a), "info");
}

/** Steps that passed (status good). */
export const score = (steps: Step[]) => steps.filter((s) => s.status === "good").length;

function validated(ids: string[], byElement: Map<string, Issue[]>, extra?: string): Step {
  const found = ids.flatMap((id) => byElement.get(id) ?? []);
  const errors = found.filter((i) => i.severity === "error").length;
  if (errors) return { id: "validated", label: "Validated", status: "critical", detail: `${errors} input error${errors > 1 ? "s" : ""}` };
  if (extra) return { id: "validated", label: "Validated", status: "serious", detail: extra };
  if (found.length) return { id: "validated", label: "Validated", status: "warning", detail: `${found.length} warning${found.length > 1 ? "s" : ""}` };
  return { id: "validated", label: "Validated", status: "good", detail: "inputs pass the checks" };
}

/** Why a run cannot judge the current inputs (null when it can). */
function runGap(health: RunHealth | null, stale: boolean): string | null {
  if (!health) return "no finished run yet";
  if (stale || !health.current) return "inputs changed since the last run: run again";
  return null;
}

export function plantSteps(plant: Plant, byElement: Map<string, Issue[]>, health: RunHealth | null, stale: boolean): Step[] {
  const ids = [plant.generator, ...plant.devices.map((d) => d.ref)].map(refId);
  const hasMachine = plant.devices.some((d) => d.role === "machine");
  const steps: Step[] = [validated(ids, byElement, hasMachine ? undefined : "no machine model")];
  const gap = runGap(health, stale);
  const m = health?.machines[plant.name];
  if (gap || !m) {
    const detail = gap ?? "the run has no rotor angle for this machine";
    steps.push({ id: "initialised", label: "Initialised", status: "info", detail });
    steps.push({ id: "tested", label: "Quick test", status: "info", detail });
    return steps;
  }
  steps.push({ id: "initialised", label: "Initialised", status: m.init.status, detail: m.init.detail });
  steps.push({ id: "tested", label: "Quick test", status: m.response.status, detail: m.response.detail });
  return steps;
}

export interface Zone {
  id: string;
  name: string;
  /** bus uids */
  buses: number[];
}

/**
 * Zones: the diagram's substations when the case has GPS, else the
 * islands of equal nominal voltage (buses joined by lines of the same kV;
 * transformers split them).
 */
export function zones(network: Document, diagram: DiagramIndex | null): Zone[] {
  const subs = diagram?.geo?.substations ?? [];
  if (subs.length) return subs.map((s, i) => ({ id: `sub-${i}`, name: s.name, buses: s.buses }));
  const buses = items(network, "bus_array");
  const kv = new Map<number, unknown>(buses.map((b) => [Number(b.uid), b.voltage]));
  const parent = new Map<number, number>(buses.map((b) => [Number(b.uid), Number(b.uid)]));
  const find = (x: number): number => {
    let r = x;
    while (parent.get(r) !== r) r = parent.get(r) ?? r;
    return r;
  };
  for (const l of items(network, "line_array")) {
    const a = Number(l.bus_a);
    const b = Number(l.bus_b);
    if (!parent.has(a) || !parent.has(b) || kv.get(a) !== kv.get(b)) continue;
    parent.set(find(a), find(b));
  }
  const groups = new Map<number, number[]>();
  for (const b of buses) {
    const u = Number(b.uid);
    const r = find(u);
    groups.set(r, [...(groups.get(r) ?? []), u]);
  }
  const name = (u: number) => String(buses.find((b) => Number(b.uid) === u)?.name ?? u);
  return [...groups.values()]
    .sort((x, y) => y.length - x.length || (x[0] ?? 0) - (y[0] ?? 0))
    .map((members, i) => {
      const v = kv.get(members[0] ?? -1);
      const kvText = typeof v === "number" ? `${v} kV` : "zone";
      const span = members.length > 1 ? `${name(members[0] ?? 0)}…${name(members[members.length - 1] ?? 0)} (${members.length} buses)` : name(members[0] ?? 0);
      return { id: `zone-${i}`, name: `${kvText} · ${span}`, buses: members };
    });
}

export function zoneSteps(
  zone: Zone,
  network: Document,
  byElement: Map<string, Issue[]>,
  health: RunHealth | null,
  stale: boolean,
  plantStatus: Map<number, VerdictStatus>,
): Step[] {
  const inZone = new Set(zone.buses);
  const ids: string[] = [];
  const names: string[] = [];
  for (const [key, field] of [
    ["bus_array", "uid"],
    ["demand_array", "bus"],
    ["line_array", "bus_a"],
  ] as const) {
    items(network, key).forEach((e, index) => {
      if (inZone.has(Number(e[field])) || (key === "line_array" && inZone.has(Number(e.bus_b)))) ids.push(refId({ doc: "network", key, index }));
      if (key === "bus_array" && inZone.has(Number(e.uid))) names.push(String(e.name ?? e.uid));
    });
  }
  const steps: Step[] = [validated(ids, byElement)];
  const gap = runGap(health, stale);
  if (gap || !health) {
    steps.push({ id: "voltage", label: "Voltages", status: "info", detail: gap ?? "" });
  } else {
    const checks = names.map((n) => health.buses[n]).filter((c) => c !== undefined);
    const st = worstOf(checks.map((c) => c.status));
    const low = checks.reduce<number | null>((m, c) => (c.value !== null && c.value !== undefined && (m === null || Math.abs(c.value - 1) > Math.abs(m - 1)) ? c.value : m), null);
    steps.push({ id: "voltage", label: "Voltages", status: st, detail: low === null ? "no voltages in the run" : `worst final |V| ${low.toFixed(3)} p.u.` });
  }
  const plantsHere = [...plantStatus.entries()].filter(([bus]) => inZone.has(bus)).map(([, s]) => s);
  steps.push(
    plantsHere.length
      ? { id: "plants", label: "Plants", status: worstOf(plantsHere), detail: `${plantsHere.length} plant${plantsHere.length > 1 ? "s" : ""}, worst quick test` }
      : { id: "plants", label: "Plants", status: "info", detail: "no plant in this zone" },
  );
  return steps;
}
