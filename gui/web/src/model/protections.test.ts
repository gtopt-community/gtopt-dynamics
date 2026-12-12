// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import type { FrequencyMetric } from "../api";
import type { Element } from "../schema/types";
import {
  actingEvents,
  conditionText,
  edacTable,
  eventKind,
  frequencySummary,
  hasProtections,
  isProtectionKey,
  overridesOf,
  shedDemands,
  timingText,
} from "./protections";

const net = {
  demand_array: [
    { uid: 1, name: "L1", bus: 7, p: 967 },
    { uid: 2, name: "L2", bus: 9, p: 1767 },
  ],
};
const edac = (uid: number, demand: number | null, stage: number, extra = {}): Element => ({
  uid,
  name: `E${uid}`,
  scheme: "edac",
  stage,
  ...(demand === null ? {} : { demand }),
  f_hz: 49.3,
  delay: 0.1,
  breaker_time: 0.08,
  shed_fraction: 0.05,
  ...extra,
});

describe("protection records", () => {
  it("knows the protection arrays", () => {
    expect(isProtectionKey("edac_array")).toBe(true);
    expect(isProtectionKey("sexs_array")).toBe(false);
    expect(hasProtections({ edac_array: [] })).toBe(false);
    expect(hasProtections({ frequency_meter_array: [{ uid: 1 }] })).toBe(true);
  });

  it("describes conditions and timing", () => {
    expect(conditionText({ f_hz: 49.5, rocof_hz_s: -0.6 })).toBe("f < 49.5 Hz and df/dt < −0.6 Hz/s");
    expect(conditionText({ f_hz: 51.5, f_mode: "over" })).toBe("f > 51.5 Hz");
    expect(conditionText({ v_pu: 0.8 })).toBe("v < 0.8 p.u.");
    expect(conditionText({ p_mw: 400, trigger: "line_flow" })).toBe("|P| > 400 MW");
    expect(conditionText({ trigger: "line_open" })).toBe("line opens");
    expect(conditionText({})).toBe("—");
    expect(timingText({ delay: 0.1, breaker_time: 0.08 })).toBe("0.1 s + 0.08 s");
    expect(timingText({})).toBe("0 s");
  });

  it("builds the stages × demands table", () => {
    const dyn = {
      edac_array: [
        edac(1, 1, 1),
        edac(2, 1, 2, { f_hz: 49.1 }),
        edac(5, 2, 1),
        edac(6, 2, 2, { f_hz: 49.0 }),
        edac(9, null, 1, { bus: 7 }),
      ],
    };
    const t = edacTable(dyn, net);
    expect(t.demands.map((d) => d.name)).toEqual(["L1", "L2"]);
    expect(t.rows.map((r) => r.stage)).toEqual([1, 2]);
    expect(t.rows[0]?.mw).toBeCloseTo(0.05 * (967 + 1767));
    expect(t.rows[0]?.mixed).toBe(false);
    expect(t.rows[1]?.mixed).toBe(true);
    expect(t.rows[0]?.cells.get(2)).toEqual({ index: 2, fraction: 0.05 });
    expect(t.byBus).toEqual([4]);
    expect(edacTable({ edac_array: [edac(1, 3, 1)] }, net).demands[0]?.name).toBe("demand 3");
  });

  it("collects the shed demands and the overrides of a record", () => {
    const dyn = {
      edac_array: [edac(1, 1, 1)],
      frequency_relay_array: [{ uid: 1, shed_demand: [2, 3] }],
      voltage_relay_array: [{ uid: 1 }],
    };
    expect([...shedDemands(dyn)].sort()).toEqual([1, 2, 3]);
    const ov = [
      { uid: 1, array: "edac_array", record: 1, field: "f_hz", value: 49.4 },
      { uid: 2, array: "edac_array", record: 2, field: "f_hz", value: 49.2 },
    ];
    expect([...overridesOf(ov, "edac_array", 1).keys()]).toEqual(["f_hz"]);
    expect(overridesOf(undefined, "edac_array", 1).size).toBe(0);
  });
});

const metric = (signal: string, nadir: number, rocof: number, qss: number): FrequencyMetric => ({
  signal,
  f0_hz: 50,
  nadir_hz: nadir,
  t_nadir_s: 3,
  zenith_hz: 50,
  t_zenith_s: 0,
  rocof_hz_s: rocof,
  t_rocof_s: 1.5,
  f_qss_hz: qss,
});

describe("protection results", () => {
  it("summarises the meters, not the machine speeds", () => {
    const s = frequencySummary(
      [metric("fm_B7.f", 49.4, -0.5, 49.6), metric("fm_B9.f", 49.29, -0.8, 49.54), metric("G2.dw", 49.0, -2, 49.5)],
      [
        { stage: 1, shed_mw: 136.7, t_first_s: 2.97, t_last_s: 3.18, operations: 2 },
        { stage: 4, shed_mw: 48.35, t_first_s: 1.54, t_last_s: 1.54, operations: 1 },
      ],
    );
    expect(s.nadir?.signal).toBe("fm_B9.f");
    expect(s.rocof?.rocof_hz_s).toBe(-0.8);
    expect(s.final?.f_qss_hz).toBe(49.54);
    expect(s.shedMw).toBeCloseTo(185.05);
    expect(frequencySummary([metric("G2.dw", 49, -2, 49.5)], []).nadir?.signal).toBe("G2.dw");
    expect(frequencySummary([], []).nadir).toBeNull();
  });

  it("classifies the event log", () => {
    expect(eventKind("shed_load")).toBe("load");
    expect(eventKind("trip_generator")).toBe("generation");
    expect(eventKind("pickup")).toBe("relay");
    expect(eventKind("open_branch")).toBe("switch");
    expect(eventKind("something_new")).toBe("switch");
    const ev = (action: string) => ({ t_s: 1, device: "d", stage: 1, action, target: "", amount_mw: 0, detail: "" });
    expect(actingEvents([ev("pickup"), ev("reset"), ev("shed_load")]).map((e) => e.action)).toEqual(["shed_load"]);
  });
});
