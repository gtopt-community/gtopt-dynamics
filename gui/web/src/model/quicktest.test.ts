// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import { BOLTED_G, quickTestEvents } from "./quicktest";

describe("quick tests", () => {
  it("fault cleared after the clearing time", () => {
    expect(quickTestEvents({ kind: "fault", time: 1, bus: 7, busName: "B7", clear: 0.083 })).toEqual([
      { name: "fault_B7", time: 1, type: "bus_fault", bus: 7, g: BOLTED_G },
      { name: "clear_B7", time: 1.083, type: "clear_fault", bus: 7 },
    ]);
  });

  it("fault with a line opened at clearing", () => {
    const ev = quickTestEvents({ kind: "fault_trip", time: 0.5, bus: 7, line: 6, lineName: "L5-7" });
    expect(Array.isArray(ev) && ev.map((e) => [e.type, e.time])).toEqual([
      ["bus_fault", 0.5],
      ["clear_fault", 0.6],
      ["line_trip", 0.6],
    ]);
  });

  it("line trip and load step", () => {
    expect(quickTestEvents({ kind: "line_trip", time: 1, line: 3 })).toEqual([{ name: "trip_3", time: 1, type: "line_trip", line: 3 }]);
    expect(quickTestEvents({ kind: "load_step", time: 2, bus: 4, g: -0.2 })).toEqual([{ name: "step_4", time: 2, type: "load_step", bus: 4, g: -0.2 }]);
  });

  it("explains missing inputs", () => {
    expect(quickTestEvents({ kind: "fault", time: 1 })).toBe("select a bus");
    expect(quickTestEvents({ kind: "fault_trip", time: 1, bus: 1 })).toBe("select a line");
    expect(quickTestEvents({ kind: "line_trip", time: 1 })).toBe("select a line");
    expect(quickTestEvents({ kind: "fault", time: -1, bus: 1 })).toBe("start time must be ≥ 0 s");
    expect(quickTestEvents({ kind: "fault", time: 1, bus: 1, clear: 0 })).toBe("clearing time must be > 0 s");
    expect(quickTestEvents({ kind: "load_step", time: 1, bus: 1, g: 0 })).toMatch(/non-zero/);
  });
});

describe("quick-test horizon", () => {
  it("leaves 10 s after the last event, at least 10 s", async () => {
    const { settleHorizon } = await import("../store");
    expect(settleHorizon(1)).toBe(11);
    expect(settleHorizon(0)).toBe(10);
    expect(settleHorizon(2.05)).toBe(13);
  });
});
