// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import { assignSlots, groupByUnit, valueAt } from "./palette";
import { tickLabel } from "./status";

describe("chart helpers", () => {
  it("keeps slots of surviving series", () => {
    const a = assignSlots(new Map(), ["x", "y", "z"]);
    expect([...a.values()]).toEqual([0, 1, 2]);
    const b = assignSlots(a, ["z", "w"]);
    expect(b.get("z")).toBe(2);
    expect(b.get("w")).toBe(0);
  });

  it("groups by unit", () => {
    const g = groupByUnit([
      { name: "a", unit: "p.u." },
      { name: "b", unit: "deg" },
      { name: "c", unit: "p.u." },
      { name: "d" },
    ]);
    expect(g.map(([u, cs]) => [u, cs.map((c) => c.name)])).toEqual([
      ["p.u.", ["a", "c"]],
      ["deg", ["b"]],
      ["value", ["d"]],
    ]);
  });

  it("interpolates", () => {
    const t = [0, 1, 2, 4];
    const y = [0, 10, 20, 0];
    expect(valueAt(t, y, -1)).toBe(0);
    expect(valueAt(t, y, 0.5)).toBe(5);
    expect(valueAt(t, y, 3)).toBe(10);
    expect(valueAt(t, y, 9)).toBe(0);
    expect(valueAt([], [], 1)).toBeNull();
  });
});

describe("tick labels", () => {
  it("drops -0 and keeps small ticks readable", () => {
    expect(tickLabel(-1e-17)).toBe("0");
    expect(tickLabel(0.0025)).toBe("0.0025");
    expect(tickLabel(-0.0002)).toBe("−2.0e−4");
    expect(tickLabel(123456)).toBe("1.2e+5");
  });
});
