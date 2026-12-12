// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import dynamicSchema from "../schema/__fixtures__/dynamic.schema.json";
import type { DocumentSchema } from "../schema/types";
import { angleAxisLabel, angleElement, inertiaWeights, relativeAngles, voltageBand } from "./angles";

describe("rotor angle references", () => {
  const angles = new Map<string, number[]>([
    ["G1.delta", [1, 2, 3]],
    ["G2.delta", [0, 1, 1]],
  ]);
  const weights = new Map([
    ["G1", 3],
    ["G2", 1],
  ]);

  it("subtracts the inertia-weighted centre", () => {
    const r = relativeAngles(angles, weights, { kind: "coi" });
    // COI = (3 a1 + a2) / 4
    expect([...(r.get("G1.delta") ?? [])]).toEqual([0.25, 0.25, 0.5]);
    expect([...(r.get("G2.delta") ?? [])]).toEqual([-0.75, -0.75, -1.5]);
  });

  it("subtracts a reference machine or nothing", () => {
    const m = relativeAngles(angles, weights, { kind: "machine", ref: "G2.delta" });
    expect([...(m.get("G1.delta") ?? [])]).toEqual([1, 1, 2]);
    expect([...(m.get("G2.delta") ?? [])]).toEqual([0, 0, 0]);
    const a = relativeAngles(angles, weights, { kind: "absolute" });
    expect([...(a.get("G1.delta") ?? [])]).toEqual([1, 2, 3]);
    expect(relativeAngles(new Map(), weights, { kind: "coi" }).size).toBe(0);
  });

  it("weights machines by H times S_base", () => {
    const network = { generator_array: [{ uid: 1, name: "G1" }, { uid: 2, name: "G2" }] };
    const dynamic = {
      sixth_array: [{ uid: 1, generator: 1, h: 6.5, mbase: 900 }],
      gencls_array: [{ uid: 1, generator: 2, h: 0 }, { uid: 2, generator: 9, h: 3 }],
    };
    const w = inertiaWeights(network, dynamic, dynamicSchema as unknown as DocumentSchema);
    expect(w.get("G1")).toBe(5850);
    expect(w.get("G2")).toBe(1);
    expect(w.size).toBe(2);
  });

  it("labels the axis with the mode", () => {
    expect(angleAxisLabel("rad", { kind: "coi" })).toBe("rad, relative to COI");
    expect(angleAxisLabel("rad", { kind: "machine", ref: "G3.delta" })).toBe("rad, relative to G3");
    expect(angleAxisLabel("rad", { kind: "absolute" })).toBe("rad, absolute");
    expect(angleElement("G1.gen.delta")).toBe("G1.gen");
  });

  it("bands bus voltages around 1 p.u.", () => {
    expect([0.85, 0.92, 1, 1.07, 1.2].map(voltageBand)).toEqual(["low2", "low1", "normal", "high1", "high2"]);
  });
});
