// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import type { CaseLayers, Origin } from "../api";
import { fieldBadge, originOf, plantsOfType, propagateTypeEdit, typeValue } from "./layers";

const typed: Origin = {
  file: "case.dyn.json",
  kind: "instance",
  plant: 1,
  plant_type: "t",
  library: "lib.json",
  role: "exciter",
  fields: { k: "type", te: "override", name: "derived", mbase: "derived" },
};
const c: CaseLayers = {
  layers: [],
  elements: { "dynamic:sexs_array/1": typed },
  fields: {},
  instances: [
    { uid: 1, generator: 1, plant_type: "t" },
    { uid: 2, generator: 2, plant_type: "t" },
    { uid: 3, generator: 3, plant_type: "u" },
  ],
  plant_types: {
    t: { name: "t", library: "lib.json", devices: [{ role: "exciter", model: "sexs", suffix: "avr", values: { k: 100, te: 0.1 } }] },
  },
  issues: [],
};

describe("case layers on the client", () => {
  it("finds an element's origin by uid", () => {
    expect(originOf(c, "dynamic", "sexs_array", { uid: 1 })).toBe(typed);
    expect(originOf(c, "dynamic", "sexs_array", { uid: 9 })).toBeNull();
    expect(originOf(c, "dynamic", "sexs_array", { name: "x" })).toBeNull();
  });

  it("badges a typed device's fields", () => {
    expect(fieldBadge(typed, "k", 100, 100)?.kind).toBe("type");
    expect(fieldBadge(typed, "k", 120, 100)?.kind).toBe("override");
    expect(fieldBadge(typed, "te", 0.2, 0.1)?.kind).toBe("override");
    expect(fieldBadge(typed, "mbase", 900, undefined)?.kind).toBe("derived");
    expect(fieldBadge(typed, "emax", 3, undefined)?.kind).toBe("override");
    expect(fieldBadge(typed, "emin", undefined, undefined)).toBeNull();
    expect(fieldBadge(typed, "name", "G1.avr", undefined)).toBeNull();
    expect(fieldBadge(typed, "uid", 1, undefined)).toBeNull();
    expect(fieldBadge(null, "k", 1, 1)).toBeNull();
    expect(fieldBadge({ ...typed, plant_type: null }, "k", 1, 1)).toBeNull();
  });

  it("spreads a type edit to the plants that follow the type", () => {
    const dynamic = {
      sexs_array: [
        { uid: 1, name: "G1.avr", generator: 1, k: 100 },
        { uid: 2, name: "G2.avr", generator: 2, k: 100 },
        { uid: 3, name: "G3.avr", generator: 3, k: 100 },
        { uid: 4, name: "G4.avr", generator: 4, k: 100 },
      ],
    };
    const edit = { plant_type: "t", role: "exciter", field: "k", value: 120 };
    const out = propagateTypeEdit(dynamic, c, c.instances, edit, { doc: "dynamic", key: "sexs_array", index: 0 });
    expect((out.sexs_array as { k: number }[]).map((e) => e.k)).toEqual([120, 120, 100, 100]);
    // G2 overrides k: it keeps its own value
    const over = {
      sexs_array: [
        { uid: 1, name: "G1.avr", generator: 1, k: 100 },
        { uid: 2, name: "G2.avr", generator: 2, k: 50 },
      ],
    };
    const out2 = propagateTypeEdit(over, c, c.instances, edit, { doc: "dynamic", key: "sexs_array", index: 0 });
    expect((out2.sexs_array as { k: number }[]).map((e) => e.k)).toEqual([120, 50]);
    // unsetting drops the member; a second edit compares with the first
    const unset = propagateTypeEdit(dynamic, c, c.instances, { ...edit, value: null }, { doc: "dynamic", key: "sexs_array", index: 0 });
    expect((unset.sexs_array as object[]).map((e) => "k" in e)).toEqual([false, false, true, true]);
    expect(typeValue(c, [edit], "t", "exciter", "k")).toBe(120);
    expect(typeValue(c, [], "t", "exciter", "k")).toBe(100);
    expect(typeValue(c, [], "zz", "exciter", "k")).toBeUndefined();
    const unknown = propagateTypeEdit(dynamic, c, c.instances, { ...edit, plant_type: "zz" }, { doc: "dynamic", key: "sexs_array", index: 3 });
    expect((unknown.sexs_array as { k: number }[]).map((e) => e.k)).toEqual([100, 100, 100, 120]);
    expect(plantsOfType(c.instances, "t")).toBe(2);
  });
});
