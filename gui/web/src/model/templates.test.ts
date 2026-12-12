// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import library from "../../../../lib/plant_types/typical.json";
import type { PlantType } from "../api";
import dynamicSchema from "../schema/__fixtures__/dynamic.schema.json";
import { validateElement } from "../schema/form";
import type { Document, DocumentSchema } from "../schema/types";
import { items, plants } from "./case";
import { applyTemplate, derivedMbase, machineBase, withInstance } from "./templates";

const schema = dynamicSchema as unknown as DocumentSchema;
const TYPES = (library.plant_type_array as unknown as Omit<PlantType, "library">[]).map((t) => ({ ...t, library: "typical.json" }));
const network: Document = {
  bus_array: [{ uid: 1, name: "B1" }],
  generator_array: [
    { uid: 1, name: "G1", bus: 1, pgen: 700 },
    { uid: 2, name: "G2", bus: 1, pgen: 100 },
  ],
};
const dynamic: Document = {
  sixth_array: [{ uid: 7, name: "G1.machine", generator: 1, h: 1 }],
  sexs_array: [
    { uid: 1, name: "G1.avr", generator: 1 },
    { uid: 2, name: "G2.avr", generator: 2 },
  ],
  stab1_array: [{ uid: 1, name: "G1.pss", generator: 1 }],
};
const tpl = (name: string) => {
  const t = TYPES.find((x) => x.name === name);
  if (!t) throw new Error(name);
  return t;
};
const gen = (i: number) => items(network, "generator_array")[i];

describe("plant types from the library", () => {
  it("sizes the machine base: rated power, the type's, else pgen / pf", () => {
    expect(machineBase(700, 0.78)).toBe(900);
    expect(machineBase(0, 0.9)).toBe(10);
    const t = tpl("classical");
    expect(derivedMbase({ rated_power: 120, pgen: 100 }, t, 900)).toBe(120);
    expect(derivedMbase({ pgen: 100 }, t, 900)).toBe(900);
    expect(derivedMbase({ pgen: 100 }, t, undefined)).toBe(120);
    expect(derivedMbase(undefined, { ...t, pf: undefined }, undefined)).toBe(10);
  });

  it("every library device is a valid element of its model", () => {
    expect(TYPES.map((t) => t.name)).toEqual(["steam_kundur", "hydro_salient", "classical"]);
    for (const t of TYPES) {
      for (const d of t.devices) {
        const model = schema.$defs[d.model];
        expect(model, d.model).toBeDefined();
        if (!model) continue;
        expect(model["x-role"]).toBe(d.role);
        const errors = validateElement(model, { uid: 1, name: "x", generator: 1, ...(d.role === "machine" ? { mbase: 100 } : {}), ...d.values });
        expect(errors, `${t.name} ${d.model}`).toEqual({});
      }
    }
  });

  it("replaces a plant's devices, keeping uid and name of the same model", () => {
    const [g1] = plants(network, dynamic, schema);
    if (!g1) throw new Error("plant");
    const out = applyTemplate(dynamic, schema, g1, gen(0), tpl("steam_kundur"));
    expect(out.sixth_array).toEqual([expect.objectContaining({ uid: 7, name: "G1.machine", generator: 1, h: 6.5, mbase: 900 })]);
    expect(out.sexs_array).toHaveLength(2);
    expect(items(out, "sexs_array")[0]).toMatchObject({ uid: 1, name: "G1.avr", k: 100 });
    expect(items(out, "sexs_array")[1]).toEqual({ uid: 2, name: "G2.avr", generator: 2 });
    expect(out.tgov1_array).toEqual([expect.objectContaining({ uid: 1, name: "G1.gov", generator: 1, r: 0.05 })]);
    const cls = applyTemplate(out, schema, plants(network, out, schema)[0] ?? g1, gen(0), tpl("classical"));
    expect(cls.sixth_array).toEqual([]);
    expect(cls.stab1_array).toEqual([]);
    expect(cls.tgov1_array).toEqual([]);
    expect(cls.sexs_array).toEqual([{ uid: 2, name: "G2.avr", generator: 2 }]);
    expect(cls.gencls_array).toEqual([expect.objectContaining({ name: "G1.gen", mbase: 830, xdp: 0.3 })]);
  });

  it("adds a full plant to a generator without devices, and records the instance", () => {
    const g2 = plants(network, {}, schema)[1];
    if (!g2) throw new Error("plant");
    const out = applyTemplate({}, schema, g2, gen(1), tpl("hydro_salient"));
    expect(Object.keys(out).sort()).toEqual(["gensal_array", "hygov_array", "ieeet1_array"]);
    expect(items(out, "gensal_array")[0]).toMatchObject({ uid: 1, name: "G2.gen", generator: 2, mbase: 110 });
    const inst = withInstance([{ uid: 4, generator: 1, plant_type: "x", file: "a.json" }], g2, tpl("hydro_salient"));
    expect(inst[1]).toEqual({ uid: 5, name: "G2", generator: 2, plant_type: "hydro_salient" });
    const again = withInstance(inst, { ...g2, uid: 1 }, tpl("classical"));
    expect(again[0]).toEqual({ uid: 4, name: "G2", generator: 1, plant_type: "classical", file: "a.json" });
  });
});
