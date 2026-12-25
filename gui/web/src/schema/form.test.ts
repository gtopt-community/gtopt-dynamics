// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import dynamicJson from "./__fixtures__/dynamic.schema.json";
import networkJson from "./__fixtures__/network.schema.json";
import {
  arrayModels,
  attachableModels,
  fieldsOf,
  formatValue,
  newElement,
  parseInput,
  referenceOptions,
  validateElement,
  validateField,
  withValue,
} from "./form";
import type { Document, DocumentSchema, ModelSchema } from "./types";

const dynamic = dynamicJson as unknown as DocumentSchema;
const network = networkJson as unknown as DocumentSchema;

function model(schema: DocumentSchema, name: string): ModelSchema {
  const m = schema.$defs[name];
  if (!m) throw new Error(`no model ${name}`);
  return m;
}

function field(m: ModelSchema, name: string) {
  const f = fieldsOf(m).find((s) => s.name === name);
  if (!f) throw new Error(`no field ${name}`);
  return f;
}

describe("fieldsOf", () => {
  it("keeps contract order and maps widgets and groups", () => {
    const sexs = model(dynamic, "sexs");
    const specs = fieldsOf(sexs);
    expect(specs.map((s) => s.name).slice(0, 4)).toEqual(["uid", "name", "generator", "ta_tb"]);
    expect(field(sexs, "uid")).toMatchObject({ widget: "integer", group: "identity", required: true });
    expect(field(sexs, "name")).toMatchObject({ widget: "text", group: "identity" });
    expect(field(sexs, "generator")).toMatchObject({ widget: "reference", reference: "generator", group: "link" });
    expect(field(sexs, "tb")).toMatchObject({ widget: "number", unit: "s", min: 0, group: "parameter" });
  });

  it("maps enum fields to selects", () => {
    const type = field(model(dynamic, "event"), "type");
    expect(type.widget).toBe("select");
    expect(type.choices?.length).toBeGreaterThan(1);
  });

  it("covers every model of the registry", () => {
    for (const schema of [dynamic, network]) {
      for (const m of Object.values(schema.$defs)) {
        for (const s of fieldsOf(m)) {
          expect(s.label).toBe(s.name);
          expect(["number", "integer", "text", "select", "checkbox", "reference", "tags", "keyvalue", "raw"]).toContain(s.widget);
        }
      }
    }
  });

  it("uses checkbox for booleans", () => {
    const m: ModelSchema = {
      type: "object",
      title: "x",
      properties: { on: { type: "boolean" } },
      required: [],
      "x-role": "other",
      "x-key": "x_array",
      "x-kind": "array",
    };
    expect(fieldsOf(m)[0]?.widget).toBe("checkbox");
  });
});

describe("validateField and parseInput", () => {
  const sexs = model(dynamic, "sexs");

  it("enforces bounds with units", () => {
    expect(validateField(field(sexs, "tb"), -1)).toBe("must be ≥ 0 s");
    expect(validateField(field(sexs, "tb"), 0.5)).toBeNull();
    expect(validateField(field(sexs, "ta_tb"), -1)).toBe("must be ≥ 0");
  });

  it("enforces maximum", () => {
    const spec = { ...field(sexs, "tb"), max: 10 };
    expect(validateField(spec, 11)).toBe("must be ≤ 10 s");
  });

  it("flags required and type errors", () => {
    expect(validateField(field(sexs, "tb"), undefined)).toBe("required");
    expect(validateField(field(sexs, "uid"), 1.5)).toBe("must be an integer");
    expect(validateField(field(sexs, "tb"), "x")).toBe("must be a number");
    expect(validateField(field(sexs, "name"), 3)).toBe("must be text");
    expect(validateField({ ...field(sexs, "name"), type: "boolean" }, "x")).toBe("must be true or false");
  });

  it("checks enum choices", () => {
    const type = field(model(dynamic, "event"), "type");
    expect(validateField(type, "nonsense")).toMatch(/^one of /);
    expect(validateField(type, type.choices?.[0] ?? "")).toBeNull();
  });

  it("parses numbers, commas, references, text and booleans", () => {
    expect(parseInput(field(sexs, "tb"), " 0,25 ")).toEqual({ value: 0.25, error: null });
    expect(parseInput(field(sexs, "tb"), "abc")).toEqual({ value: undefined, error: "must be a number" });
    expect(parseInput(field(sexs, "tb"), "-2").error).toBe("must be ≥ 0 s");
    expect(parseInput(field(sexs, "generator"), "3")).toEqual({ value: 3, error: null });
    expect(parseInput(field(sexs, "name"), "AVR1")).toEqual({ value: "AVR1", error: null });
    expect(parseInput(field(sexs, "tb"), "")).toEqual({ value: undefined, error: "required" });
    const optional = { ...field(sexs, "tb"), required: false };
    expect(parseInput(optional, "")).toEqual({ value: undefined, error: null });
    const flag = { ...field(sexs, "name"), type: "boolean" as const, widget: "checkbox" as const };
    expect(parseInput(flag, true)).toEqual({ value: true, error: null });
    expect(parseInput(flag, "true")).toEqual({ value: true, error: null });
  });

  it("formats values", () => {
    expect(formatValue(undefined)).toBe("");
    expect(formatValue(null)).toBe("");
    expect(formatValue(1.5)).toBe("1.5");
  });
});

describe("elements", () => {
  const sexs = model(dynamic, "sexs");

  it("creates a valid element with the next uid", () => {
    const e = newElement(sexs, [{ uid: 4 }, { uid: 7 }], { generator: 2 });
    expect(e.uid).toBe(8);
    expect(e.name).toBe("sexs8");
    expect(e.generator).toBe(2);
    expect(validateElement(sexs, e)).toEqual({});
  });

  it("starts at uid 1 and picks the first enum choice", () => {
    const event = model(dynamic, "event");
    const e = newElement(event, []);
    expect(e.uid).toBe(1);
    expect(e.type).toBe(field(event, "type").default ?? field(event, "type").choices?.[0]);
  });

  it("fills required fields without default by type", () => {
    const m: ModelSchema = {
      type: "object",
      title: "m",
      properties: {
        uid: { type: "integer" },
        label: { type: "string" },
        x: { type: "number" },
      },
      required: ["uid", "label", "x"],
      "x-role": "other",
      "x-key": "m_array",
      "x-kind": "array",
    };
    expect(newElement(m, [{ name: "no uid" }])).toEqual({ uid: 1, label: "", x: 0 });
  });

  it("reports invalid and unknown members", () => {
    const errors = validateElement(sexs, { uid: 1, name: "a", generator: 1, ta_tb: 0.1, tb: -1, bogus: 1 });
    expect(errors.tb).toBe("must be ≥ 0 s");
    expect(errors.bogus).toBe("unknown member");
  });

  it("sets and removes members immutably", () => {
    const e = { uid: 1, tb: 2 };
    expect(withValue(e, "tb", 3)).toEqual({ uid: 1, tb: 3 });
    expect(withValue(e, "tb", undefined)).toEqual({ uid: 1 });
    expect(e).toEqual({ uid: 1, tb: 2 });
  });
});

describe("models and references", () => {
  it("lists array models by role", () => {
    const names = (ms: ModelSchema[]) => ms.map((m) => m.title).sort();
    expect(names(arrayModels(dynamic, "exciter"))).toEqual([
      "esac1a", "esac7b", "esac8b", "esdc1a", "esdc4b", "esst1a", "esst4b", "exac1", "exac2", "ieeet1", "ieeex1", "scrx", "sexs",
    ]);
    expect(names(arrayModels(dynamic, "machine"))).toEqual([
      "gencls", "genroe", "genrou", "gensae", "gensal", "sixth",
    ]);
    expect(arrayModels(dynamic).every((m) => m["x-kind"] === "array")).toBe(true);
  });

  it("lists models attached to generators and demands", () => {
    const gen = attachableModels(dynamic).map((m) => m.title);
    expect(gen).toContain("tgov1");
    expect(gen).not.toContain("zip_load");
    // the load models of the engine registry (ZIP, exponential, CIM5,
    // CMPLDW, exponential recovery, EDAC)
    expect(attachableModels(dynamic, "demand").map((m) => m.title)).toEqual([
      "zip_load",
      "exp_load",
      "cim5",
      "cmpldw",
      "exp_recovery_load",
      "edac",
    ]);
  });

  it("builds reference options from the network", () => {
    const spec = field(model(network, "line"), "bus_a");
    const net: Document = { bus_array: [{ uid: 1, name: "B1" }, { uid: 2 }, { name: "no uid" }] };
    expect(referenceOptions(spec, net)).toEqual([
      { value: 1, label: "B1 (1)" },
      { value: 2, label: "2 (2)" },
    ]);
    expect(referenceOptions(spec, {})).toEqual([]);
    expect(referenceOptions(field(model(network, "line"), "uid"), net)).toEqual([]);
  });
});
