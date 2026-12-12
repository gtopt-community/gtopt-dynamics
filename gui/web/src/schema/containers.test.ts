// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import { addTag, fieldsOf, formatValue, newElement, parseInput, parseScalar, setMapEntry, validateField } from "./form";
import type { ModelSchema } from "./types";

// dyn.json v2 provenance: string lists, string maps, number maps, and a type the GUI does not know.
const provenance: ModelSchema = {
  type: "object",
  title: "provenance",
  properties: {
    notes: { type: "array", items: { type: "string" } },
    fallback_params: { type: "object", additionalProperties: { type: "string" } },
    weights: { type: "object", additionalProperties: { type: "number" } },
    levels: { type: "array", items: { type: "number" } },
    blob: { "x-unsupported": "unsupported" },
  },
  required: ["notes"],
  "x-role": "other",
  "x-key": "provenance",
  "x-kind": "object",
};

const spec = (name: string) => {
  const s = fieldsOf(provenance).find((f) => f.name === name);
  if (!s) throw new Error(name);
  return s;
};

describe("container fields", () => {
  it("maps arrays to tags, maps to key-value, unknown to raw", () => {
    expect(spec("notes")).toMatchObject({ widget: "tags", type: "string", required: true });
    expect(spec("levels")).toMatchObject({ widget: "tags", type: "number" });
    expect(spec("fallback_params")).toMatchObject({ widget: "keyvalue", type: "string" });
    expect(spec("weights")).toMatchObject({ widget: "keyvalue", type: "number" });
    expect(spec("blob")).toMatchObject({ widget: "raw" });
  });

  it("validates lists and maps item by item", () => {
    expect(validateField(spec("notes"), ["a", "b"])).toBeNull();
    expect(validateField(spec("notes"), "a")).toBe("must be a list");
    expect(validateField(spec("levels"), [1, "x"])).toBe("item x: must be a number");
    expect(validateField(spec("weights"), { G1: 0.5 })).toBeNull();
    expect(validateField(spec("weights"), { G1: "x" })).toBe("G1: must be a number");
    expect(validateField(spec("weights"), [1])).toBe("must be a key / value table");
    expect(validateField(spec("fallback_params"), { a: "" })).toBe("a: empty");
    expect(validateField(spec("blob"), { any: 1 })).toBeNull();
    expect(validateField(spec("notes"), undefined)).toBe("required");
    const scalar = fieldsOf({ ...provenance, properties: { x: { type: "number" } }, required: [] })[0];
    if (!scalar) throw new Error("x");
    expect(validateField(scalar, [1])).toBe("must be a single value");
  });

  it("parses items and refuses free text for containers", () => {
    expect(parseScalar(spec("levels"), " 2,5 ")).toEqual({ value: 2.5, error: null });
    expect(parseScalar(spec("levels"), "x").error).toBe("must be a number");
    expect(parseScalar(spec("notes"), " hi ")).toEqual({ value: "hi", error: null });
    expect(parseScalar(spec("notes"), "").error).toBe("empty");
    expect(parseScalar({ ...spec("notes"), type: "boolean" }, "true")).toEqual({ value: true, error: null });
    expect(parseInput(spec("notes"), "a, b").error).toMatch(/own editor/);
  });

  it("formats and edits lists and maps", () => {
    expect(formatValue(["a", 1])).toBe("a, 1");
    expect(formatValue({ a: 1, b: "x" })).toBe("a=1, b=x");
    expect(addTag(undefined, "a")).toEqual(["a"]);
    expect(addTag(["a"], "a")).toEqual(["a"]);
    expect(addTag(["a"], "")).toEqual(["a"]);
    const m = { a: "1", b: "2", c: "3" };
    expect(setMapEntry(m, "b", "9")).toEqual({ a: "1", b: "9", c: "3" });
    expect(Object.keys(setMapEntry(m, "z", "2", "b"))).toEqual(["a", "z", "c"]);
    expect(setMapEntry(m, "b", undefined)).toEqual({ a: "1", c: "3" });
    expect(setMapEntry(undefined, "k", "v")).toEqual({ k: "v" });
    expect(setMapEntry(m, "", "v")).toEqual(m);
  });

  it("creates required containers empty", () => {
    expect(newElement(provenance, [])).toEqual({ notes: [] });
    const withMap = { ...provenance, required: ["weights"] };
    expect(newElement(withMap, [])).toEqual({ weights: {} });
  });
});
