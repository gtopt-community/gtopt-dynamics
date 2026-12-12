// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import { fieldsOf, parseInput, validateField } from "../schema/form";
import type { ModelSchema } from "../schema/types";
import { endpointLabel, selectorChoices } from "./endpoints";

const pss: ModelSchema = {
  type: "object",
  title: "ieeest",
  properties: { uid: { type: "integer" }, ics: { type: "integer", default: 1 }, tf: { type: "number" } },
  required: ["uid", "ics"],
  "x-role": "pss",
  "x-key": "ieeest_array",
  "x-kind": "array",
  "x-blocks": {
    version: 1,
    inputs: [{ id: "u", label: "U", select: "ics", choices: { "1": "machine.dw", "2": "bus.f", "3": "" }, param: "tf" }],
    outputs: [],
    blocks: [],
    edges: [],
  },
};

describe("selector inputs", () => {
  it("names endpoints", () => {
    expect(endpointLabel("bus.f")).toBe("bus frequency 1 + Δf [p.u.] (bus.f)");
    expect(endpointLabel("bus.df")).toBe("bus frequency deviation Δf [p.u.] (bus.df)");
    expect(endpointLabel("")).toBe("unsupported");
    expect(endpointLabel("slot.pss.vs")).toBe("vs of the pss (slot.pss.vs)");
    expect(endpointLabel("network.x")).toBe("network.x");
    expect(selectorChoices(pss["x-blocks"]?.inputs, "tf")).toBeUndefined();
  });

  it("turns the selector field into a select with meanings", () => {
    const ics = fieldsOf(pss).find((f) => f.name === "ics");
    expect(ics?.widget).toBe("select");
    expect(ics?.choices).toEqual(["1", "2", "3"]);
    expect(ics?.choiceLabels?.["2"]).toBe("bus frequency 1 + Δf [p.u.] (bus.f)");
    expect(ics?.choiceLabels?.["3"]).toBe("unsupported");
    if (!ics) return;
    expect(parseInput(ics, "2")).toEqual({ value: 2, error: null });
    expect(validateField(ics, 7)).toBe("one of 1, 2, 3");
    expect(fieldsOf(pss).find((f) => f.name === "tf")?.widget).toBe("number");
  });
});
