// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import dynamic from "../schema/__fixtures__/dynamic.schema.json";
import type { BlockGraph, DocumentSchema } from "../schema/types";
import { blockFormula, evalExpression, layoutBlocks, sumAngles, paramValue, splitPort, unknownParams } from "./blocks";

const schema = dynamic as unknown as DocumentSchema;
const graphOf = (m: string): BlockGraph => {
  const g = schema.$defs[m]?.["x-blocks"];
  if (!g) throw new Error(`${m} has no block graph`);
  return g;
};

describe("controller block diagrams", () => {
  it("splits ports", () => {
    expect(splitPort("sum.in")).toEqual(["sum", 0]);
    expect(splitPort("sum.in3")).toEqual(["sum", 2]);
    expect(splitPort("exc.out")).toEqual(["exc", 0]);
    expect(splitPort("vt")).toEqual(["vt", 0]);
  });

  it("lays out SEXS left to right", () => {
    const l = layoutBlocks(graphOf("sexs"));
    const layer = (id: string) => l.nodes.find((n) => n.id === id)?.layer;
    // Vref - |Vt| + Vs + VOEL + VUEL + VSCL, then the UEL high value and
    // the OEL low value gates ahead of the lead-lag
    expect(layer("vt")).toBe(0);
    expect(layer("sum")).toBe(1);
    expect(layer("uel_hv")).toBe(2);
    expect(layer("oel_lv")).toBe(3);
    expect(layer("leadlag")).toBe(4);
    expect(layer("exc")).toBe(5);
    expect(layer("efd")).toBe(6);
    expect(l.wires.every((w) => !w.back)).toBe(true);
    expect(l.nodes.find((n) => n.id === "sum")?.ports).toBe(6);
  });

  it("finds the IEEET1 rate feedback as a back wire", () => {
    const l = layoutBlocks(graphOf("ieeet1"));
    const back = l.wires.filter((w) => w.back);
    expect(back.map((w) => `${w.from}->${w.to}:${w.port}`)).toEqual(["fb->sum:3"]);
    const layer = (id: string) => l.nodes.find((n) => n.id === id)?.layer ?? -1;
    expect(layer("fb")).toBeGreaterThan(layer("exc"));
    expect(layer("efd")).toBe(l.layers - 1);
  });

  it("every graph of the registry lays out and uses only model fields", () => {
    const withBlocks = Object.values(schema.$defs).filter((m) => m["x-blocks"]);
    expect(withBlocks.map((m) => m.title).sort()).toEqual(expect.arrayContaining(["ieeet1", "sexs", "stab1", "tgov1"]));
    for (const m of withBlocks) {
      const g = m["x-blocks"] as BlockGraph;
      const l = layoutBlocks(g);
      expect(l.nodes.length).toBe(g.inputs.length + g.blocks.length + g.outputs.length);
      expect(unknownParams(g, Object.keys(m.properties))).toEqual([]);
    }
  });

  it("formulas and parameter values", () => {
    expect(blockFormula({ id: "a", type: "lag", params: { k: "ka", t: "ta" } })).toBe("K/(1+sT)");
    expect(blockFormula({ id: "a", type: "lag", params: { t: "tr" } })).toBe("1/(1+sT)");
    expect(blockFormula({ id: "a", type: "washout", params: { k: "kf", t: "tf" } })).toBe("sK/(1+sT)");
    expect(blockFormula({ id: "a", type: "custom", label: "1/(KE+sTE)" })).toBe("1/(KE+sTE)");
    expect(blockFormula({ id: "a", type: "sum" })).toBe("Σ");
    expect(blockFormula({ id: "a", type: "integrator", params: { k: "k", t: "t" } })).toBe("K/(sT)");
    expect(blockFormula({ id: "a", type: "integrator" })).toBe("1/s");
    expect(paramValue("ka", { ka: 200 }, {})).toBe("200");
    expect(paramValue("ta", {}, { ta: 0.05 })).toBe("0.05");
    expect(paramValue("tb", {}, {})).toBe("—");
    expect(paramValue("=ta_tb*tb", {}, {})).toBe("ta_tb*tb");
    expect(paramValue("=ta_tb*tb", { ta_tb: 0.1 }, { tb: 10 })).toBe("1 (ta_tb*tb)");
    expect(paramValue("=1/r", { r: 0.05 }, {})).toBe("20 (1/r)");
    expect(paramValue("=-hlim", { hlim: 0.03 }, {})).toBe("-0.03 (-hlim)");
    expect(paramValue("=a+b", { a: 1, b: 2 }, {})).toBe("a+b");
    expect(paramValue("=1/r", { r: 0 }, {})).toBe("1/r");
    expect(paramValue("-1.5", {}, {})).toBe("-1.5");
    expect(unknownParams({ version: 1, inputs: [], outputs: [], edges: [], blocks: [{ id: "x", type: "lag", params: { t: "nope" }, limits: { min: "-1", max: "vmax" } }] }, ["vmax"])).toEqual(["nope"]);
  });
});

describe("REEC_D VDL points", () => {
  it("reads the table arrays, padded as the engine does", () => {
    const e = { vq: [0.2, 0.5, 0.9], iq: [0, 0.7, 1.1], vp: [], ip: [] };
    expect(paramValue("vq2", e, {})).toBe("0.5");
    expect(paramValue("iq3", e, {})).toBe("1.1");
    expect(paramValue("iq10", e, {})).toBe("1.1");
    expect(evalExpression("=vq5", e, {})).toBeCloseTo(2.9);
    expect(paramValue("vp4", e, {})).toBe("3");
    expect(paramValue("ip4", e, {})).toBe("99");
    // REEC_A holds the points as fields; an unset one stays unset
    expect(paramValue("vq1", { vq1: 0.3 }, {})).toBe("0.3");
    expect(paramValue("vq1", {}, {})).toBe("—");
  });
  it("a point is known only with its table", () => {
    const g: BlockGraph = { version: 1, inputs: [], outputs: [], edges: [], blocks: [{ id: "x", type: "lag", params: { t: "vq3" } }] };
    expect(unknownParams(g, ["vq", "iq"])).toEqual([]);
    expect(unknownParams(g, ["iq"])).toEqual(["vq3"]);
  });
});

describe("display expressions", () => {
  it("evaluates products, quotients and a sign", () => {
    expect(evalExpression("=2*3/4", undefined, {})).toBe(1.5);
    expect(evalExpression("= - k * t", { k: 2, t: 3 }, {})).toBe(-6);
    expect(evalExpression("=k*missing", { k: 2 }, {})).toBeUndefined();
    expect(evalExpression("k", {}, {})).toBeUndefined();
  });
});

describe("block diagram rows", () => {
  it("orders the inputs of TGOV1 as the sum's ports (no crossing)", () => {
    const l = layoutBlocks(graphOf("tgov1"));
    const row = (id: string) => l.nodes.find((n) => n.id === id)?.row ?? -1;
    expect(row("pref")).toBeLessThan(row("dw"));
    expect(row("turbine")).toBe(0);
    expect(l.rows).toBe(2);
  });
});

describe("summing junction ports", () => {
  it("SEXS: six inputs, Vref first, one distinct angle per port in order", () => {
    const a = sumAngles(layoutBlocks(graphOf("sexs")), "sum");
    const angles = [0, 1, 2, 3, 4, 5].map((p) => a.get(p) ?? Number.NaN);
    expect(a.size).toBe(6);
    expect(angles.every((x, i) => i === 0 || x > (angles[i - 1] ?? x))).toBe(true);
  });
  it("IEEET1: the rate feedback enters from below", () => {
    const l = layoutBlocks(graphOf("ieeet1"));
    const a = sumAngles(l, "sum");
    expect(a.get(3)).toBeGreaterThan(180);
    expect(new Set(a.values()).size).toBe(7);
  });
  it("unknown sum: empty", () => {
    expect(sumAngles(layoutBlocks(graphOf("sexs")), "nope").size).toBe(0);
  });
});
