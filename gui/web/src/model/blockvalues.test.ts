// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import dynamic from "../schema/__fixtures__/dynamic.schema.json";
import type { BlockGraph, DocumentSchema } from "../schema/types";
import { layoutBlocks } from "./blocks";
import { signalColumns, sourceColumn, wireKey } from "./blockvalues";

const schema = dynamic as unknown as DocumentSchema;
const ctx = { device: "G1.avr", generator: "G1", bus: "B1", slots: { exciter: "G1.avr", pss: "G1.pss", governor: "G1.gov" } };

describe("block diagram live values", () => {
  it("maps SEXS signals to trajectory columns", () => {
    const g = schema.$defs.sexs?.["x-blocks"] as BlockGraph;
    const l = layoutBlocks(g);
    const cols = signalColumns(g, l.wires, ctx);
    expect(cols.nodes.get("vt")).toBe("B1.vm");
    expect(cols.nodes.get("vs")).toBe("G1.pss.vs");
    expect(cols.nodes.has("vref")).toBe(false);
    expect(cols.nodes.get("efd")).toBe("G1.avr.efd");
    expect(cols.nodes.get("exc")).toBe("G1.avr.efd");
    expect(cols.wires.get(wireKey({ from: "exc", to: "efd", port: 0 }))).toBe("G1.avr.efd");
    expect(cols.wires.get(wireKey({ from: "vt", to: "sum", port: 1 }))).toBe("B1.vm");
  });

  it("resolves sources, selectors included", () => {
    expect(sourceColumn({ id: "w", label: "w", source: "machine.dw" }, ctx)).toBe("G1.dw");
    expect(sourceColumn({ id: "d", label: "d", source: "machine.delta" }, ctx)).toBe("G1.delta");
    expect(sourceColumn({ id: "p", label: "p", source: "machine.pm" }, ctx)).toBe("G1.gov.pm");
    expect(sourceColumn({ id: "e", label: "e", source: "machine.efd" }, ctx)).toBe("G1.avr.efd");
    expect(sourceColumn({ id: "x", label: "x", source: "machine.pe" }, ctx)).toBe("G1.pe");
    expect(sourceColumn({ id: "f", label: "f", source: "bus.f" }, ctx)).toBe("B1.f");
    expect(sourceColumn({ id: "f", label: "f", source: "bus.f" }, { ...ctx, bus: null })).toBeNull();
    expect(sourceColumn({ id: "q", label: "q", source: "bus.angle" }, ctx)).toBeNull();
    expect(sourceColumn({ id: "v", label: "v", source: "machine.vt" }, { ...ctx, bus: null })).toBeNull();
    expect(sourceColumn({ id: "s", label: "s", source: "slot.ibr.x" }, ctx)).toBeNull();
    expect(sourceColumn({ id: "b", label: "b", source: "bus.vm" }, ctx)).toBe("B1.vm");
    expect(sourceColumn({ id: "i", label: "i", source: "init" }, ctx)).toBeNull();
    const sel = { id: "u", label: "U", select: "ics", choices: { "1": "machine.dw", "2": "bus.f" } };
    expect(sourceColumn(sel, ctx, "1")).toBe("G1.dw");
    expect(sourceColumn(sel, ctx, "2")).toBe("B1.f");
    expect(sourceColumn(sel, ctx, "9")).toBeNull();
    const g: BlockGraph = { version: 1, inputs: [sel], outputs: [], blocks: [], edges: [] };
    expect(signalColumns(g, [], ctx, { ics: 1 }).nodes.get("u")).toBe("G1.dw");
  });

  it("an edge state names its own column", () => {
    const g: BlockGraph = {
      version: 1,
      inputs: [{ id: "a", label: "a", source: "machine.dw" }],
      outputs: [],
      blocks: [{ id: "k", type: "gain" }],
      edges: [{ from: "a", to: "k.in", state: "x1" }],
    };
    const l = layoutBlocks(g);
    expect(signalColumns(g, l.wires, ctx).wires.get(wireKey({ from: "a", to: "k", port: 0 }))).toBe("G1.avr.x1");
  });
});
