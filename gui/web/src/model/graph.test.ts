// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import type { Document } from "../schema/types";
import { branchInfo, neighbourhoodGraph } from "./graph";

const network: Document = {
  bus_array: [1, 2, 3].map((uid) => ({ uid, name: `B${uid}`, voltage: 230, type: "pq" })),
  line_array: [
    { uid: 1, name: "L12", bus_a: 1, bus_b: 2 },
    { uid: 2, name: "L23", bus_a: 2, bus_b: 3 },
    { uid: 3, name: "L78", bus_a: 7, bus_b: 8 },
  ],
  generator_array: [{ uid: 1, name: "G1", bus: 1, pgen: 700 }],
  demand_array: [{ uid: 1, name: "D3", bus: 3, p: 50 }],
};

describe("branchInfo", () => {
  it("names the kind and the electrical data", () => {
    expect(branchInfo({ r: 0.01, x: 0.1, b: 0.02 }, 230, 230)).toBe("line 230 kV · r 0.01 p.u. · x 0.1 p.u. · b 0.02 p.u.");
    expect(branchInfo({ x: 0.15 }, 20, 230)).toBe("transformer 20/230 kV · x 0.15 p.u.");
    expect(branchInfo({ x: 0.1, tap: 1.02, active: false })).toBe("transformer · x 0.1 p.u. · tap 1.02 · out of service");
  });
});

describe("neighbourhoodGraph", () => {
  it("keeps the k-hop buses, their injections and stubs to the rest", () => {
    const g = neighbourhoodGraph(network, [1], 1);
    expect(g.nodes.map((n) => n.id).sort()).toEqual(["b1", "b2", "g1", "sl2"]);
    const bus = g.nodes.find((n) => n.id === "b1");
    expect(bus?.sub).toBe("230 kV · PQ");
    expect(g.nodes.find((n) => n.id === "sl2")?.label).toBe("→ B3");
    expect(g.edges.find((e) => e.id === "l1")).toMatchObject({ source: "b1", target: "b2", label: "L12" });
    expect(g.edges.find((e) => e.id === "e-g1")).toMatchObject({ source: "g1", target: "b1" });
  });

  it("covers the whole case for a large k", () => {
    const g = neighbourhoodGraph(network, [2], 5);
    expect(g.nodes.filter((n) => n.kind === "stub")).toHaveLength(0);
    expect(g.nodes.find((n) => n.id === "d1")?.sub).toBe("50 MW");
    expect(g.edges.find((e) => e.id === "e-d1")).toMatchObject({ source: "b3", target: "d1" });
  });
});
