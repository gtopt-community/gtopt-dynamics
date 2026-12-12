// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import type { RunHealth } from "../api";
import dynamicSchema from "../schema/__fixtures__/dynamic.schema.json";
import networkSchema from "../schema/__fixtures__/network.schema.json";
import type { Document, DocumentSchema } from "../schema/types";
import { changes } from "../store";
import {
  busOf,
  issuesByElement,
  neighbourhood,
  parseRefId,
  plants,
  refId,
  searchEntries,
} from "./case";
import { plantSteps, score, worstOf, zoneSteps, zones } from "./health";

const schemas = {
  network: networkSchema as unknown as DocumentSchema,
  dynamic: dynamicSchema as unknown as DocumentSchema,
};

const network: Document = {
  bus_array: [1, 2, 3, 4].map((uid) => ({ uid, name: `B${uid}` })),
  line_array: [
    { uid: 1, name: "L12", bus_a: 1, bus_b: 2 },
    { uid: 2, name: "L23", bus_a: 2, bus_b: 3 },
    { uid: 3, name: "L34", bus_a: 3, bus_b: 4 },
  ],
  generator_array: [
    { uid: 1, name: "G1", bus: 1 },
    { uid: 2, name: "G2", bus: 4 },
  ],
  demand_array: [{ uid: 1, name: "D3", bus: 3 }],
};
const dynamic: Document = {
  genrou_array: [{ uid: 1, name: "G1.gen", generator: 1 }],
  sexs_array: [{ uid: 1, name: "G1.avr", generator: 1 }],
  zip_load_array: [{ uid: 1, name: "D3.zip", demand: 1 }],
};
const docs = { network, dynamic };

describe("case model", () => {
  it("round-trips ref ids", () => {
    const r = { doc: "dynamic" as const, key: "sexs_array", index: 3 };
    expect(parseRefId(refId(r))).toEqual(r);
    expect(parseRefId("bad")).toBeNull();
  });

  it("groups devices into plants", () => {
    const ps = plants(network, dynamic, schemas.dynamic);
    expect(ps.map((p) => [p.name, p.bus, p.devices.map((d) => d.role)])).toEqual([
      ["G1", 1, ["machine", "exciter"]],
      ["G2", 4, []],
    ]);
  });

  it("finds k-hop neighbourhoods", () => {
    expect([...neighbourhood(network, [1], 0)]).toEqual([1]);
    expect([...neighbourhood(network, [1], 2)].sort()).toEqual([1, 2, 3]);
    expect(neighbourhood(network, [99], 3).size).toBe(0);
  });

  it("locates the bus of every element kind", () => {
    expect(busOf(docs, { doc: "network", key: "bus_array", index: 2 })).toEqual([3]);
    expect(busOf(docs, { doc: "network", key: "line_array", index: 0 })).toEqual([1, 2]);
    expect(busOf(docs, { doc: "network", key: "generator_array", index: 1 })).toEqual([4]);
    expect(busOf(docs, { doc: "dynamic", key: "sexs_array", index: 0 })).toEqual([1]);
    expect(busOf(docs, { doc: "dynamic", key: "zip_load_array", index: 0 })).toEqual([3]);
    expect(busOf(docs, { doc: "dynamic", key: "sexs_array", index: 9 })).toEqual([]);
  });

  it("indexes issues by element and rates plant health", () => {
    const by = issuesByElement([
      { document: "dynamic", path: "sexs_array/0/tb", message: "bad", severity: "error" },
      { document: "dynamic", path: "sexs_array", message: "whole array", severity: "error" },
    ]);
    expect(by.get("dynamic:sexs_array/0")?.[0]?.field).toBe("tb");
    const [g1, g2] = plants(network, dynamic, schemas.dynamic);
    if (!g1 || !g2) throw new Error("plants");
    const status = (steps: { id: string; status: string }[], id: string) => steps.find((x) => x.id === id)?.status;
    expect(status(plantSteps(g1, by, null, false), "validated")).toBe("critical");
    expect(status(plantSteps(g1, new Map(), null, false), "validated")).toBe("good");
    expect(status(plantSteps(g2, new Map(), null, false), "validated")).toBe("serious");
    const warn = issuesByElement([
      { document: "network", path: "generator_array/0/bus", message: "w", severity: "warning" },
    ]);
    expect(status(plantSteps(g1, warn, null, false), "validated")).toBe("warning");
    // no run: the run steps say so
    const noRun = plantSteps(g1, new Map(), null, false);
    expect(noRun.find((x) => x.id === "initialised")?.detail).toBe("no finished run yet");
    const run: RunHealth = {
      run: "r1",
      has_events: true,
      current: true,
      machines: { [g1.name]: { init: { status: "good", detail: "" }, response: { status: "warning", detail: "slow" } } },
      buses: { B1: { status: "good", detail: "", value: 1.0 }, B2: { status: "warning", detail: "", value: 0.93 } },
    };
    const withRun = plantSteps(g1, new Map(), run, false);
    expect(withRun.map((x) => x.status)).toEqual(["good", "good", "warning"]);
    expect(score(withRun)).toBe(2);
    // unsaved edits or a run on other inputs: not judged
    expect(status(plantSteps(g1, new Map(), run, true), "tested")).toBe("info");
    expect(status(plantSteps(g1, new Map(), { ...run, current: false }, false), "initialised")).toBe("info");
    expect(plantSteps(g1, new Map(), { ...run, machines: {} }, false)[1]?.detail).toMatch(/no rotor angle/);
  });

  it("groups buses into zones and rates them", () => {
    const net = {
      bus_array: [
        { uid: 1, name: "B1", voltage: 20 },
        { uid: 2, name: "B2", voltage: 230 },
        { uid: 3, name: "B3", voltage: 230 },
      ],
      line_array: [
        { uid: 1, name: "T1", bus_a: 1, bus_b: 2 },
        { uid: 2, name: "L23", bus_a: 2, bus_b: 3 },
      ],
    };
    const zs = zones(net, null);
    expect(zs.map((z) => z.buses)).toEqual([[2, 3], [1]]);
    expect(zs[0]?.name).toBe("230 kV · B2…B3 (2 buses)");
    expect(zs[1]?.name).toBe("20 kV · B1");
    const geo = zones(net, { pages: [], geo: { substations: [{ name: "S/E A", lat: 0, lon: 0, buses: [1, 2] }] } });
    expect(geo).toEqual([{ id: "sub-0", name: "S/E A", buses: [1, 2] }]);
    const run: RunHealth = {
      run: "r",
      has_events: true,
      current: true,
      machines: {},
      buses: { B2: { status: "good", detail: "", value: 1.0 }, B3: { status: "warning", detail: "", value: 0.93 } },
    };
    const z0 = zs[0];
    if (!z0) throw new Error("zone");
    const steps = zoneSteps(z0, net, new Map(), run, false, new Map([[2, "good" as const]]));
    expect(steps.map((x) => x.status)).toEqual(["good", "warning", "good"]);
    expect(steps[1]?.detail).toBe("worst final |V| 0.930 p.u.");
    const bad = issuesByElement([{ document: "network", path: "line_array/1/x", message: "x", severity: "error" }]);
    expect(zoneSteps(z0, net, bad, null, false, new Map())[0]?.status).toBe("critical");
    expect(zoneSteps(z0, net, new Map(), null, false, new Map()).map((x) => x.status)).toEqual(["good", "info", "info"]);
    expect(worstOf([])).toBe("info");
  });

  it("builds search entries for both documents", () => {
    const entries = searchEntries(docs, schemas);
    expect(entries.find((e) => e.label === "G1.avr")).toMatchObject({
      id: "dynamic:sexs_array/0",
      kind: "sexs",
    });
    expect(entries.some((e) => e.label === "L23")).toBe(true);
  });

  it("lists changed fields against the saved documents", () => {
    const edited = {
      network,
      dynamic: { ...dynamic, sexs_array: [{ uid: 1, name: "G1.avr", generator: 1, tb: 3 }], extra: [] },
    };
    expect(changes(docs, edited)).toEqual(["dynamic:sexs_array/0/tb", "dynamic:extra"]);
    expect(changes(null, edited)).toEqual([]);
    const removed = { network, dynamic: { ...dynamic, sexs_array: [] } };
    expect(changes(docs, removed)).toEqual(["dynamic:sexs_array/0"]);
  });
});
