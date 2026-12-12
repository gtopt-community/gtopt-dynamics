// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import type { DiagramPage, DiagramSymbol, PageInfo } from "../api";
import { busBar, elementKey, elementRef, glyphOf, pageBox, pagesFor, projectGeo } from "./diagram";

const sym = (over: Partial<DiagramSymbol>): DiagramSymbol => ({
  id: "s",
  symbol: "TermStrip",
  x: 50,
  y: 30,
  rot: 0,
  w: 1,
  h: 1,
  element: { class: "bus", array: "bus_array", uid: 2 },
  ...over,
});

describe("operator diagram helpers", () => {
  it("finds the case element of a symbol", () => {
    const network = { bus_array: [{ uid: 1 }, { uid: 2 }] };
    expect(elementRef(network, { class: "bus", array: "bus_array", uid: 2 })).toBe("network:bus_array/1");
    expect(elementRef(network, { class: "bus", array: "bus_array", uid: 9 })).toBeNull();
    expect(elementRef(network, null)).toBeNull();
    expect(elementKey("line_array", 3)).toBe("line_array:3");
  });

  it("spans bus bars over their connections", () => {
    const conns = [
      { id: "c1", points: [[20, 30], [20, 50]] as [number, number][], from: "s", to: null, element: null },
      { id: "c2", points: [[90, 0], [90, 30]] as [number, number][], from: "x", to: "s", element: null },
    ];
    expect(busBar(sym({}), conns)).toEqual([19, 30, 91, 30]);
    expect(busBar(sym({ rot: 90 }), [])).toEqual([50, 27, 50, 33]);
    expect(busBar(sym({ rot: 270, w: 2 }), [])).toEqual([50, 24, 50, 36]);
  });

  it("frames a page", () => {
    const page: DiagramPage = { id: "1", name: "p", kind: "network", symbols: [], connectors: [] };
    expect(pageBox(page)).toEqual([0, 0, 100, 100]);
    expect(pageBox({ ...page, extent: [10, 20, 110, 70] })).toEqual([5, 15, 110, 60]);
    expect(pageBox({ ...page, symbols: [sym({ x: 10, y: 10 })], connectors: [{ id: "c", points: [[30, 40]], from: null, to: null, element: null }] })).toEqual([5, 5, 30, 40]);
  });

  it("ranks pages: substation, site, network; smaller first", () => {
    const pages: PageInfo[] = [
      { id: "n", name: "net", kind: "network", symbols: 900, elements: ["bus_array:1"] },
      { id: "s2", name: "big", kind: "substation", symbols: 90, elements: ["bus_array:1"] },
      { id: "s1", name: "small", kind: "substation", symbols: 10, elements: ["bus_array:1"] },
      { id: "x", name: "other", kind: "substation", symbols: 5, elements: ["bus_array:7"] },
      { id: "t", name: "site", kind: "site", symbols: 1, elements: ["bus_array:1"] },
    ];
    expect(pagesFor(pages, ["bus_array:1"]).map((p) => p.id)).toEqual(["s1", "s2", "t", "n"]);
    expect(pagesFor(pages, [])).toEqual([]);
  });

  it("projects GPS with north up and keeps the aspect", () => {
    const pts = projectGeo(
      [
        { name: "N", lat: -20, lon: -70, buses: [] },
        { name: "S", lat: -40, lon: -70, buses: [] },
      ],
      200,
      400,
    );
    expect(pts[0]?.y ?? 0).toBeLessThan(pts[1]?.y ?? 0);
    expect(pts[0]?.x).toBeCloseTo(100);
    expect(projectGeo([], 10, 10)).toEqual([]);
  });

  it("maps PowerFactory symbols to glyphs", () => {
    expect(glyphOf(sym({}))).toBe("bus");
    expect(glyphOf(sym({ symbol: "PointTerm" }))).toBe("node");
    expect(glyphOf(sym({ symbol: "TBDummy" }))).toBe("node");
    expect(glyphOf(sym({ symbol: "CEN_HIDRO", element: { class: "generator" } }))).toBe("generator");
    expect(glyphOf(sym({ symbol: "d_load", element: { class: "demand" } }))).toBe("load");
    expect(glyphOf(sym({ symbol: "d_tr3", element: { class: "transformer" } }))).toBe("transformer3");
    expect(glyphOf(sym({ symbol: "d_tr2", element: { class: "other" } }))).toBe("transformer");
    expect(glyphOf(sym({ symbol: "d_couple", element: { class: "switch" } }))).toBe("switch");
    expect(glyphOf(sym({ symbol: "d_shunt", element: { class: "shunt" } }))).toBe("shunt");
    expect(glyphOf(sym({ symbol: "d_lin", element: { class: "line" } }))).toBe("marker");
    expect(glyphOf(sym({ symbol: "__HGRAF__", element: null }))).toBe("none");
    expect(glyphOf(sym({ symbol: "x", element: null }))).toBe("none");
  });
});
