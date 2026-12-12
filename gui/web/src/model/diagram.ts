// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Operator diagrams (pf2gtopt `diagram.json`): pure helpers to draw a
 * PowerFactory page and to link it with the case.  Coordinates are the
 * sheet's units with y down, as SVG.
 */

import type { DiagramConnector, DiagramElement, DiagramPage, DiagramSymbol, GeoSubstation, PageInfo } from "../api";
import type { Document } from "../schema/types";
import { items, refId } from "./case";

/** Element ref id ("network:bus_array/3") of a diagram element, by array + uid. */
export function elementRef(network: Document, el: DiagramElement | null): string | null {
  if (!el?.array || typeof el.uid !== "number") return null;
  const index = items(network, el.array).findIndex((e) => e.uid === el.uid);
  return index < 0 ? null : refId({ doc: "network", key: el.array, index });
}

/** "<array>:<uid>" key of a case element (matches PageInfo.elements). */
export function elementKey(array: string, uid: number): string {
  return `${array}:${uid}`;
}

/**
 * Bus bar segment of a terminal symbol: along its axis (rotation 0 =
 * horizontal), spanning the connector ends that touch it, at least the
 * symbol's own length.
 */
export function busBar(sym: DiagramSymbol, connectors: DiagramConnector[]): [number, number, number, number] {
  const vertical = Math.round(((sym.rot % 180) + 180) % 180) === 90;
  const half = Math.max(2, 3 * (sym.w || 1));
  let lo = (vertical ? sym.y : sym.x) - half;
  let hi = (vertical ? sym.y : sym.x) + half;
  for (const c of connectors) {
    const ends: [number, number][] = [];
    if (c.from === sym.id && c.points[0]) ends.push(c.points[0]);
    if (c.to === sym.id && c.points.length) {
      const last = c.points[c.points.length - 1];
      if (last) ends.push(last);
    }
    for (const [x, y] of ends) {
      const along = vertical ? y : x;
      lo = Math.min(lo, along - 1);
      hi = Math.max(hi, along + 1);
    }
  }
  return vertical ? [sym.x, lo, sym.x, hi] : [lo, sym.y, hi, sym.y];
}

/** View box of a page: its extent, else the bounds of what it draws. */
export function pageBox(page: DiagramPage): [number, number, number, number] {
  if (page.extent && page.extent.length === 4) {
    const [x0, y0, x1, y1] = page.extent;
    return [x0 - 5, y0 - 5, x1 - x0 + 10, y1 - y0 + 10];
  }
  const xs: number[] = [];
  const ys: number[] = [];
  for (const s of page.symbols) {
    xs.push(s.x);
    ys.push(s.y);
  }
  for (const c of page.connectors) {
    for (const [x, y] of c.points) {
      xs.push(x);
      ys.push(y);
    }
  }
  if (!xs.length) return [0, 0, 100, 100];
  const x0 = Math.min(...xs);
  const y0 = Math.min(...ys);
  return [x0 - 5, y0 - 5, Math.max(...xs) - x0 + 10, Math.max(...ys) - y0 + 10];
}

const KIND_RANK: Record<string, number> = { substation: 0, site: 1, network: 2 };

/**
 * Pages that draw any of the keys, most specific first (substation pages,
 * then sites, then network overviews; fewer symbols first).
 */
export function pagesFor(pages: PageInfo[], keys: string[]): PageInfo[] {
  const want = new Set(keys);
  return pages
    .filter((p) => p.elements.some((e) => want.has(e)))
    .sort((a, b) => (KIND_RANK[a.kind] ?? 3) - (KIND_RANK[b.kind] ?? 3) || a.symbols - b.symbols);
}

/** Equirectangular projection of GPS points into a w × h box (north up). */
export function projectGeo(subs: GeoSubstation[], w: number, h: number, pad = 12): { x: number; y: number }[] {
  if (!subs.length) return [];
  const lats = subs.map((s) => s.lat);
  const lons = subs.map((s) => s.lon);
  const lat0 = Math.min(...lats);
  const lat1 = Math.max(...lats);
  const lon0 = Math.min(...lons);
  const lon1 = Math.max(...lons);
  const k = Math.cos((((lat0 + lat1) / 2) * Math.PI) / 180);
  const spanX = Math.max(1e-6, (lon1 - lon0) * k);
  const spanY = Math.max(1e-6, lat1 - lat0);
  const scale = Math.min((w - 2 * pad) / spanX, (h - 2 * pad) / spanY);
  const offX = (w - spanX * scale) / 2;
  const offY = (h - spanY * scale) / 2;
  return subs.map((s) => ({ x: offX + (s.lon - lon0) * k * scale, y: offY + (lat1 - s.lat) * scale }));
}

/** Drawing family of a PowerFactory symbol name. */
export type Glyph = "bus" | "node" | "generator" | "load" | "transformer" | "transformer3" | "switch" | "shunt" | "marker" | "none";

export function glyphOf(sym: DiagramSymbol): Glyph {
  const name = sym.symbol;
  if (name.startsWith("__")) return "none";
  const cls = sym.element?.class;
  if (name === "PointTerm") return "node";
  if (cls === "bus") return name === "TBDummy" ? "node" : "bus";
  if (cls === "generator") return "generator";
  if (cls === "demand") return "load";
  if (name === "d_tr3") return "transformer3";
  if (cls === "transformer" || name.startsWith("d_tr")) return "transformer";
  if (cls === "switch") return "switch";
  if (cls === "shunt") return "shunt";
  return cls ? "marker" : "none";
}
