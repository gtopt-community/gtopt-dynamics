// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Chart colours (dataviz reference palette, validated): categorical slots
 * in fixed order, light and dark steps; colour follows the series, not its
 * rank, so a series keeps its slot while others come and go.
 */

export const SERIES_LIGHT = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"];
export const SERIES_DARK = ["#338ced", "#e76624", "#00a888", "#d28e05", "#e24d8b", "#0aac23", "#9887ef", "#eb6263"];
export const MAX_SERIES = SERIES_LIGHT.length;

export function isDark(): boolean {
  const theme = document.documentElement.dataset.theme;
  if (theme === "dark") return true;
  if (theme === "light") return false;
  return window.matchMedia?.("(prefers-color-scheme: dark)").matches ?? false;
}

export const seriesColour = (slot: number) => (isDark() ? SERIES_DARK : SERIES_LIGHT)[slot % MAX_SERIES] ?? "#888";

/** Keep each column's slot; give a new column the lowest free slot. */
export function assignSlots(previous: Map<string, number>, columns: string[]): Map<string, number> {
  const out = new Map<string, number>();
  for (const c of columns) {
    const slot = previous.get(c);
    if (slot !== undefined) out.set(c, slot);
  }
  for (const c of columns) {
    if (out.has(c)) continue;
    const used = new Set(out.values());
    let slot = 0;
    while (used.has(slot)) slot++;
    out.set(c, slot);
  }
  return out;
}

/** Group columns into charts by unit (one y axis per chart, never two). */
export function groupByUnit<T extends { name: string; unit?: string | null }>(cols: T[]): [string, T[]][] {
  const groups = new Map<string, T[]>();
  for (const c of cols) {
    const unit = c.unit ?? "value";
    groups.set(unit, [...(groups.get(unit) ?? []), c]);
  }
  return [...groups.entries()];
}

/** Linear interpolation of y(t) at time t (sorted t). */
export function valueAt(t: ArrayLike<number>, y: ArrayLike<number>, at: number): number | null {
  const n = t.length;
  if (!n) return null;
  const t0 = t[0] ?? 0;
  if (at <= t0) return y[0] ?? null;
  let lo = 0;
  let hi = n - 1;
  if (at >= (t[hi] ?? 0)) return y[hi] ?? null;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if ((t[mid] ?? 0) <= at) lo = mid;
    else hi = mid;
  }
  const ta = t[lo] ?? 0;
  const tb = t[hi] ?? 0;
  const ya = y[lo] ?? 0;
  const yb = y[hi] ?? 0;
  return tb === ta ? ya : ya + ((yb - ya) * (at - ta)) / (tb - ta);
}
