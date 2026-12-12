// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Status scale of verdict tiles (dataviz status palette: reserved
 * colours, never reused for series, always shown with an icon and a
 * word).
 */

import type { VerdictStatus } from "../api";

export const STATUS_ORDER: VerdictStatus[] = ["critical", "serious", "warning", "good", "info"];

export const STATUS_WORD: Record<VerdictStatus, string> = {
  good: "Good",
  warning: "Warning",
  serious: "Serious",
  critical: "Critical",
  info: "Not judged",
};

/** Worst status of a list (info only when nothing was judged). */
export function worstStatus(list: VerdictStatus[]): VerdictStatus {
  for (const s of STATUS_ORDER) if (list.includes(s)) return s;
  return "info";
}

/** Value text with a sensible precision: 3 significant digits, tiny values in e-notation. */
export function formatVerdictValue(value: number | null | undefined, unit = ""): string {
  if (value === null || value === undefined || !Number.isFinite(value)) return "—";
  const abs = Math.abs(value);
  const text = abs !== 0 && (abs < 1e-3 || abs >= 1e5) ? value.toExponential(1) : String(Number(value.toPrecision(3)));
  const u = unit === "%" ? "%" : unit ? ` ${unit}` : "";
  return `${text.replaceAll("-", "−")}${u}`;
}

/** Tick text: 3 significant digits, e-notation for tiny / huge values, no "-0". */
export function tickLabel(v: number): string {
  if (v === 0 || Math.abs(v) < 1e-12) return "0";
  const a = Math.abs(v);
  const text = a < 1e-3 || a >= 1e5 ? v.toExponential(1) : String(Number(v.toPrecision(3)));
  return text.replaceAll("-", "−");
}
