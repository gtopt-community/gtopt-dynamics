// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Verdict of a comparison against a tolerance (same status scale as run verdicts). */

import type { CompareResult, VerdictStatus } from "../api";

export interface CompareVerdict {
  status: VerdictStatus;
  detail: string;
  /** max |error| as a percentage of A's range (null when A is flat) */
  relMax: number | null;
}

export function compareVerdict(r: Pick<CompareResult, "a" | "max_abs" | "rms">, tol: number | null): CompareVerdict {
  const lo = Math.min(...r.a);
  const hi = Math.max(...r.a);
  const range = hi - lo;
  const relMax = Number.isFinite(range) && range > 0 ? (100 * r.max_abs) / range : null;
  if (tol === null || !(tol > 0)) return { status: "info", detail: "set a tolerance to judge the match", relMax };
  if (r.max_abs <= tol) return { status: "good", detail: "within the tolerance everywhere", relMax };
  if (r.rms <= tol) return { status: "warning", detail: "within the tolerance on RMS, the peak error exceeds it", relMax };
  if (r.rms <= 2 * tol) return { status: "serious", detail: "RMS error above the tolerance", relMax };
  return { status: "critical", detail: "RMS error above twice the tolerance: the series do not match", relMax };
}
