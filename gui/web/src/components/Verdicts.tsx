// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Verdict tiles of a finished run: one stat tile per indicator, its
 * status as icon + word (status colours are reserved for this), the
 * reason in words, and where / when it happened.  A tile with a time
 * moves the result cursor there.
 */

import type { OutputCheck, VerdictStatus } from "../api";
import { NotCoherentBadge } from "./NotCoherent";
import { useApp } from "../store";
import { formatVerdictValue, STATUS_WORD, worstStatus } from "../viz/status";

export function StatusIcon({ status, size = 16 }: { status: VerdictStatus; size?: number }) {
  const common = { width: size, height: size, viewBox: "0 0 16 16", "aria-hidden": true, className: `sicon s-${status}` } as const;
  switch (status) {
    case "good":
      return (
        <svg {...common}>
          <circle cx="8" cy="8" r="7" />
          <path d="M4.5 8.2l2.2 2.2 4.8-4.8" className="glyph" />
        </svg>
      );
    case "warning":
      return (
        <svg {...common}>
          <path d="M8 1.5L15 14H1z" />
          <path d="M8 6v4M8 11.6v.4" className="glyph dark" />
        </svg>
      );
    case "serious":
      return (
        <svg {...common}>
          <path d="M8 1l7 7-7 7-7-7z" />
          <path d="M8 4.8v4M8 10.8v.4" className="glyph" />
        </svg>
      );
    case "critical":
      return (
        <svg {...common}>
          <path d="M5 1h6l4 4v6l-4 4H5l-4-4V5z" />
          <path d="M5.5 5.5l5 5M10.5 5.5l-5 5" className="glyph" />
        </svg>
      );
    default:
      return (
        <svg {...common}>
          <circle cx="8" cy="8" r="7" />
          <path d="M8 7v4.5M8 4.6v.4" className="glyph" />
        </svg>
      );
  }
}

export function Verdicts({ check, notCoherent = null }: { check: OutputCheck | null; notCoherent?: string | null }) {
  const setScrub = useApp((s) => s.setScrub);
  const verdicts = check?.verdicts ?? [];
  if (!check || (!verdicts.length && !(check.issues ?? []).length)) return null;
  const worst = worstStatus(verdicts.map((v) => v.status));
  return (
    <section className="verdicts" aria-label="Run verdicts">
      <h4>
        Verdicts
        <span className={`status-chip s-${worst}`}>
          <StatusIcon status={worst} />
          {worst === "info" ? "nothing judged" : `worst: ${STATUS_WORD[worst].toLowerCase()}`}
        </span>
        <small className="meta">screening indicators, not a grid-code check</small>
        <NotCoherentBadge reason={notCoherent} />
      </h4>
      <ul className="vtiles">
        {verdicts.map((v) => {
          const where = [v.element, typeof v.t === "number" ? `t = ${v.t.toFixed(2)} s` : null].filter(Boolean).join(" · ");
          const body = (
            <>
              <span className="vlabel">{v.label}</span>
              <strong className="vvalue">{formatVerdictValue(v.value, v.unit)}</strong>
              <span className={`status-chip s-${v.status}`}>
                <StatusIcon status={v.status} />
                {STATUS_WORD[v.status]}
              </span>
              {v.detail && <span className="vdetail">{v.detail}</span>}
              {where && <span className="vwhere">{where}</span>}
              <NotCoherentBadge reason={notCoherent} compact />
            </>
          );
          return (
            <li key={v.id} className={`vtile s-${v.status}`} data-verdict={v.id}>
              {typeof v.t === "number" ? (
                <button type="button" title="Move the result cursor to this time" onClick={() => setScrub(v.t ?? null)}>
                  {body}
                </button>
              ) : (
                <div>{body}</div>
              )}
            </li>
          );
        })}
      </ul>
      {(check.issues ?? []).map((i, n) => (
        <div key={n} className={`msg ${i.severity}`}>
          {i.element ? `${i.element}: ` : ""}
          {i.message}
        </div>
      ))}
    </section>
  );
}
