// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Coherence with gtopt (docs/gtopt-integration.md §4.3): the seven checks
 * V1-V7, all from gtopt's coherence report (imported with the operating
 * points); without one each row says what it needs.  The GUI recomputes
 * none of them (docs/gtopt-integration-review.md).
 */

import { useEffect, useState } from "react";

import { api, type Coherence as CoherenceData, type CoherenceStatus, type VerdictStatus } from "../api";
import { useApp } from "../store";
import { STATUS_WORD } from "../viz/status";
import { StatusIcon } from "./Verdicts";

const ICON: Record<CoherenceStatus, VerdictStatus> = {
  good: "good",
  warning: "warning",
  critical: "critical",
  not_available: "info",
};
const SOURCE: Record<string, string> = { gtopt: "gtopt's report", "": "" };

export function Coherence() {
  const meta = useApp((s) => s.meta);
  const saved = useApp((s) => s.saved);
  const point = useApp((s) => s.runOptions?.operating_point ?? null);
  const setDock = useApp((s) => s.setDock);
  const [data, setData] = useState<CoherenceData | null>(null);
  const [error, setError] = useState("");
  useEffect(() => {
    if (!meta) return;
    let live = true;
    api.coherence(meta.id, point).then(
      (d) => {
        if (!live) return;
        setData(d);
        setError("");
      },
      (e: unknown) => live && setError(e instanceof Error ? e.message : String(e)),
    );
    return () => {
      live = false;
    };
  }, [meta, point, saved]);
  if (!meta) return null;
  return (
    <section className="coherence" aria-label="Coherence with gtopt">
      <div className="coh-head">
        <span>
          Operating point: <strong>{point ?? "none chosen"}</strong>{" "}
          <button type="button" className="link" onClick={() => setDock("run")}>
            choose…
          </button>
        </span>
        <span className="meta">{data?.report ? `gtopt report: ${data.report}` : "no gtopt coherence report imported yet"}</span>
      </div>
      {error && <p className="msg error">{error}</p>}
      <table className="coh-table">
        <thead>
          <tr>
            <th scope="col">Check</th>
            <th scope="col">Verdict</th>
            <th scope="col">Findings</th>
            <th scope="col">From</th>
          </tr>
        </thead>
        <tbody>
          {(data?.rows ?? []).map((r) => (
            <tr key={r.id} data-check={r.id} className={`s-${ICON[r.status]}`}>
              <th scope="row">
                <span className="coh-id">{r.id}</span> {r.title}
                <div className="meta">{r.what}</div>
              </th>
              <td>
                <span className={`status-chip s-${ICON[r.status]}`}>
                  <StatusIcon status={ICON[r.status]} size={14} />
                  {r.status === "not_available" ? "Not available" : STATUS_WORD[ICON[r.status]]}
                </span>
              </td>
              <td>
                <div>{r.summary}</div>
                {r.issues.length > 0 && !(r.issues.length === 1 && r.issues[0]?.message === r.summary) && (
                  <ul className="coh-issues">
                    {r.issues.slice(0, 6).map((i, n) => (
                      <li key={n} className={`sev-${i.severity}`}>
                        {i.message}
                      </li>
                    ))}
                    {r.issues.length > 6 && <li className="meta">… {r.issues.length - 6} more</li>}
                  </ul>
                )}
              </td>
              <td className="meta">{SOURCE[r.source] ?? r.source}</td>
            </tr>
          ))}
        </tbody>
      </table>
    </section>
  );
}
