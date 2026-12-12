// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Health steps as small status icons (lists) or as a labelled checklist (plant view). */

import type { Step } from "../model/health";
import { STATUS_WORD } from "../viz/status";
import { StatusIcon } from "./Verdicts";
import { NotCoherentBadge } from "./NotCoherent";

export function HealthIcons({ steps }: { steps: Step[] }) {
  const text = steps.map((s) => `${s.label}: ${STATUS_WORD[s.status].toLowerCase()}${s.detail ? ` (${s.detail})` : ""}`).join("; ");
  return (
    <span className="health-icons" title={text} aria-label={text} role="img">
      {steps.map((s) => (
        <StatusIcon key={s.id} status={s.status} size={11} />
      ))}
    </span>
  );
}

export function HealthChecklist({ steps, run, notCoherent = null }: { steps: Step[]; run: string | null; notCoherent?: string | null }) {
  return (
    <ol className="health-list" aria-label="Health">
      {steps.map((s) => (
        <li key={s.id} className={`s-${s.status}`}>
          <StatusIcon status={s.status} size={14} />
          <span className="hl-label">{s.label}</span>
          <span className="hl-word">{STATUS_WORD[s.status]}</span>
          <span className="hl-detail">{s.detail}</span>
        </li>
      ))}
      {run && (
        <li className="hl-run meta">
          from run {run} <NotCoherentBadge reason={notCoherent} compact />
        </li>
      )}
    </ol>
  );
}
