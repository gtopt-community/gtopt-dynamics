// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Operating point of a run, chosen among the points gtopt wrote for this
 * case (scenario, stage, block).  The point's network fingerprint must be
 * the case's: otherwise the run is refused unless the mismatch is allowed,
 * which the run records (docs/gtopt-integration.md §4.3, §4.5).
 */

import { useState } from "react";

import { api, type FingerprintMatch, type OpPointList, type RunOptions } from "../api";
import { pointLabel, shortFingerprint } from "../model/oppoints";
import type { VerdictStatus } from "../api";
import { useApp } from "../store";
import { StatusIcon } from "./Verdicts";

const MATCH: Record<FingerprintMatch, { status: VerdictStatus; text: string }> = {
  match: { status: "good", text: "network matches the case" },
  mismatch: { status: "critical", text: "network differs from the case" },
  unknown: { status: "warning", text: "cannot verify the network here" },
};

export function OpPointPicker({ opts, setOpts, list, reload }: { opts: RunOptions; setOpts: (o: RunOptions) => void; list: OpPointList | null; reload: () => void }) {
  const meta = useApp((s) => s.meta);
  const setError = useApp((s) => s.setError);
  const [path, setPath] = useState("");
  const chosen = list?.points.find((p) => p.id === opts.operating_point) ?? null;
  if (!meta) return null;
  const importPath = async () => {
    try {
      await api.importPoints(meta.id, path);
      setPath("");
      reload();
    } catch (e) {
      setError(e instanceof Error ? e.message : String(e));
    }
  };
  const upload = async (f: File | undefined) => {
    if (!f) return;
    try {
      await api.uploadPoints(meta.id, f);
      reload();
    } catch (e) {
      setError(e instanceof Error ? e.message : String(e));
    }
  };
  return (
    <fieldset className="oppoint">
      <legend>Start from</legend>
      <label htmlFor="run-op" className="sr-only">
        Operating point from gtopt
      </label>
      <div className="oppoint-body">
        <select
          id="run-op"
          value={opts.operating_point ?? ""}
          onChange={(e) => setOpts({ ...opts, operating_point: e.target.value || null, allow_network_mismatch: false })}
        >
          <option value="">the case as saved</option>
          {(list?.points ?? []).map((p) => (
            <option key={p.id} value={p.id}>
              {pointLabel(p)} ({p.source}){p.match === "match" ? "" : p.match === "mismatch" ? " — network differs" : " — unverified"}
            </option>
          ))}
        </select>
        <div className="fp meta" title={chosen?.case_fingerprint ?? list?.case_fingerprint ?? undefined}>
          case network {shortFingerprint(chosen?.case_fingerprint || list?.case_fingerprint || "")}
        </div>
        {list?.unavailable && (
          <div className="msg warning fpnote">
            The case&apos;s network fingerprint is unknown, so no point can be verified: {list.unavailable}
          </div>
        )}
        {chosen && (
          <div className={`fpcheck s-${MATCH[chosen.match].status}`} aria-label="Fingerprint check">
            <StatusIcon status={MATCH[chosen.match].status} size={14} />
            <span>{MATCH[chosen.match].text}</span>
            <span className="meta" title={chosen.fingerprint}>
              point {shortFingerprint(chosen.fingerprint)}
            </span>
            {chosen.out_of_service > 0 && <span className="meta">{chosen.out_of_service} unit(s) out of service</span>}
          </div>
        )}
        {chosen && chosen.match !== "match" && (
          <label className="allow">
            <input
              type="checkbox"
              checked={opts.allow_network_mismatch === true}
              onChange={(e) => setOpts({ ...opts, allow_network_mismatch: e.target.checked })}
            />
            run anyway (the run records the mismatch)
          </label>
        )}
        <div className="opimport">
          <input
            type="text"
            aria-label="gtopt output directory"
            placeholder="gtopt output dir or file…"
            value={path}
            onChange={(e) => setPath(e.target.value)}
          />
          <button type="button" disabled={!path} onClick={() => void importPath()}>
            Import
          </button>
          <label className="button">
            Upload
            <input type="file" accept=".json" hidden onChange={(e) => void upload(e.target.files?.[0])} />
          </label>
        </div>
      </div>
    </fieldset>
  );
}
