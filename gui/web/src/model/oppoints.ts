// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Operating points of a workspace (gtopt --emit-operating-points, §4.5). */

import { useCallback, useEffect, useState } from "react";

import { api, type OpPointInfo, type OpPointList, type RunOptions } from "../api";
import { useApp } from "../store";

/** The GUI's own fingerprint, used only until gtopt's is installed. */

export const pointLabel = (p: OpPointInfo) =>
  [p.scenario !== null ? `scenario ${p.scenario}` : null, p.stage !== null ? `stage ${p.stage}` : null, p.block !== null ? `block ${p.block}` : null]
    .filter(Boolean)
    .join(" · ") || p.id;

export const shortFingerprint = (fp: string) => (fp ? `${fp.slice(0, fp.lastIndexOf(":") + 1)}${fp.slice(fp.lastIndexOf(":") + 1, fp.lastIndexOf(":") + 13)}…` : "none");

/** Whether the options may start a run (a chosen mismatching point needs the override). */
export function pointBlocks(list: OpPointList | null, opts: RunOptions): boolean {
  const p = list?.points.find((x) => x.id === opts.operating_point);
  return p !== undefined && p.match !== "match" && !opts.allow_network_mismatch;
}

/** The workspace's operating points, reloadable. */
export function useOpPoints(): [OpPointList | null, () => void] {
  const meta = useApp((s) => s.meta);
  const [list, setList] = useState<OpPointList | null>(null);
  const [tick, setTick] = useState(0);
  useEffect(() => {
    if (!meta) return;
    let live = true;
    api.operatingPoints(meta.id).then(
      (l) => live && setList(l),
      () => undefined,
    );
    return () => {
      live = false;
    };
  }, [meta, tick]);
  return [list, useCallback(() => setTick((t) => t + 1), [])];
}

/** Why ``run`` is NOT COHERENT with its case (null: coherent, or no run). */
export function useNotCoherent(run: string | null): string | null {
  const meta = useApp((s) => s.meta);
  const [state, setState] = useState<{ run: string; reason: string | null } | null>(null);
  useEffect(() => {
    if (!meta || !run) return;
    let live = true;
    api.runs(meta.id).then(
      (rs) => live && setState({ run, reason: rs.find((r) => r.id === run)?.not_coherent ?? null }),
      () => undefined,
    );
    return () => {
      live = false;
    };
  }, [meta, run]);
  return state?.run === run ? state.reason : null;
}
