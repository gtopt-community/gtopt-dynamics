// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Protection results of a finished run (`--protection-out`): frequency
 * tiles (nadir, RoCoF, final frequency, MW shed), the MW shed per stage,
 * and the event log on a timeline (one lane per kind of action; a click
 * moves the result cursor there) with the log as a table.
 */

import { useEffect, useMemo, useState } from "react";

import { api, type ProtectionEvent, type ProtectionResults as Results } from "../api";
import { actingEvents, EVENT_KINDS, eventKind, frequencySummary } from "../model/protections";
import { useApp } from "../store";
import { seriesColour } from "../viz/palette";
import { NotCoherentBadge } from "./NotCoherent";

const hz = (v: number, d = 3) => `${v.toFixed(d)} Hz`;

/** Fetch the run's protection outputs (null: the run wrote none). */
function useProtectionResults(run: string | null, finished: boolean): Results | null {
  const meta = useApp((s) => s.meta);
  const [res, setRes] = useState<{ run: string; data: Results | null } | null>(null);
  useEffect(() => {
    if (!meta || !run || !finished) return;
    let live = true;
    api
      .protection(meta.id, run)
      .then((data) => live && setRes({ run, data }))
      .catch(() => live && setRes({ run, data: null }));
    return () => {
      live = false;
    };
  }, [meta, run, finished]);
  return res && res.run === run ? res.data : null;
}

function Tile({ label, value, detail, t }: { label: string; value: string; detail?: string; t?: number }) {
  const setScrub = useApp((s) => s.setScrub);
  const body = (
    <>
      <span className="vlabel">{label}</span>
      <strong className="vvalue">{value}</strong>
      {detail && <span className="vwhere">{detail}</span>}
    </>
  );
  return (
    <li className="vtile s-info">
      {t !== undefined ? (
        <button type="button" title="Move the result cursor to this time" onClick={() => setScrub(t)}>
          {body}
        </button>
      ) : (
        <div>{body}</div>
      )}
    </li>
  );
}

function ShedBars({ res }: { res: Results }) {
  const rows = res.shed_by_stage;
  if (!rows.length) return <p className="meta">No load was shed.</p>;
  const max = Math.max(...rows.map((r) => r.shed_mw), 1e-9);
  return (
    <figure className="shed-bars" aria-label="Load shed by stage">
      <figcaption>Load shed by stage (MW)</figcaption>
      <ul>
        {rows.map((r) => (
          <li key={r.stage} title={`stage ${r.stage}: ${r.shed_mw.toFixed(1)} MW in ${r.operations} operation(s), ${r.t_first_s.toFixed(2)}–${r.t_last_s.toFixed(2)} s`}>
            <span className="bl">stage {r.stage}</span>
            <span className="bar-track">
              <span className="bar" style={{ width: `${(100 * r.shed_mw) / max}%`, background: seriesColour(0) }} />
            </span>
            <span className="bv">{r.shed_mw.toFixed(1)} MW</span>
          </li>
        ))}
      </ul>
    </figure>
  );
}

const W = 640;
const LANE = 26;
const PAD_L = 92;
const PAD_R = 16;

function Timeline({ events, tEnd }: { events: ProtectionEvent[]; tEnd: number }) {
  const scrubT = useApp((s) => s.scrubT);
  const setScrub = useApp((s) => s.setScrub);
  const [hover, setHover] = useState<ProtectionEvent | null>(null);
  const t1 = Math.max(tEnd, ...events.map((e) => e.t_s), 1e-6);
  const x = (t: number) => PAD_L + ((W - PAD_L - PAD_R) * t) / t1;
  const lanes = EVENT_KINDS.filter((k) => events.some((e) => eventKind(e.action) === k.kind));
  const h = lanes.length * LANE + 28;
  const ticks = Array.from({ length: 6 }, (_, i) => (t1 * i) / 5);
  return (
    <figure className="timeline" aria-label="Protection events on the time axis">
      <figcaption>
        Events
        <span className="legend">
          {lanes.map((l) => (
            <span key={l.kind}>
              <i style={{ background: seriesColour(EVENT_KINDS.indexOf(l)) }} />
              {l.label}
            </span>
          ))}
        </span>
      </figcaption>
      <svg viewBox={`0 0 ${W} ${h}`} role="img" aria-label="event timeline" onMouseLeave={() => setHover(null)}>
        {ticks.map((t) => (
          <g key={t}>
            <line x1={x(t)} x2={x(t)} y1={4} y2={h - 22} className="grid" />
            <text x={x(t)} y={h - 8} className="tick" textAnchor="middle">
              {Number(t.toFixed(2))} s
            </text>
          </g>
        ))}
        {lanes.map((l, i) => (
          <text key={l.kind} x={PAD_L - 8} y={i * LANE + LANE / 2 + 8} className="lane" textAnchor="end">
            {l.label}
          </text>
        ))}
        {scrubT !== null && <line x1={x(scrubT)} x2={x(scrubT)} y1={2} y2={h - 22} className="cursor" />}
        {events.map((e, n) => {
          const lane = lanes.findIndex((l) => l.kind === eventKind(e.action));
          const cy = lane * LANE + LANE / 2 + 4;
          const colour = seriesColour(EVENT_KINDS.findIndex((k) => k.kind === eventKind(e.action)));
          return (
            <g key={n} className="ev" onMouseEnter={() => setHover(e)} onClick={() => setScrub(e.t_s)}>
              <circle cx={x(e.t_s)} cy={cy} r={11} className="hit" />
              <circle cx={x(e.t_s)} cy={cy} r={5} fill={colour} className={e.action === "pickup" || e.action === "reset" ? "faint" : ""} />
            </g>
          );
        })}
      </svg>
      <div className="tl-tip" aria-live="polite">
        {hover
          ? `${hover.t_s.toFixed(3)} s · ${hover.device}${hover.stage >= 0 ? ` stage ${hover.stage}` : ""} · ${hover.action} ${hover.target}${hover.amount_mw ? ` · ${hover.amount_mw.toFixed(1)} MW` : ""}`
          : "Point at an event; a click moves the result cursor there."}
      </div>
    </figure>
  );
}

export function ProtectionResults({ run, finished, tEnd, notCoherent = null }: { run: string | null; finished: boolean; tEnd: number; notCoherent?: string | null }) {
  const res = useProtectionResults(run, finished);
  const setScrub = useApp((s) => s.setScrub);
  const [all, setAll] = useState(false);
  const summary = useMemo(() => (res ? frequencySummary(res.frequency_metrics, res.shed_by_stage) : null), [res]);
  if (!res || !summary) return null;
  const shown = all ? res.events : actingEvents(res.events);
  const ops = res.shed_by_stage.reduce((s, r) => s + r.operations, 0);
  const signal = (s: string) => s.replace(/\.f$/, "").replace(/\.dw$/, " (speed)");
  return (
    <section className="protection-results" aria-label="Protection results">
      <h4>
        Protections and frequency
        <small className="meta">from the engine's frequency meters (washout-filtered bus angle)</small>
        <NotCoherentBadge reason={notCoherent} />
      </h4>
      <ul className="vtiles">
        {summary.nadir && <Tile label="Frequency nadir" value={hz(summary.nadir.nadir_hz)} detail={`${signal(summary.nadir.signal)} · t = ${summary.nadir.t_nadir_s.toFixed(2)} s`} t={summary.nadir.t_nadir_s} />}
        {summary.rocof && <Tile label="RoCoF (steepest)" value={`${summary.rocof.rocof_hz_s.toFixed(3)} Hz/s`} detail={`${signal(summary.rocof.signal)} · window ending t = ${summary.rocof.t_rocof_s.toFixed(2)} s`} t={summary.rocof.t_rocof_s} />}
        {summary.final && <Tile label="Final frequency (quasi-steady)" value={hz(summary.final.f_qss_hz)} detail={signal(summary.final.signal)} />}
        <Tile label="Load shed" value={`${summary.shedMw.toFixed(1)} MW`} detail={`${ops} operation(s) in ${res.shed_by_stage.length} stage(s)`} />
      </ul>
      <div className="prot-charts">
        <ShedBars res={res} />
        {res.events.length > 0 && <Timeline events={res.events} tEnd={tEnd} />}
      </div>
      {res.events.length > 0 && (
        <details className="event-log">
          <summary>
            Event log ({shown.length}
            {all ? "" : " acting"})
          </summary>
          <label className="meta">
            <input type="checkbox" checked={all} onChange={(e) => setAll(e.target.checked)} /> include relay pickups and resets
          </label>
          <table className="plain">
            <thead>
              <tr>
                <th scope="col" className="num">t (s)</th>
                <th scope="col">Device</th>
                <th scope="col" className="num">Stage</th>
                <th scope="col">Action</th>
                <th scope="col">Target</th>
                <th scope="col" className="num">MW</th>
                <th scope="col">Detail</th>
              </tr>
            </thead>
            <tbody>
              {shown.map((e, n) => (
                <tr key={n} onClick={() => setScrub(e.t_s)} className="clickable">
                  <td className="num">{e.t_s.toFixed(3)}</td>
                  <td>{e.device}</td>
                  <td className="num">{e.stage >= 0 ? e.stage : ""}</td>
                  <td>{e.action}</td>
                  <td>{e.target}</td>
                  <td className="num">{e.amount_mw ? e.amount_mw.toFixed(1) : ""}</td>
                  <td>{e.detail ?? ""}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </details>
      )}
    </section>
  );
}
