// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Run panel: options, start (refused while the input check has errors),
 * progress from the engine status document, Stop (SIGTERM), Checkpoint
 * (SIGUSR1), Kill (SIGKILL, confirmed).  No timeout: a run ends when the
 * engine ends or the user stops it.
 */

import { useCallback, useEffect, useRef, useState } from "react";

import { api, ApiError, type RunDetail, type RunInfo, type RunOptions } from "../api";
import { useIssues } from "../hooks";
import { RUN_DEFAULTS, useApp } from "../store";
import { pointBlocks, useOpPoints } from "../model/oppoints";
import { NotCoherentBadge } from "./NotCoherent";
import { OpPointPicker } from "./OpPointPicker";
import { ProtectionResults } from "./ProtectionResults";
import { Verdicts } from "./Verdicts";

const ACTIVE = new Set(["queued", "running"]);

const numOrNull = (s: string) => (s.trim() === "" || Number.isNaN(Number(s)) ? null : Number(s));

const fmtS = (v: number | undefined) => (v === undefined ? "—" : v < 1 ? `${(v * 1000).toFixed(0)} ms` : `${v.toFixed(2)} s`);

export function RunPanel() {
  const meta = useApp((s) => s.meta);
  const health = useApp((s) => s.health);
  const activeRun = useApp((s) => s.activeRun);
  const setActiveRun = useApp((s) => s.setActiveRun);
  const setDock = useApp((s) => s.setDock);
  const setError = useApp((s) => s.setError);
  const saved = useApp((s) => s.saved);
  const network = useApp((s) => s.network);
  const dynamic = useApp((s) => s.dynamic);
  const save = useApp((s) => s.save);
  const { errors } = useIssues();
  // in the store: quick tests raise the horizon to let the disturbance settle
  const opts = useApp((st) => st.runOptions) ?? RUN_DEFAULTS;
  const setOpts = useApp((st) => st.setRunOptions);
  const [runs, setRuns] = useState<RunInfo[]>([]);
  const [detail, setDetail] = useState<RunDetail | null>(null);
  const loadHealth = useApp((st) => st.loadHealth);
  const [logState, setLogState] = useState({ run: "", text: "" });
  const log = logState.run === activeRun ? logState.text : "";
  const logOffset = useRef(0);
  const [confirmKill, setConfirmKill] = useState(false);
  const [points, reloadPoints] = useOpPoints();
  const dirty = saved !== null && (saved.network !== network || saved.dynamic !== dynamic);

  const refresh = useCallback(() => {
    if (meta) api.runs(meta.id).then(setRuns, () => undefined);
  }, [meta]);
  useEffect(() => {
    if (!meta) return;
    let live = true;
    api.runs(meta.id).then((r) => live && setRuns(r), () => undefined);
    return () => {
      live = false;
    };
  }, [meta]);

  // Poll the active run while it is alive; the log is fetched incrementally.
  useEffect(() => {
    if (!meta || !activeRun) return;
    let live = true;
    logOffset.current = 0;
    const run = activeRun;
    const tick = async () => {
      try {
        const d = await api.run(meta.id, activeRun, logOffset.current);
        if (!live) return;
        setDetail(d);
        setLogState((l) => ({ run, text: ((l.run === run ? l.text : "") + d.log).slice(-60000) }));
        logOffset.current = d.log_offset;
        if (ACTIVE.has(d.state)) setTimeout(() => void tick(), 500);
        else {
          refresh();
          if (d.state === "finished" || d.state === "stopped") void loadHealth(run);
        }
      } catch (e) {
        if (live) setError(String(e));
      }
    };
    void tick();
    return () => {
      live = false;
    };
  }, [meta, activeRun, refresh, setError, loadHealth]);

  if (!meta) return null;

  const start = async () => {
    try {
      if (dirty) await save();
      const info = await api.startRun(meta.id, opts);
      setActiveRun(info.id);
      refresh();
    } catch (e) {
      if (e instanceof ApiError && e.status === 409) {
        setError(e.message);
      } else if (e instanceof ApiError && e.status === 422) {
        setDock("problems");
        setError("The input check failed: fix the problems first.");
      } else setError(e instanceof Error ? e.message : String(e));
    }
  };
  const signal = async (action: "stop" | "checkpoint" | "kill") => {
    if (!activeRun) return;
    try {
      await api.signal(meta.id, activeRun, action, action === "kill");
    } catch (e) {
      setError(e instanceof Error ? e.message : String(e));
    }
    setConfirmKill(false);
  };
  const running = detail !== null && ACTIVE.has(detail.state);
  const pct = Math.round(100 * (detail?.progress ?? 0));
  const status = detail?.status;

  return (
    <div className="runpanel">
      <form
        className="runopts"
        onSubmit={(e) => {
          e.preventDefault();
          void start();
        }}
      >
        <label htmlFor="run-solver">Solver</label>
        <select id="run-solver" value={opts.solver} onChange={(e) => setOpts({ ...opts, solver: e.target.value as RunOptions["solver"] })}>
          <option value="bdf">BDF (variable order)</option>
          <option value="trap">Trapezoidal</option>
          <option value="cheb">Chebyshev</option>
        </select>
        <label htmlFor="run-tend">Horizon</label>
        <span className="with-unit">
          <input id="run-tend" type="text" inputMode="decimal" value={opts.t_end} onChange={(e) => setOpts({ ...opts, t_end: numOrNull(e.target.value) ?? 0 })} />
          <span className="unit">s</span>
        </span>
        <label htmlFor="run-rtol">rtol</label>
        <input id="run-rtol" type="text" placeholder="engine default" value={opts.rtol ?? ""} onChange={(e) => setOpts({ ...opts, rtol: numOrNull(e.target.value) })} />
        <label htmlFor="run-atol">atol</label>
        <input id="run-atol" type="text" placeholder="engine default" value={opts.atol ?? ""} onChange={(e) => setOpts({ ...opts, atol: numOrNull(e.target.value) })} />
        <label htmlFor="run-hmax">Max step</label>
        <span className="with-unit">
          <input id="run-hmax" type="text" placeholder="engine default" value={opts.h_max ?? ""} onChange={(e) => setOpts({ ...opts, h_max: numOrNull(e.target.value) })} />
          <span className="unit">s</span>
        </span>
        <label htmlFor="run-lu">Linear solver</label>
        <select id="run-lu" value={opts.lu} onChange={(e) => setOpts({ ...opts, lu: e.target.value })}>
          <option value="builtin">builtin</option>
          <option value="auto">auto</option>
          <option value="klu">KLU</option>
          <option value="superlu">SuperLU</option>
          <option value="eigen">Eigen</option>
        </select>
        <OpPointPicker opts={opts} setOpts={setOpts} list={points} reload={reloadPoints} />
        <div className="run-actions">
          <button
            type="submit"
            className="primary"
            disabled={errors > 0 || running || !health?.engine || pointBlocks(points, opts)}
            title={errors ? `${errors} input errors` : pointBlocks(points, opts) ? "the operating point's network differs from the case" : ""}
          >
            {dirty ? "Save and run" : "Run"}
          </button>
          {errors > 0 && <span className="msg error">{errors} input errors block the run</span>}
          {!health?.engine && <span className="msg error">No gtopt_stab engine found (set GTOPT_STAB_BIN)</span>}
        </div>
      </form>

      <div className="runstate">
        {detail ? (
          <>
            <div className="runhead">
              <strong>{detail.options.label ?? detail.id}</strong>
              <span className={`state st-${detail.state}`}>{detail.state}</span>
              <NotCoherentBadge reason={detail.not_coherent} />
              <span className="meta">
                {detail.options.solver} · {detail.options.t_end} s
                {status && typeof status.sim_time === "number" ? ` · t = ${status.sim_time.toFixed(3)} s` : ""}
              </span>
            </div>
            {(detail.notes ?? []).length > 0 && (
              <ul className="runnotes" aria-label="Run notes">
                {(detail.notes ?? []).map((n) => (
                  <li key={n}>{n}</li>
                ))}
              </ul>
            )}
            <div className="progress" role="progressbar" aria-valuenow={pct} aria-valuemin={0} aria-valuemax={100} aria-label="Run progress">
              <span style={{ width: `${pct}%` }} />
              <em>{pct} %</em>
            </div>
            <div className="run-actions">
              <button type="button" disabled={!running} onClick={() => void signal("stop")} title="SIGTERM: the engine writes the partial trajectory and status">
                Stop
              </button>
              {health?.can_checkpoint && (
                <button type="button" disabled={!running} onClick={() => void signal("checkpoint")} title="SIGUSR1: write a checkpoint and continue">
                  Checkpoint
                </button>
              )}
              {running &&
                (confirmKill ? (
                  <span className="confirm">
                    Kill the engine without writing results?
                    <button type="button" className="danger" onClick={() => void signal("kill")}>
                      Kill
                    </button>
                    <button type="button" onClick={() => setConfirmKill(false)}>
                      Cancel
                    </button>
                  </span>
                ) : (
                  <button type="button" className="danger" onClick={() => setConfirmKill(true)}>
                    Kill…
                  </button>
                ))}
              {detail.state === "finished" && (
                <button type="button" className="primary" onClick={() => setDock("plots")}>
                  Plot results
                </button>
              )}
            </div>
            {detail.error && <div className="msg error">{detail.error}</div>}
            {detail.phases && (
              <p className="meta phases" aria-label="Engine phases">
                Engine time: load {fmtS(detail.phases.load_s)} · build + init {fmtS(detail.phases.build_s)} · integrate{" "}
                {fmtS(detail.phases.integrate_s)} · write {fmtS(detail.phases.write_s)}
              </p>
            )}
            <Verdicts check={detail.output_check} notCoherent={detail.not_coherent} />
            <ProtectionResults run={activeRun} finished={detail.state === "finished"} tEnd={detail.options.t_end} notCoherent={detail.not_coherent} />
            <pre className="log" aria-label="Engine log">{log}</pre>
          </>
        ) : (
          <p className="meta">No run selected.</p>
        )}
      </div>

      <div className="runlist">
        <h4>Runs</h4>
        <ul>
          {runs.map((r) => (
            <li key={r.id}>
              <button type="button" className={`row ${r.id === activeRun ? "active" : ""}`} onClick={() => setActiveRun(r.id)}>
                <span className={`state st-${r.state}`}>{r.state}</span>
                {r.id}
                <span className="meta">
                  {r.options.solver} {r.options.t_end} s
                </span>
              </button>
            </li>
          ))}
        </ul>
      </div>
    </div>
  );
}
