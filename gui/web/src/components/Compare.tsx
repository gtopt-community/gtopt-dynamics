// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Compare a run signal with another run or a reference CSV: overlay + error. */

import { useEffect, useMemo, useState } from "react";

import { api, type Column, type CompareResult, type RunInfo, type SeriesRef } from "../api";
import { useApp } from "../store";
import { compareVerdict } from "../viz/compare";
import { seriesColour } from "../viz/palette";
import { formatVerdictValue, STATUS_WORD } from "../viz/status";
import { StatusIcon } from "./Verdicts";
import { TimeChart } from "../viz/TimeChart";
import { NotCoherentBadge } from "./NotCoherent";

export function Compare() {
  const meta = useApp((s) => s.meta);
  const activeRun = useApp((s) => s.activeRun);
  const references = useApp((s) => s.references);
  const setError = useApp((s) => s.setError);
  const [runs, setRuns] = useState<RunInfo[]>([]);
  const [colsA, setColsA] = useState<Column[]>([]);
  const [refCols, setRefCols] = useState<string[]>([]);
  const [a, setA] = useState<SeriesRef>({ source: "run", column: "" });
  const [b, setB] = useState<SeriesRef>({ source: "reference", column: "" });
  const [result, setResult] = useState<CompareResult | null>(null);
  // a compared run NOT COHERENT with its case marks the comparison too
  const notCoherent =
    [a, b]
      .filter((x) => x.source === "run")
      .map((x) => runs.find((r) => r.id === (x.run ?? activeRun))?.not_coherent)
      .find(Boolean) ?? null;
  // Scale and offset stay text while typed ("-", "0.") and are parsed on Compare.
  const [scaleText, setScaleText] = useState("1");
  const [offsetText, setOffsetText] = useState("0");
  const [tolText, setTolText] = useState("");
  const tolNum = Number(tolText.replace(",", "."));
  const tol = tolText.trim() !== "" && Number.isFinite(tolNum) && tolNum > 0 ? tolNum : null;
  // Stable series for the error chart (a new array would rebuild the plot).
  const errorSeries = useMemo(
    () => (result ? [{ label: "A − B", colour: seriesColour(2), values: result.error }] : []),
    [result],
  );
  const errorPeak = useMemo(() => {
    if (!result) return [];
    // sign of the error at the sample nearest to the exact peak time
    let k = 0;
    result.t.forEach((t, i) => {
      if (Math.abs(t - result.t_at_max) < Math.abs((result.t[k] ?? 0) - result.t_at_max)) k = i;
    });
    const v = Math.sign(result.error[k] ?? 1) * result.max_abs;
    return [{ t: result.t_at_max, v, label: `max |error| ${formatVerdictValue(result.max_abs)}` }];
  }, [result]);
  const scale = Number(scaleText.replace(",", "."));
  const offset = Number(offsetText.replace(",", "."));
  const numbersOk = scaleText.trim() !== "" && offsetText.trim() !== "" && Number.isFinite(scale) && Number.isFinite(offset);

  useEffect(() => {
    if (!meta) return;
    api.runs(meta.id).then((rs) => {
      const done = rs.filter((r) => r.state === "finished" || r.state === "stopped");
      setRuns(done);
      const run = activeRun ?? done[0]?.id;
      if (run) {
        setA((x) => ({ ...x, run }));
        setB((x) => ({ ...x, run, file: x.file ?? references[0] }));
      }
    }, (e: unknown) => setError(String(e)));
  }, [meta, activeRun, references, setError]);

  useEffect(() => {
    if (meta && a.run) api.columns(meta.id, a.run).then(setColsA, () => setColsA([]));
  }, [meta, a.run]);
  useEffect(() => {
    if (meta && b.source === "reference" && b.file) {
      api.reference(meta.id, b.file).then((r) => setRefCols(r.columns.filter((c) => c !== "t")), () => setRefCols([]));
    }
  }, [meta, b.source, b.file]);

  if (!meta) return null;
  const bCols = b.source === "reference" ? refCols : colsA.map((c) => c.name);
  const unit = colsA.find((c) => c.name === a.column)?.unit ?? "value";

  return (
    <div className="compare">
      <form
        className="cmp-form"
        onSubmit={(e) => {
          e.preventDefault();
          api.compare(meta.id, a, { ...b, scale, offset }).then(setResult, (err: unknown) => setError(err instanceof Error ? err.message : String(err)));
        }}
      >
        <fieldset>
          <legend>A: run</legend>
          <label htmlFor="cmp-a-run">Run</label>
          <select id="cmp-a-run" value={a.run ?? ""} onChange={(e) => setA({ ...a, run: e.target.value })}>
            {runs.map((r) => (
              <option key={r.id} value={r.id}>
                {r.id}
              </option>
            ))}
          </select>
          <label htmlFor="cmp-a-col">Signal</label>
          <select id="cmp-a-col" value={a.column} onChange={(e) => setA({ ...a, column: e.target.value })}>
            <option value="">signal…</option>
            {colsA.map((c) => (
              <option key={c.name} value={c.name}>
                {c.name}
              </option>
            ))}
          </select>
        </fieldset>
        <fieldset>
          <legend>B</legend>
          <label htmlFor="cmp-b-src">Source</label>
          <select id="cmp-b-src" value={b.source} onChange={(e) => setB({ ...b, source: e.target.value as SeriesRef["source"], column: "" })}>
            <option value="reference">reference CSV</option>
            <option value="run">run</option>
          </select>
          {b.source === "reference" ? (
            <>
              <label htmlFor="cmp-b-file">File</label>
              <select id="cmp-b-file" value={b.file ?? ""} onChange={(e) => setB({ ...b, file: e.target.value })}>
                {references.map((r) => (
                  <option key={r} value={r}>
                    {r}
                  </option>
                ))}
              </select>
            </>
          ) : (
            <>
              <label htmlFor="cmp-b-run">Run</label>
              <select id="cmp-b-run" value={b.run ?? ""} onChange={(e) => setB({ ...b, run: e.target.value })}>
                {runs.map((r) => (
                  <option key={r.id} value={r.id}>
                    {r.id}
                  </option>
                ))}
              </select>
            </>
          )}
          <label htmlFor="cmp-b-col">Signal</label>
          <select id="cmp-b-col" value={b.column} onChange={(e) => setB({ ...b, column: e.target.value })}>
            <option value="">signal…</option>
            {bCols.map((c) => (
              <option key={c} value={c}>
                {c}
              </option>
            ))}
          </select>
          <label htmlFor="cmp-b-scale">Scale</label>
          <input id="cmp-b-scale" type="text" inputMode="decimal" value={scaleText} onChange={(e) => setScaleText(e.target.value)} aria-invalid={!Number.isFinite(scale) || undefined} />
          <label htmlFor="cmp-b-offset">Offset</label>
          <input id="cmp-b-offset" type="text" inputMode="decimal" value={offsetText} onChange={(e) => setOffsetText(e.target.value)} aria-invalid={!Number.isFinite(offset) || undefined} />
          <label className="inline">
            <input type="checkbox" checked={b.unwrap ?? false} onChange={(e) => setB({ ...b, unwrap: e.target.checked })} /> unwrap angle
          </label>
        </fieldset>
        <button type="submit" className="primary" disabled={!a.column || !b.column || !numbersOk}>
          Compare
        </button>
      </form>
      {result && (
        <div className="cmp-out">
          <NotCoherentBadge reason={notCoherent} />
          {(() => {
            const v = compareVerdict(result, tol);
            return (
              <ul className="vtiles" aria-label="Comparison">
                <li className={`vtile s-${v.status}`}>
                  <div>
                    <span className="vlabel">Match</span>
                    <label className="tol">
                      tolerance <input inputMode="decimal" size={7} value={tolText} placeholder="none" onChange={(e) => setTolText(e.target.value)} /> {unit}
                    </label>
                    <span className={`status-chip s-${v.status}`}>
                      <StatusIcon status={v.status} />
                      {STATUS_WORD[v.status]}
                    </span>
                    <span className="vdetail">{v.detail}</span>
                    <NotCoherentBadge reason={notCoherent} compact />
                  </div>
                </li>
                <li className="vtile">
                  <div>
                    <span className="vlabel">Max |error|</span>
                    <strong className="vvalue">{formatVerdictValue(result.max_abs, unit)}</strong>
                    <span className="vwhere">
                      at t = {result.t_at_max.toFixed(3)} s{v.relMax !== null ? ` · ${formatVerdictValue(v.relMax, "%")} of A's range` : ""}
                    </span>
                  </div>
                </li>
                <li className="vtile">
                  <div>
                    <span className="vlabel">RMS error</span>
                    <strong className="vvalue">{formatVerdictValue(result.rms, unit)}</strong>
                    <span className="vwhere">mean |error| {formatVerdictValue(result.mean_abs, unit)}</span>
                  </div>
                </li>
                <li className="vtile">
                  <div>
                    <span className="vlabel">Samples compared</span>
                    <strong className="vvalue">{result.samples}</strong>
                    <span className="vwhere">B interpolated on A's times</span>
                  </div>
                </li>
              </ul>
            );
          })()}
          <TimeChart
            title={`${a.column} vs ${b.column}`}
            unit={unit}
            t={result.t}
            sync="cmp"
            series={[
              { label: `A ${a.column}`, colour: seriesColour(0), values: result.a },
              { label: `B ${b.column}`, colour: seriesColour(1), values: result.b, dash: [6, 4] },
            ]}
          />
          <TimeChart
            title={`Error A − B${tol !== null ? ` (shaded: ±${formatVerdictValue(tol, unit)})` : ""}`}
            unit={unit}
            t={result.t}
            sync="cmp"
            height={180}
            zero
            band={tol}
            points={errorPeak}
            series={errorSeries}
          />
        </div>
      )}
    </div>
  );
}
