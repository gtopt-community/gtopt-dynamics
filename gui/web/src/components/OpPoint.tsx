// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** AC operating point of a run (load flow at t = 0) and the output verdicts. */

import { useEffect, useState } from "react";

import { api, type OperatingPoint, type Row } from "../api";
import { useApp } from "../store";

const fmt = (v: Row[string] | undefined) => (typeof v === "number" ? (Number.isInteger(v) ? String(v) : v.toFixed(4)) : (v ?? ""));

function RowsTable({ title, rows }: { title: string; rows: Row[] }) {
  if (!rows.length) return null;
  const cols = Object.keys(rows[0] ?? {});
  return (
    <section>
      <h4>{title}</h4>
      <div className="scroll">
        <table className="op">
          <thead>
            <tr>
              {cols.map((c) => (
                <th key={c}>{c}</th>
              ))}
            </tr>
          </thead>
          <tbody>
            {rows.map((r, i) => (
              <tr key={i}>
                {cols.map((c) => (
                  <td key={c} className={typeof r[c] === "number" ? "num" : ""}>
                    {fmt(r[c])}
                  </td>
                ))}
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </section>
  );
}

export function OpPoint() {
  const meta = useApp((s) => s.meta);
  const run = useApp((s) => s.activeRun);
  const setError = useApp((s) => s.setError);
  const [op, setOp] = useState<OperatingPoint | null>(null);
  useEffect(() => {
    if (meta && run) api.operatingPoint(meta.id, run).then(setOp, (e: unknown) => setError(String(e)));
  }, [meta, run, setError]);
  if (!run) return <p className="meta">Run the case first.</p>;
  if (!op) return <p className="meta">Loading…</p>;
  return (
    <div className="oppoint">
      <RowsTable title="Buses" rows={op.buses} />
      <RowsTable title="Generators" rows={op.generators} />
      <RowsTable title="Demands" rows={op.demands} />
      <RowsTable title="Lines" rows={op.lines} />
    </div>
  );
}
