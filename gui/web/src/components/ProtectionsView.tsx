// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Focus view "Protections": the EDAC table as stages × demands (the shed
 * demands highlighted, the shed share in each cell), the EDAG / ERAG
 * schemes, every relay and meter, and where each record comes from
 * (library file, instance override, case file).  A click selects the
 * record for the inspector; "Table" opens the editable model table.
 */

import { useDocs } from "../hooks";
import { label, refId } from "../model/case";
import { originOf } from "../model/layers";
import { conditionText, edacTable, overridesOf, PROTECTION_KEYS, timingText } from "../model/protections";
import type { Document, Element } from "../schema/types";
import { useApp } from "../store";

const TITLES: Record<string, string> = {
  frequency_meter_array: "Frequency meters",
  frequency_relay_array: "Frequency relays",
  voltage_relay_array: "Voltage relays",
  generator_protection_array: "Generator protections",
  edac_array: "EDAC (under-frequency load shedding)",
  edag_array: "EDAG / ERAG (generation disconnection / reduction)",
};

const pct = (f: number) => `${Number((f * 100).toFixed(1))} %`;

function nameOf(doc: Document, key: string, uid: unknown): string {
  const e = (doc[key] as Element[] | undefined)?.find((x) => x.uid === uid);
  return e ? label(e) : `#${String(uid)}`;
}

function names(doc: Document, key: string, list: unknown): string {
  return Array.isArray(list) && list.length ? list.map((u) => nameOf(doc, key, u)).join(", ") : "";
}

/** Where a protection acts and what it does, in words. */
function actionText(key: string, e: Element, net: Document): string {
  if (key === "frequency_meter_array") return `at ${nameOf(net, "bus_array", e.bus)}`;
  if (key === "generator_protection_array") {
    const parts = [
      typeof e.over_speed_hz === "number" ? `f > ${e.over_speed_hz} Hz` : "",
      typeof e.under_speed_hz === "number" ? `f < ${e.under_speed_hz} Hz` : "",
      typeof e.pole_slip_deg === "number" ? `pole slip > ${e.pole_slip_deg}°` : "",
      typeof e.efd_max === "number" ? `Efd > ${e.efd_max} p.u.` : "",
      typeof e.efd_min === "number" ? `Efd < ${e.efd_min} p.u.` : "",
    ].filter(Boolean);
    return `${parts.join(", ") || "—"} → trip ${nameOf(net, "generator_array", e.generator)}`;
  }
  if (key === "edag_array") {
    const what = e.mode === "reduce" ? `reduce ${typeof e.fraction === "number" ? pct(e.fraction) : ""} of` : "trip";
    const where = e.trigger === "frequency" ? ` at ${nameOf(net, "bus_array", e.bus)}` : e.line !== undefined ? ` on ${nameOf(net, "line_array", e.line)}` : "";
    return `${conditionText(e)}${where} → ${what} ${names(net, "generator_array", e.generators)}`;
  }
  const at = e.generator !== undefined ? nameOf(net, "generator_array", e.generator) : nameOf(net, "bus_array", e.bus);
  const acts = [
    names(net, "demand_array", e.shed_demand) && `shed ${typeof e.shed_fraction === "number" ? pct(e.shed_fraction) : "all"} of ${names(net, "demand_array", e.shed_demand)}`,
    names(net, "generator_array", e.trip_generator) && `trip ${names(net, "generator_array", e.trip_generator)}`,
    names(net, "line_array", e.open_line) && `open ${names(net, "line_array", e.open_line)}`,
  ].filter(Boolean);
  return `${conditionText(e)} at ${at} → ${acts.join("; ") || "no action"}`;
}

function Provenance({ k, e }: { k: string; e: Element }) {
  const caseInfo = useApp((s) => s.caseInfo);
  const origin = caseInfo ? originOf(caseInfo, "dynamic", k, e) : null;
  const ovs = overridesOf(caseInfo?.protection_overrides, k, e.uid);
  if (!origin) return <span className="prov file">new</span>;
  return (
    <>
      <span className={`prov ${origin.kind === "library" ? "library" : "file"}`} title={`${origin.kind} file`}>
        {origin.file}
      </span>
      {ovs.size > 0 && (
        <span className="prov override" title={[...ovs.values()].map((o) => `${o.field} = ${o.value}${o.reason ? ` (${o.reason})` : ""}`).join("\n")}>
          {ovs.size} override{ovs.size === 1 ? "" : "s"}
        </span>
      )}
    </>
  );
}

function StageMatrix() {
  const docs = useDocs();
  const select = useApp((s) => s.select);
  const selected = useApp((s) => s.selected);
  const t = edacTable(docs.dynamic, docs.network);
  if (!t.rows.length) return null;
  const ref = (index: number) => refId({ doc: "dynamic", key: "edac_array", index });
  return (
    <div className="stage-table-wrap">
      <table className="stage-table" aria-label="EDAC stages by demand">
        <caption>Share of each demand's initial load shed per stage; the shed demands are highlighted.</caption>
        <thead>
          <tr>
            <th scope="col">Stage</th>
            <th scope="col">Condition</th>
            <th scope="col">Delay + breaker</th>
            {t.demands.map((d) => (
              <th key={d.uid} scope="col" className="shed-demand" title={`${d.p} MW initial`}>
                {d.name}
                <small>{Number(d.p.toFixed(1))} MW</small>
              </th>
            ))}
            <th scope="col" className="num">
              Shed
            </th>
          </tr>
        </thead>
        <tbody>
          {t.rows.map((r) => (
            <tr key={`${r.scheme}-${r.stage}`}>
              <th scope="row">
                {r.scheme} {r.stage}
              </th>
              <td>
                {r.condition}
                {r.mixed && (
                  <span className="mixed" title="the demands of this stage have different settings: see each cell">
                    {" "}
                    (per load)
                  </span>
                )}
              </td>
              <td>{r.timing}</td>
              {t.demands.map((d) => {
                const cell = r.cells.get(d.uid);
                if (!cell) return <td key={d.uid} className="cell empty" aria-label="not shed" />;
                const id = ref(cell.index);
                const rec = (docs.dynamic.edac_array as Element[] | undefined)?.[cell.index];
                const mw = Number((cell.fraction * d.p).toFixed(1));
                return (
                  <td key={d.uid} className={`cell shed ${selected === id ? "sel" : ""}`} style={{ "--share": Math.min(1, cell.fraction * 5) } as React.CSSProperties}>
                    <button type="button" onClick={() => select(id)} title={`${rec ? label(rec) : ""}: ${pct(cell.fraction)} of ${d.name} (${mw} MW)`}>
                      {pct(cell.fraction)}
                    </button>
                  </td>
                );
              })}
              <td className="num">{Number(r.mw.toFixed(1))} MW</td>
            </tr>
          ))}
        </tbody>
      </table>
      {t.byBus.length > 0 && <p className="meta">{t.byBus.length} row(s) shed every demand of a bus: see the table below.</p>}
    </div>
  );
}

export function ProtectionsView() {
  const docs = useDocs();
  const select = useApp((s) => s.select);
  const selected = useApp((s) => s.selected);
  const setFocus = useApp((s) => s.setFocus);
  const caseInfo = useApp((s) => s.caseInfo);
  // protection_files is a layer-structure key: the library layers say which
  const libs = (caseInfo?.layers ?? []).filter((l) => l.kind === "library" && !l.implicit);
  const files = libs.map((l) => l.name);
  const overrides = caseInfo?.protection_overrides ?? [];
  const present = PROTECTION_KEYS.filter((k) => ((docs.dynamic[k] as Element[] | undefined) ?? []).length > 0);
  if (!present.length) {
    return (
      <div className="focus-empty">
        This case has no protections. Add relays or EDAC / EDAG rows from the navigator (dynamic → protection models), or
        list a protection library in <code>protection_files</code>.
      </div>
    );
  }
  return (
    <div className="protections" aria-label="Protections">
      <p className="meta">
        Library files: {files.length ? files.join(", ") : "none"} · {overrides.length} instance override{overrides.length === 1 ? "" : "s"}
        {libs.length > 0 && " · a changed setting of a library record is saved as an override unless you choose to edit the library (inspector)"}
      </p>
      {present.includes("edac_array") && (
        <section>
          <h3>
            {TITLES.edac_array}
            <button type="button" className="link" onClick={() => setFocus({ kind: "table", target: "dynamic:edac_array" })}>
              Table
            </button>
          </h3>
          <StageMatrix />
        </section>
      )}
      {present
        .filter((k) => k !== "edac_array")
        .map((k) => (
          <section key={k}>
            <h3>
              {TITLES[k]}
              <button type="button" className="link" onClick={() => setFocus({ kind: "table", target: `dynamic:${k}` })}>
                Table
              </button>
            </h3>
            <ul className="prot-list">
              {((docs.dynamic[k] as Element[] | undefined) ?? []).map((e, index) => {
                const id = refId({ doc: "dynamic", key: k, index });
                return (
                  <li key={id} className={selected === id ? "sel" : ""}>
                    <button type="button" onClick={() => select(id)}>
                      <strong>{label(e)}</strong>
                      <span>{actionText(k, e, docs.network)}</span>
                      {k !== "frequency_meter_array" && <span className="meta">{timingText(e)}</span>}
                    </button>
                    <Provenance k={k} e={e} />
                  </li>
                );
              })}
            </ul>
          </section>
        ))}
      {overrides.length > 0 && (
        <section>
          <h3>Instance overrides</h3>
          <table className="plain">
            <thead>
              <tr>
                <th scope="col">Record</th>
                <th scope="col">Field</th>
                <th scope="col">Value</th>
                <th scope="col">Reason</th>
              </tr>
            </thead>
            <tbody>
              {overrides.map((o) => (
                <tr key={`${o.array}-${o.record}-${o.field}`}>
                  <td>{nameOf(docs.dynamic, o.array, o.record)}</td>
                  <td>{o.field}</td>
                  <td className="num">{o.value}</td>
                  <td>{o.reason ?? ""}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </section>
      )}
    </div>
  );
}
