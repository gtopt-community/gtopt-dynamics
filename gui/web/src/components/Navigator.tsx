// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Left panel: plants with health, buses, and the model explorer. */

import { modelOf, useDocs, useHealthSteps, useIssues, usePlants } from "../hooks";
import { items, label, refId } from "../model/case";
import { score } from "../model/health";
import { HealthIcons } from "./HealthSteps";
import { arrayModels } from "../schema/form";
import { useApp } from "../store";
import { NotCoherentBadge } from "./NotCoherent";

export function Navigator() {
  const schemas = useApp((s) => s.schemas);
  const focus = useApp((s) => s.focus);
  const setFocus = useApp((s) => s.setFocus);
  const select = useApp((s) => s.select);
  const selected = useApp((s) => s.selected);
  const docs = useDocs();
  const plants = usePlants();
  const { byElement } = useIssues();
  const health = useHealthSteps();
  const caseInfo = useApp((s) => s.caseInfo);
  const notCoherent = useApp((s) => s.runHealth?.not_coherent ?? null);
  if (!schemas) return null;
  const stepsOf = (name: string) => health.plants.get(name) ?? [];
  const done = plants.filter((p) => score(stepsOf(p.name)) === 3).length;
  const passed = plants.reduce((n, p) => n + score(stepsOf(p.name)), 0);
  const pct = plants.length ? Math.round((100 * passed) / (3 * plants.length)) : 0;

  return (
    <nav className="navigator" aria-label="Navigator">
      <section>
        <h3>
          Plants <span className="count">{done}/{plants.length} healthy</span>
          <NotCoherentBadge reason={notCoherent} compact />
        </h3>
        <div className="meter" role="meter" aria-valuenow={pct} aria-valuemin={0} aria-valuemax={100} aria-label="Plant health steps passed" title={`${passed} of ${3 * plants.length} steps passed (validated, initialised, quick test)`}>
          <span style={{ width: `${pct}%` }} />
        </div>
        <ul>
          {plants.map((p) => {
            const id = refId(p.generator);
            const active = focus.kind === "plant" && focus.target === id;
            return (
              <li key={id}>
                <button
                  type="button"
                  className={`row ${active ? "active" : ""}`}
                  onClick={() => {
                    setFocus({ kind: "plant", target: id });
                    select(id);
                  }}
                >
                  <HealthIcons steps={stepsOf(p.name)} />
                  {p.name}
                  <span className="meta">{p.devices.length} dev</span>
                </button>
              </li>
            );
          })}
        </ul>
      </section>
      {caseInfo && caseInfo.layers.some((l) => !l.implicit) && (
        <section>
          <h3>
            Files <span className="count">{caseInfo.layers.filter((l) => !l.implicit).length}</span>
          </h3>
          <ul className="files" aria-label="Case files">
            {caseInfo.layers
              .filter((l) => !l.implicit)
              .map((l) => (
                <li key={`${l.document}:${l.name}`} title={`${l.document} · ${l.kind}`}>
                  <span className="kind">{l.kind}</span>
                  <span className="fname">{l.name}</span>
                </li>
              ))}
          </ul>
        </section>
      )}
      <section>
        <h3>
          Zones <span className="count">{health.zones.filter((z) => score(z.steps) === 3).length}/{health.zones.length} healthy</span>
          <NotCoherentBadge reason={notCoherent} compact />
        </h3>
        <ul>
          {health.zones.map(({ zone, steps }) => {
            const first = items(docs.network, "bus_array").findIndex((b) => b.uid === zone.buses[0]);
            return (
              <li key={zone.id}>
                <button
                  type="button"
                  className="row"
                  onClick={() => {
                    if (first < 0) return;
                    const id = refId({ doc: "network", key: "bus_array", index: first });
                    select(id);
                    setFocus({ kind: "neighbourhood", target: id });
                  }}
                >
                  <HealthIcons steps={steps} />
                  {zone.name}
                </button>
              </li>
            );
          })}
        </ul>
      </section>
      <section>
        <h3>Buses</h3>
        <ul>
          {items(docs.network, "bus_array").map((b, index) => {
            const id = refId({ doc: "network", key: "bus_array", index });
            const bad = byElement.has(id);
            return (
              <li key={id}>
                <button
                  type="button"
                  className={`row ${selected === id ? "active" : ""}`}
                  onClick={() => {
                    select(id);
                    setFocus({ kind: "neighbourhood", target: id });
                  }}
                >
                  <span className={`dot ${bad ? "warning" : "ok"}`} />
                  {label(b)}
                  <span className="meta">{b.voltage !== undefined ? `${String(b.voltage)} kV` : ""}</span>
                </button>
              </li>
            );
          })}
        </ul>
      </section>
      <section>
        <h3>Models</h3>
        <ul>
          {(["network", "dynamic"] as const).flatMap((doc) =>
            arrayModels(schemas[doc]).map((m) => {
              const n = items(docs[doc], m["x-key"]).length;
              const active = focus.kind === "table" && focus.target === `${doc}:${m["x-key"]}`;
              return (
                <li key={`${doc}:${m["x-key"]}`}>
                  <button
                    type="button"
                    className={`row ${active ? "active" : ""} ${n ? "" : "unused"}`}
                    onClick={() => setFocus({ kind: "table", target: `${doc}:${m["x-key"]}` })}
                  >
                    {m.title}
                    <span className="meta">{n}</span>
                  </button>
                </li>
              );
            }),
          )}
          <li>
            <button
              type="button"
              className={`row ${focus.kind === "events" ? "active" : ""}`}
              onClick={() => setFocus({ kind: "events", target: null })}
            >
              Event timeline
              <span className="meta">{items(docs.dynamic, modelOf(schemas, "dynamic", "event_array")?.["x-key"] ?? "event_array").length}</span>
            </button>
          </li>
        </ul>
      </section>
    </nav>
  );
}
