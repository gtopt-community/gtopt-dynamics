// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Plant focus view: the generator with one slot per controller role
 * (PowerFactory composite-frame style).  Empty slots offer the models of
 * that role from the schema; filled slots show key parameters.
 */

import { useDocs, useHealthSteps, useIssues, usePlants } from "../hooks";
import { elementAt, items, label, refId, SLOT_ROLES, type Plant } from "../model/case";
import { applyTemplate, withInstance } from "../model/templates";
import { arrayModels, fieldsOf } from "../schema/form";
import type { Role } from "../schema/types";
import { useApp } from "../store";
import { HealthChecklist } from "./HealthSteps";

const ROLE_TITLE: Partial<Record<Role, string>> = {
  machine: "Machine",
  exciter: "Exciter / AVR",
  pss: "PSS",
  governor: "Governor / turbine",
  ibr: "Inverter controls",
  controller: "Other controller",
};

export function PlantFrame() {
  const focus = useApp((s) => s.focus);
  const plants = usePlants();
  const plant = plants.find((p) => refId(p.generator) === focus.target) ?? plants[0];
  if (!plant) return <div className="focus-empty">This case has no generators.</div>;
  return <Frame plant={plant} />;
}

function Frame({ plant }: { plant: Plant }) {
  const schemas = useApp((s) => s.schemas);
  const notCoherent = useApp((s) => s.runHealth?.not_coherent ?? null);
  const setFocus = useApp((s) => s.setFocus);
  const select = useApp((s) => s.select);
  const selected = useApp((s) => s.selected);
  const addElement = useApp((s) => s.addElement);
  const removeElement = useApp((s) => s.removeElement);
  const setPlants = useApp((s) => s.setPlants);
  const instances = useApp((s) => s.instances);
  const types = Object.values(useApp((s) => s.caseInfo)?.plant_types ?? {});
  const instance = instances.find((i) => i.generator === plant.uid);
  const docs = useDocs();
  const { byElement } = useIssues();
  const health = useHealthSteps();
  if (!schemas) return null;
  const gen = elementAt(docs, plant.generator);
  const bus = items(docs.network, "bus_array").find((b) => b.uid === plant.bus);
  const roles = SLOT_ROLES.filter(
    (r) => arrayModels(schemas.dynamic, r).some((m) => m["x-attach"] === "generator") ||
      plant.devices.some((d) => d.role === r),
  );
  const genId = refId(plant.generator);

  return (
    <div className="plant">
      <div className="plant-head">
        <button
          type="button"
          className={`gen-card ${selected === genId ? "selected" : ""}`}
          onClick={() => select(genId)}
        >
          <svg viewBox="0 0 40 40" width="40" height="40" aria-hidden="true">
            <circle cx="20" cy="20" r="17" className="sym" />
            <path d="M9 20c3.5-7 7.5-7 11 0s7.5 7 11 0" className="sym" />
          </svg>
          <span>
            <strong>{plant.name}</strong>
            <small>
              {gen?.pgen !== undefined ? `${String(gen.pgen)} MW` : ""}{" "}
              {gen?.v_set !== undefined ? `· ${String(gen.v_set)} p.u.` : ""}
            </small>
          </span>
        </button>
        <span className="wire" aria-hidden="true" />
        <span className="bus-bar">{label(bus, `bus ${String(plant.bus)}`)}</span>
        <label className="template">
          <span>Plant type</span>
          <select
            id={`template-${plant.uid}`}
            value=""
            title="Make this plant an instance of a library plant type (undo with Ctrl+Z)"
            onChange={(ev) => {
              const t = types.find((x) => x.name === ev.target.value);
              if (!t) return;
              setPlants(applyTemplate(docs.dynamic, schemas.dynamic, plant, gen, t), withInstance(instances, plant, t));
            }}
          >
            <option value="">{instance ? `${instance.plant_type} · change…` : "apply…"}</option>
            {types.map((t) => (
              <option key={t.name} value={t.name} title={[t.description, t.reference, t.library].filter(Boolean).join(". ")}>
                {t.title ?? t.name}
              </option>
            ))}
          </select>
        </label>
      </div>
      <HealthChecklist steps={health.plants.get(plant.name) ?? []} run={health.run} notCoherent={notCoherent} />
      <div className="slots">
        {roles.map((role) => {
          const devices = plant.devices.filter((d) => d.role === role);
          const models = arrayModels(schemas.dynamic, role).filter((m) => m["x-attach"] === "generator");
          return (
            <section key={role} className={`slot ${devices.length ? "filled" : "open"}`} aria-label={ROLE_TITLE[role] ?? role}>
              <h4>{ROLE_TITLE[role] ?? role}</h4>
              {devices.length > 1 && (
                <div className="msg warning">{devices.length} devices in one slot: the engine expects one</div>
              )}
              {devices.map((d) => {
                const id = refId(d.ref);
                const e = elementAt(docs, d.ref);
                const issues = byElement.get(id) ?? [];
                const params = fieldsOf(d.model).filter((f) => f.group === "parameter").slice(0, 4);
                return (
                  <div key={id} className={`device ${selected === id ? "selected" : ""}`}>
                    <button type="button" className="device-main" onClick={() => select(id)}>
                      <span className="chip">{d.model.title}</span>
                      <span className="dname">{label(e)}</span>
                      {issues.length > 0 && (
                        <span className={`badge ${issues.some((i) => i.severity === "error") ? "error" : "warning"}`}>
                          {issues.length}
                        </span>
                      )}
                      <dl>
                        {params.map((f) => (
                          <div key={f.name}>
                            <dt>{f.name}</dt>
                            <dd>
                              {e?.[f.name] !== undefined ? String(e[f.name]) : <i>{String(f.default ?? "—")}</i>}
                              {f.unit && f.unit !== "-" ? ` ${f.unit}` : ""}
                            </dd>
                          </div>
                        ))}
                      </dl>
                    </button>
                    {d.model["x-blocks"] && (
                      <button
                        type="button"
                        className="link diagram-link"
                        onClick={() => setFocus({ kind: "blocks", target: id })}
                        aria-label={`Block diagram of ${label(e)}`}
                      >
                        diagram
                      </button>
                    )}
                    {role !== "machine" && (
                      <button
                        type="button"
                        className="detach"
                        onClick={() => removeElement(d.ref)}
                        aria-label={`Detach ${label(e)}`}
                        title="Detach (undo with Ctrl+Z)"
                      >
                        ×
                      </button>
                    )}
                  </div>
                );
              })}
              {devices.length === 0 && models.length > 0 && (
                <label className="attach">
                  <span>Attach</span>
                  <select
                    id={`attach-${role}-${plant.uid}`}
                    value=""
                    onChange={(ev) => {
                      const m = models.find((x) => x.title === ev.target.value);
                      if (!m) return;
                      const suffix = role === "machine" ? "gen" : role;
                      addElement("dynamic", m, { generator: plant.uid, name: `${plant.name}.${suffix}` });
                    }}
                  >
                    <option value="">model…</option>
                    {models.map((m) => (
                      <option key={m.title} value={m.title}>
                        {m.title}
                        {m.description ? ` — ${m.description}` : ""}
                      </option>
                    ))}
                  </select>
                </label>
              )}
            </section>
          );
        })}
      </div>
    </div>
  );
}
