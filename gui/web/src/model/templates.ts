// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Instantiating a plant type of a library (lib/plant_types/*.json) on a
 * plant: its machine and controllers replace the plant's devices, and the
 * plant becomes an instance of the type (saved as `plant_array` in the
 * instance file; overrides are what differs from the type).  Same rules
 * as the server's expansion (gui/server/stabgui/layers.py).
 */

import type { PlantInstance, PlantType } from "../api";
import { arrayModels, newElement } from "../schema/form";
import type { Document, DocumentSchema, Element } from "../schema/types";
import { items, type Plant } from "./case";

/** Machine base for a plant of `pgen` MW at power factor `pf` (10 MVA steps). */
export const machineBase = (pgen: number, pf: number) => Math.max(10, Math.ceil(Math.abs(pgen) / pf / 10) * 10);

/** mbase of a typed machine: rated_power, else the type's mbase, else pgen / pf. */
export function derivedMbase(gen: Element | undefined, t: PlantType, typeValue: unknown): number {
  if (typeof gen?.rated_power === "number") return gen.rated_power;
  if (typeof typeValue === "number") return typeValue;
  return machineBase(typeof gen?.pgen === "number" ? gen.pgen : 0, t.pf ?? 0.85);
}

/**
 * The dynamic document with `plant`'s devices replaced by the type's:
 * a device of the same model keeps its uid and name (values replaced),
 * other devices of the plant are removed, missing ones are added.
 */
export function applyTemplate(dynamic: Document, schema: DocumentSchema, plant: Plant, gen: Element | undefined, t: PlantType): Document {
  const out: Document = { ...dynamic };
  const models = new Map(arrayModels(schema).map((m) => [m["x-key"], m]));
  // keep the first device per array the type uses; remove the rest of the plant's
  const wanted = new Set(t.devices.map((d) => `${d.model}_array`));
  const kept = new Set<string>();
  const removed = new Map<string, Set<number>>();
  for (const d of plant.devices) {
    if (wanted.has(d.ref.key) && !kept.has(d.ref.key)) {
      kept.add(d.ref.key);
      continue;
    }
    removed.set(d.ref.key, (removed.get(d.ref.key) ?? new Set<number>()).add(d.ref.index));
  }
  for (const [key, idx] of removed) out[key] = items(out, key).filter((_, i) => !idx.has(i));
  for (const td of t.devices) {
    const key = `${td.model}_array`;
    const model = models.get(key);
    if (!model) continue;
    const values: Element = { ...td.values, generator: plant.uid };
    if (td.role === "machine") values.mbase = derivedMbase(gen, t, td.values.mbase);
    const list = items(out, key);
    const at = list.findIndex((e) => e.generator === plant.uid);
    if (at >= 0) {
      const cur = list[at] ?? {};
      const id: Element = {};
      if (cur.uid !== undefined) id.uid = cur.uid;
      if (cur.name !== undefined) id.name = cur.name;
      out[key] = list.map((e, i) => (i === at ? { ...id, ...values } : e));
    } else {
      out[key] = [...list, newElement(model, list, { name: `${plant.name}.${td.suffix}`, ...values })];
    }
  }
  return out;
}

/** The plant instances with `plant` now an instance of `t` (no overrides yet). */
export function withInstance(instances: PlantInstance[], plant: Plant, t: PlantType): PlantInstance[] {
  const prev = instances.find((i) => i.generator === plant.uid);
  const uid = prev?.uid ?? Math.max(0, ...instances.map((i) => i.uid)) + 1;
  const next: PlantInstance = { uid, name: plant.name, generator: plant.uid, plant_type: t.name };
  if (prev?.file) next.file = prev.file;
  return prev ? instances.map((i) => (i === prev ? next : i)) : [...instances, next];
}
