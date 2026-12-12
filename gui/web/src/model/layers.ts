// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Multi-file cases on the client: where a value comes from, and how a
 * plant-type edit spreads to the plants of that type.  The merge itself
 * (and routing edits back to the files on save) is the server's
 * (gui/server/stabgui/layers.py).
 */

import type { CaseLayers, LibraryEdit, Origin, PlantInstance } from "../api";
import type { Document, Element, JsonValue } from "../schema/types";
import { type DocName, type ElementRef, items } from "./case";

export function originOf(c: CaseLayers, doc: DocName, key: string, e: Element): Origin | null {
  return typeof e.uid === "number" ? (c.elements[`${doc}:${key}/${e.uid}`] ?? null) : null;
}

export interface Badge {
  text: string;
  title: string;
  kind: "type" | "override" | "derived" | "file" | "library";
}

/** Badge of one field of an element (null: nothing to say). */
export function fieldBadge(origin: Origin | null, field: string, value: JsonValue | undefined, typeValue: JsonValue | undefined): Badge | null {
  if (!origin) return null;
  if (origin.plant_type) {
    if (field === "uid" || field === "generator") return null;
    const how = origin.fields[field];
    const differs = typeValue !== undefined && JSON.stringify(typeValue) !== JSON.stringify(value);
    if (how === "derived" && field === "name") return null;
    if (how === "derived") return { text: "derived", title: "computed from the generator (rated_power, else pgen / pf)", kind: "derived" };
    if (how === "type" && !differs) return { text: "type", title: `plant type ${origin.plant_type} (${origin.library ?? ""})`, kind: "type" };
    if (how === "override" || differs || (value !== undefined && typeValue === undefined))
      return { text: "override", title: `this plant only (${origin.file})`, kind: "override" };
    return null;
  }
  return null;
}

/** Current value of a plant type's field, with the unsaved type edits. */
export function typeValue(c: CaseLayers, edits: LibraryEdit[], plantType: string, role: string, field: string): JsonValue | undefined {
  const edit = edits.find((e) => e.plant_type === plantType && e.role === role && e.field === field);
  if (edit) return edit.value;
  const dev = c.plant_types[plantType]?.devices.find((d) => d.role === role);
  return dev?.values[field];
}

/**
 * The dynamic document after a plant-type edit: the edited element and
 * every device of the same type and role whose value still equals the
 * type's (a plant that overrides the field keeps its value).
 */
export function propagateTypeEdit(
  dynamic: Document,
  c: CaseLayers,
  instances: PlantInstance[],
  edit: LibraryEdit,
  ref: ElementRef,
  edits: LibraryEdit[] = [],
): Document {
  const type = c.plant_types[edit.plant_type];
  const dev = type?.devices.find((d) => d.role === edit.role);
  const key = dev ? `${dev.model}_array` : ref.key;
  const before = typeValue(c, edits, edit.plant_type, edit.role, edit.field);
  const gens = new Set(instances.filter((i) => i.plant_type === edit.plant_type).map((i) => i.generator));
  const list = items(dynamic, key).map((e, i) => {
    const follow =
      (key === ref.key && i === ref.index) ||
      (typeof e.generator === "number" && gens.has(e.generator) && JSON.stringify(e[edit.field]) === JSON.stringify(before));
    if (!follow) return e;
    if (edit.value !== null) return { ...e, [edit.field]: edit.value };
    return Object.fromEntries(Object.entries(e).filter(([k]) => k !== edit.field));
  });
  return { ...dynamic, [key]: list };
}

/** Number of plants of a type. */
export const plantsOfType = (instances: PlantInstance[], name: string) => instances.filter((i) => i.plant_type === name).length;
