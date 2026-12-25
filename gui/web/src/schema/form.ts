// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Schema → form generator.  Pure functions (no React): the field list of
 * a model, input parsing, validation messages, new elements with
 * defaults, and the options of reference fields.  Every form, table and
 * diagram editor of the GUI goes through these, so a model the engine
 * adds tomorrow is editable without GUI changes.
 */

import { endpointLabel, selectorChoices } from "../model/endpoints";
import type { Document, DocumentSchema, Element, JsonType, JsonValue, ModelSchema, Role, Scalar } from "./types";

export type Widget =
  | "number"
  | "integer"
  | "text"
  | "select"
  | "checkbox"
  | "reference"
  | "tags"
  | "keyvalue"
  | "raw";
export type FieldGroup = "identity" | "link" | "parameter";

export interface FieldSpec {
  name: string;
  label: string;
  widget: Widget;
  /** scalar type; for tags / keyvalue the type of the items / values */
  type: JsonType;
  required: boolean;
  unit?: string;
  min?: number;
  max?: number;
  choices?: string[];
  reference?: string;
  /** selector fields (block graph `select`): value -> meaning */
  choiceLabels?: Record<string, string>;
  description?: string;
  default?: JsonValue;
  group: FieldGroup;
}

const IDENTITY = new Set(["uid", "name"]);

/** Fields of a model in contract order, with their widget and group. */
export function fieldsOf(model: ModelSchema): FieldSpec[] {
  const required = new Set(model.required);
  return Object.entries(model.properties).map(([name, p]) => {
    const reference = p["x-reference"];
    let widget: Widget;
    let type: JsonType = p.type ?? "string";
    const valueSchema = typeof p.additionalProperties === "object" ? p.additionalProperties : undefined;
    if (p.type === "array") {
      widget = "tags";
      type = p.items?.type ?? "string";
    } else if (p.type === "object") {
      widget = "keyvalue";
      type = valueSchema?.type ?? "string";
    } else if (p.type === undefined) widget = "raw";
    else if (reference) widget = "reference";
    else if (p.enum) widget = "select";
    else if (p.type === "boolean") widget = "checkbox";
    else if (p.type === "integer") widget = "integer";
    else if (p.type === "number") widget = "number";
    else widget = "text";
    const group: FieldGroup = IDENTITY.has(name)
      ? "identity"
      : reference
        ? "link"
        : "parameter";
    const spec: FieldSpec = {
      name,
      label: name,
      widget,
      type,
      required: required.has(name),
      group,
    };
    if (p["x-unit"] !== undefined) spec.unit = p["x-unit"];
    if (p.minimum !== undefined) spec.min = p.minimum;
    if (p.maximum !== undefined) spec.max = p.maximum;
    if (p.enum) spec.choices = p.enum.map(String);
    if (reference) spec.reference = reference;
    if (p.description) spec.description = p.description;
    if (p.default !== undefined) spec.default = p.default;
    const choices = selectorChoices(model["x-blocks"]?.inputs, name);
    if (choices && (widget === "integer" || widget === "number")) {
      spec.widget = "select";
      spec.choices = Object.keys(choices);
      spec.choiceLabels = Object.fromEntries(Object.entries(choices).map(([k, v]) => [k, endpointLabel(v)]));
    }
    return spec;
  });
}

/** Validation message of one value, or null when it is acceptable. */
export function validateField(spec: FieldSpec, value: JsonValue | undefined): string | null {
  if (value === undefined || value === null || value === "") {
    return spec.required ? "required" : null;
  }
  if (spec.widget === "raw") return null;
  if (spec.widget === "tags") {
    if (!Array.isArray(value)) return "must be a list";
    const bad = value.find((v) => validateScalar(spec, v) !== null);
    return bad === undefined ? null : `item ${String(bad)}: ${validateScalar(spec, bad) ?? ""}`;
  }
  if (spec.widget === "keyvalue") {
    if (typeof value !== "object" || Array.isArray(value)) return "must be a key / value table";
    for (const [k, v] of Object.entries(value)) {
      const msg = validateScalar(spec, v);
      if (msg) return `${k}: ${msg}`;
    }
    return null;
  }
  if (Array.isArray(value) || typeof value === "object") return "must be a single value";
  return validateScalar(spec, value);
}

function validateScalar(spec: FieldSpec, value: Scalar): string | null {
  if (value === null || value === "") return "empty";
  switch (spec.type) {
    case "integer":
      if (typeof value !== "number" || !Number.isInteger(value)) return "must be an integer";
      break;
    case "number":
      if (typeof value !== "number" || !Number.isFinite(value)) return "must be a number";
      break;
    case "boolean":
      if (typeof value !== "boolean") return "must be true or false";
      break;
    case "string":
      if (typeof value !== "string") return "must be text";
      break;
    default:
      break;
  }
  if (typeof value === "number") {
    if (spec.min !== undefined && value < spec.min) return `must be ≥ ${spec.min}${unitSuffix(spec)}`;
    if (spec.max !== undefined && value > spec.max) return `must be ≤ ${spec.max}${unitSuffix(spec)}`;
  }
  if (spec.choices && (typeof value === "string" || spec.choiceLabels) && !spec.choices.includes(String(value))) {
    return `one of ${spec.choices.join(", ")}`;
  }
  return null;
}

function unitSuffix(spec: FieldSpec): string {
  return spec.unit && spec.unit !== "-" ? ` ${spec.unit}` : "";
}

export interface Parsed {
  /** undefined: remove the member (an empty optional field). */
  value: JsonValue | undefined;
  error: string | null;
}

/** Turn what the user typed (or ticked) into a JSON value. */
export function parseInput(spec: FieldSpec, raw: string | boolean): Parsed {
  if (typeof raw === "boolean") {
    return { value: raw, error: validateField(spec, raw) };
  }
  const text = raw.trim();
  if (text === "") {
    return { value: undefined, error: spec.required ? "required" : null };
  }
  if (spec.widget === "tags" || spec.widget === "keyvalue" || spec.widget === "raw") {
    return { value: undefined, error: "edit this field in its own editor" };
  }
  let value: JsonValue;
  if (spec.type === "number" || spec.type === "integer" || spec.widget === "reference") {
    const n = Number(text.replace(",", "."));
    if (Number.isNaN(n)) return { value: undefined, error: "must be a number" };
    value = n;
  } else if (spec.type === "boolean") {
    value = text === "true";
  } else {
    value = text;
  }
  return { value, error: validateField(spec, value) };
}

/** Text shown in an input for a stored value. */
export function formatValue(value: JsonValue | undefined): string {
  if (value === undefined || value === null) return "";
  if (Array.isArray(value)) return value.map(String).join(", ");
  if (typeof value === "object") {
    return Object.entries(value)
      .map(([k, v]) => `${k}=${String(v)}`)
      .join(", ");
  }
  return String(value);
}

/** One list item / map value typed for the field (numbers parsed). */
export function parseScalar(spec: FieldSpec, raw: string): { value: Scalar; error: string | null } {
  const text = raw.trim();
  if (spec.type === "number" || spec.type === "integer") {
    const n = Number(text.replace(",", "."));
    const value = Number.isNaN(n) || text === "" ? text : n;
    return { value, error: validateScalar(spec, value) };
  }
  if (spec.type === "boolean") return { value: text === "true", error: null };
  return { value: text, error: validateScalar(spec, text) };
}

/** Add a tag (duplicates and empty strings are ignored). */
export function addTag(list: Scalar[] | undefined, tag: Scalar): Scalar[] {
  const cur = list ?? [];
  return tag === "" || cur.includes(tag) ? cur : [...cur, tag];
}

/** Set (or with value undefined, remove) one key of a map; renaming keeps the order. */
export function setMapEntry(
  map: { [key: string]: Scalar } | undefined,
  key: string,
  value: Scalar | undefined,
  renameFrom?: string,
): { [key: string]: Scalar } {
  const entries = Object.entries(map ?? {});
  const from = renameFrom ?? key;
  const out: [string, Scalar][] = [];
  let placed = false;
  for (const [k, v] of entries) {
    if (k === from) {
      if (value !== undefined && key !== "") out.push([key, value]);
      placed = true;
    } else if (k !== key) out.push([k, v]);
  }
  if (!placed && value !== undefined && key !== "") out.push([key, value]);
  return Object.fromEntries(out);
}

/** Field → message for every invalid member of an element. */
export function validateElement(model: ModelSchema, element: Element): Record<string, string> {
  const out: Record<string, string> = {};
  for (const spec of fieldsOf(model)) {
    const msg = validateField(spec, element[spec.name]);
    if (msg) out[spec.name] = msg;
  }
  for (const key of Object.keys(element)) {
    if (!(key in model.properties)) out[key] = "unknown member";
  }
  return out;
}

/** A new element: required members at their defaults, next free uid. */
export function newElement(
  model: ModelSchema,
  existing: Element[],
  overrides: Element = {},
): Element {
  const uids = existing.map((e) => (typeof e.uid === "number" ? e.uid : 0));
  const uid = uids.length ? Math.max(...uids) + 1 : 1;
  const out: Element = {};
  for (const spec of fieldsOf(model)) {
    if (!spec.required) continue;
    if (spec.name === "uid") out.uid = uid;
    else if (spec.name === "name") out.name = `${model.title}${uid}`;
    else if (spec.default !== undefined) out[spec.name] = spec.default;
    else if (spec.choices?.[0] !== undefined) out[spec.name] = spec.choices[0];
    else if (spec.widget === "tags") out[spec.name] = [];
    else if (spec.widget === "keyvalue") out[spec.name] = {};
    else out[spec.name] = spec.type === "string" ? "" : 0;
  }
  return { ...out, ...overrides };
}

/** Array models of a document schema, optionally of one role. */
export function arrayModels(schema: DocumentSchema, role?: Role): ModelSchema[] {
  return Object.values(schema.$defs).filter(
    (m) => m["x-kind"] === "array" && (role === undefined || m["x-role"] === role),
  );
}

/** Models that attach to a machine (controllers and machines). */
export function attachableModels(schema: DocumentSchema, attach = "generator"): ModelSchema[] {
  return arrayModels(schema).filter((m) => m["x-attach"] === attach);
}

export interface Option {
  value: number;
  label: string;
}

const REFERENCE_KEYS: Record<string, string> = {
  bus: "bus_array",
  line: "line_array",
  generator: "generator_array",
  demand: "demand_array",
};

/** Choices of a reference field from the network document. */
export function referenceOptions(spec: FieldSpec, network: Document): Option[] {
  const key = spec.reference ? REFERENCE_KEYS[spec.reference] : undefined;
  const items = key ? network[key] : undefined;
  if (!Array.isArray(items)) return [];
  return items
    .filter((e): e is Element & { uid: number } => typeof e.uid === "number")
    .map((e) => ({ value: e.uid, label: `${String(e.name ?? e.uid)} (${e.uid})` }));
}

/** Set (or remove, with undefined) one member, returning a new element. */
export function withValue(element: Element, name: string, value: JsonValue | undefined): Element {
  if (value !== undefined) return { ...element, [name]: value };
  return Object.fromEntries(Object.entries(element).filter(([k]) => k !== name));
}
