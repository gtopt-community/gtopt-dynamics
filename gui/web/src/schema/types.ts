// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** JSON Schema subset served by the backend (`/api/schema/{document}`). */

export type JsonType = "number" | "integer" | "string" | "boolean" | "array" | "object";
export type Scalar = number | string | boolean | null;
/** Members are scalars, string / number lists, or string-keyed maps. */
export type JsonValue = Scalar | Scalar[] | { [key: string]: Scalar };
export type Element = Record<string, JsonValue>;
export type Document = Record<string, Element[] | Element | undefined>;

export interface PropertySchema {
  /** absent for a type the GUI does not know (`x-unsupported`) */
  type?: JsonType;
  items?: { type: JsonType };
  additionalProperties?: { type: JsonType } | boolean;
  "x-unsupported"?: string;
  description?: string;
  minimum?: number;
  maximum?: number;
  enum?: (string | number)[];
  default?: JsonValue;
  "x-unit"?: string;
  "x-reference"?: "bus" | "line" | "generator" | "demand" | string;
}

export type Role =
  | "machine"
  | "exciter"
  | "governor"
  | "pss"
  | "ibr"
  | "load"
  | "event"
  | "options"
  | "bus"
  | "branch"
  | "generator"
  | "demand"
  | "controller"
  | "other";

export interface BlockSignal {
  id: string;
  label: string;
  unit?: string;
  source?: string;
  sink?: string;
  optional?: boolean;
  /** integer field that picks the source among `choices` (e.g. "ics") */
  select?: string;
  /** field value ("1") -> source endpoint ("" = value not supported) */
  choices?: Record<string, string>;
  /** field name or number qualifying the source (bus.f / bus.df: meter filter time constant T_f) */
  param?: string | number;
}

export interface BlockSpec {
  id: string;
  type: string;
  label?: string;
  signs?: string;
  inputs?: string[];
  params?: Record<string, string>;
  limits?: { min?: string; max?: string; kind?: string };
  state?: string;
}

/** Controller block graph of a model (gui/docs/block-graph-schema.md). */
export interface BlockGraph {
  version: number;
  reference?: string;
  inputs: BlockSignal[];
  outputs: BlockSignal[];
  blocks: BlockSpec[];
  edges: { from: string; to: string; state?: string }[];
}

export interface ModelSchema {
  type: "object";
  title: string;
  description?: string;
  properties: Record<string, PropertySchema>;
  required: string[];
  "x-role": Role;
  "x-key": string;
  "x-kind": "array" | "object";
  "x-attach"?: string;
  "x-blocks"?: BlockGraph;
}

export interface DocumentSchema {
  $id: string;
  title: string;
  properties: Record<string, unknown>;
  $defs: Record<string, ModelSchema>;
}

export interface Issue {
  document: "network" | "dynamic" | string;
  path: string;
  message: string;
  severity: "error" | "warning" | string;
  element?: string | null;
  field?: string | null;
  rule?: string | null;
}

export interface CheckReport {
  checker: string;
  ok: boolean;
  issues: Issue[];
}
