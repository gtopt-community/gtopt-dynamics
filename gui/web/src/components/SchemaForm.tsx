// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Form of one element, generated from its model schema. */

import { useState } from "react";

import {
  addTag,
  fieldsOf,
  formatValue,
  parseInput,
  parseScalar,
  referenceOptions,
  setMapEntry,
  validateField,
  type FieldSpec,
} from "../schema/form";
import type { Badge } from "../model/layers";
import type { Document, Element, Issue, JsonValue, ModelSchema, Scalar } from "../schema/types";

interface Props {
  model: ModelSchema;
  element: Element;
  network: Document;
  issues: Issue[];
  changed: Set<string>;
  onChange(name: string, value: JsonValue | undefined): void;
  idPrefix: string;
  /** fields cannot be edited (a library record not unlocked): all, or per field */
  locked?: boolean | ((name: string) => boolean);
  /** where a field's value comes from (multi-file cases) */
  badge?: (name: string) => Badge | null;
}

export function SchemaForm({ model, element, network, issues, changed, onChange, idPrefix, locked = false, badge }: Props) {
  const specs = fieldsOf(model);
  const groups: [string, FieldSpec[]][] = [
    ["Identity", specs.filter((s) => s.group === "identity")],
    ["Links", specs.filter((s) => s.group === "link")],
    ["Parameters", specs.filter((s) => s.group === "parameter")],
  ];
  return (
    <div className="form">
      {groups
        .filter(([, list]) => list.length)
        .map(([title, list]) => (
          <fieldset key={title} disabled={locked === true}>
            <legend>{title}</legend>
            {list.map((spec) => (
              <Field
                key={`${idPrefix}-${spec.name}`}
                id={`${idPrefix}-${spec.name}`}
                spec={spec}
                value={element[spec.name]}
                network={network}
                serverIssue={issues.find((i) => i.field === spec.name)}
                changed={changed.has(spec.name)}
                badge={badge?.(spec.name) ?? null}
                disabled={typeof locked === "function" && locked(spec.name)}
                onChange={(v) => onChange(spec.name, v)}
              />
            ))}
          </fieldset>
        ))}
    </div>
  );
}

interface FieldProps {
  id: string;
  spec: FieldSpec;
  value: JsonValue | undefined;
  network: Document;
  serverIssue: Issue | undefined;
  changed: boolean;
  badge: Badge | null;
  disabled?: boolean;
  onChange(v: JsonValue | undefined): void;
}

function Field({ id, spec, value, network, serverIssue, changed, badge, disabled = false, onChange }: FieldProps) {
  // Text being typed that does not parse yet stays local until it does.
  const [draft, setDraft] = useState<{ text: string; error: string | null } | null>(null);
  const localError = draft?.error ?? validateField(spec, value);
  const message = localError ?? serverIssue?.message ?? null;
  const severity = localError ? "error" : serverIssue?.severity;
  const unit = spec.unit && spec.unit !== "-" ? spec.unit : null;

  let input;
  if (spec.widget === "tags") {
    input = <TagsInput id={id} spec={spec} value={Array.isArray(value) ? value : []} onChange={onChange} />;
  } else if (spec.widget === "keyvalue") {
    const map = value && typeof value === "object" && !Array.isArray(value) ? value : {};
    input = <KeyValueInput id={id} spec={spec} value={map} onChange={onChange} />;
  } else if (spec.widget === "raw") {
    input = (
      <code id={id} className="raw" title="type not editable in the GUI; kept as is">
        {value === undefined ? "—" : JSON.stringify(value)}
      </code>
    );
  } else if (spec.widget === "checkbox") {
    input = (
      <input id={id} type="checkbox" checked={value === true} onChange={(e) => onChange(e.target.checked)} />
    );
  } else if (spec.widget === "select" || spec.widget === "reference") {
    const options: { value: string; label: string; disabled?: boolean }[] =
      spec.widget === "select"
        ? (spec.choices ?? []).map((c) => ({
            value: c,
            label: spec.choiceLabels ? `${c} → ${spec.choiceLabels[c] ?? ""}` : c,
            disabled: spec.choiceLabels?.[c] === "unsupported",
          }))
        : referenceOptions(spec, network).map((o) => ({ value: String(o.value), label: o.label }));
    const current = formatValue(value);
    input = (
      <select
        id={id}
        value={current}
        onChange={(e) => onChange(parseInput(spec, e.target.value).value)}
      >
        {!spec.required && <option value="">—</option>}
        {current !== "" && !options.some((o) => o.value === current) && (
          <option value={current}>{current} (missing)</option>
        )}
        {options.map((o) => (
          <option key={o.value} value={o.value} disabled={o.disabled ?? false}>
            {o.label}
          </option>
        ))}
      </select>
    );
  } else {
    input = (
      <input
        id={id}
        type="text"
        inputMode={spec.widget === "text" ? "text" : "decimal"}
        value={draft?.text ?? formatValue(value)}
        placeholder={spec.default !== undefined && spec.default !== null ? String(spec.default) : ""}
        onChange={(e) => {
          const parsed = parseInput(spec, e.target.value);
          if (parsed.error === "must be a number" || parsed.error === "must be an integer") {
            setDraft({ text: e.target.value, error: parsed.error });
            return;
          }
          setDraft(null);
          onChange(parsed.value);
        }}
        onBlur={() => setDraft(null)}
      />
    );
  }

  return (
    <div className={`field ${severity ? `has-${severity}` : ""} ${changed ? "changed" : ""}`}>
      <label htmlFor={id} title={spec.description}>
        {spec.label}
        {spec.required && <span className="req" aria-label="required">*</span>}
        {badge && (
          <span className={`fbadge ${badge.kind}`} title={badge.title}>
            {badge.text}
          </span>
        )}
      </label>
      <fieldset className="control" disabled={disabled}>
        {input}
        {unit && <span className="unit">{unit}</span>}
      </fieldset>
      {spec.description && <div className="help">{spec.description}</div>}
      {message && (
        <div className={`msg ${severity ?? ""}`} role={severity === "error" ? "alert" : undefined}>
          {message}
        </div>
      )}
    </div>
  );
}

interface ContainerProps<T> {
  id: string;
  spec: FieldSpec;
  value: T;
  onChange(v: JsonValue | undefined): void;
}

/** String / number list as removable tags plus an input (Enter or comma adds). */
function TagsInput({ id, spec, value, onChange }: ContainerProps<Scalar[]>) {
  const [text, setText] = useState("");
  const parsed = text.trim() ? parseScalar(spec, text) : null;
  const add = () => {
    if (!parsed || parsed.error) return;
    onChange(addTag(value, parsed.value));
    setText("");
  };
  return (
    <div className="tags">
      {value.map((tag, i) => (
        <span className="tag" key={`${String(tag)}-${i}`}>
          {String(tag)}
          <button
            type="button"
            aria-label={`Remove ${String(tag)}`}
            onClick={() => {
              const next = value.filter((_, j) => j !== i);
              onChange(next.length || spec.required ? next : undefined);
            }}
          >
            ×
          </button>
        </span>
      ))}
      <input
        id={id}
        type="text"
        value={text}
        placeholder="add…"
        aria-invalid={parsed?.error ? true : undefined}
        onChange={(e) => {
          if (e.target.value.endsWith(",")) {
            const p = parseScalar(spec, e.target.value.slice(0, -1));
            if (!p.error) {
              onChange(addTag(value, p.value));
              setText("");
              return;
            }
          }
          setText(e.target.value);
        }}
        onKeyDown={(e) => {
          if (e.key === "Enter") {
            e.preventDefault();
            add();
          } else if (e.key === "Backspace" && text === "" && value.length) {
            onChange(value.slice(0, -1));
          }
        }}
        onBlur={add}
      />
    </div>
  );
}

/** String-keyed map as a two-column table with add / rename / remove. */
function KeyValueInput({ id, spec, value, onChange }: ContainerProps<{ [key: string]: Scalar }>) {
  const [draft, setDraft] = useState({ key: "", value: "" });
  const entries = Object.entries(value);
  const draftValue = parseScalar(spec, draft.value);
  const set = (next: { [key: string]: Scalar }) =>
    onChange(Object.keys(next).length || spec.required ? next : undefined);
  return (
    <table className="kv" id={id}>
      <tbody>
        {entries.map(([k, v]) => (
          <tr key={k}>
            <td>
              <input
                aria-label={`${spec.name} key ${k}`}
                defaultValue={k}
                onBlur={(e) => {
                  const nk = e.target.value.trim();
                  if (nk && nk !== k && !(nk in value)) set(setMapEntry(value, nk, v, k));
                  else e.target.value = k;
                }}
              />
            </td>
            <td>
              <input
                aria-label={`${spec.name} ${k}`}
                defaultValue={String(v)}
                key={String(v)}
                onBlur={(e) => {
                  const p = parseScalar(spec, e.target.value);
                  if (!p.error) set(setMapEntry(value, k, p.value));
                }}
              />
            </td>
            <td>
              <button type="button" aria-label={`Remove ${k}`} onClick={() => set(setMapEntry(value, k, undefined))}>
                ×
              </button>
            </td>
          </tr>
        ))}
        <tr>
          <td>
            <input
              aria-label={`${spec.name} new key`}
              placeholder="key"
              value={draft.key}
              onChange={(e) => setDraft({ ...draft, key: e.target.value })}
            />
          </td>
          <td>
            <input
              aria-label={`${spec.name} new value`}
              placeholder="value"
              value={draft.value}
              onChange={(e) => setDraft({ ...draft, value: e.target.value })}
            />
          </td>
          <td>
            <button
              type="button"
              disabled={!draft.key.trim() || draft.key.trim() in value || draftValue.error !== null}
              onClick={() => {
                set(setMapEntry(value, draft.key.trim(), draftValue.value));
                setDraft({ key: "", value: "" });
              }}
            >
              Add
            </button>
          </td>
        </tr>
      </tbody>
    </table>
  );
}
