// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Model explorer table: every element of one model, bulk edit by column. */

import { useState } from "react";

import { modelOf, useChanges, useDocs, useIssues } from "../hooks";
import { items, refId, type DocName } from "../model/case";
import { fieldsOf, formatValue, parseInput, validateField } from "../schema/form";
import { useApp } from "../store";

export function ModelTable({ doc, arrayKey }: { doc: DocName; arrayKey: string }) {
  const schemas = useApp((s) => s.schemas);
  const select = useApp((s) => s.select);
  const selected = useApp((s) => s.selected);
  const setField = useApp((s) => s.setField);
  const addElement = useApp((s) => s.addElement);
  const docs = useDocs();
  const { byElement } = useIssues();
  const changed = new Set(useChanges());
  const [picked, setPicked] = useState<Set<number>>(new Set());
  const [fill, setFill] = useState({ field: "", value: "" });
  const model = modelOf(schemas, doc, arrayKey);
  if (!model) return <div className="focus-empty">Unknown model {arrayKey}</div>;
  const specs = fieldsOf(model);
  const rows = items(docs[doc], arrayKey);
  const fillSpec = specs.find((s) => s.name === fill.field);
  const fillParsed = fillSpec ? parseInput(fillSpec, fill.value) : null;

  return (
    <div className="mtable">
      <div className="mtable-bar">
        <h3>
          {model.title} <span className="meta">{rows.length} elements</span>
        </h3>
        {model.description && <span className="meta">{model.description}</span>}
        <button type="button" onClick={() => addElement(doc, model)}>
          Add
        </button>
        <span className="sep" />
        <span className="meta">{picked.size} selected</span>
        <label htmlFor="fill-field">Set</label>
        <select id="fill-field" value={fill.field} onChange={(e) => setFill({ ...fill, field: e.target.value })}>
          <option value="">field…</option>
          {specs
            .filter((s) => s.group === "parameter")
            .map((s) => (
              <option key={s.name} value={s.name}>
                {s.name}
              </option>
            ))}
        </select>
        <label htmlFor="fill-value">to</label>
        <input id="fill-value" type="text" value={fill.value} onChange={(e) => setFill({ ...fill, value: e.target.value })} />
        <button
          type="button"
          disabled={!fillSpec || !picked.size || !fillParsed || fillParsed.error !== null}
          title={fillParsed?.error ?? ""}
          onClick={() => {
            if (!fillSpec || !fillParsed) return;
            for (const index of picked) setField({ doc, key: arrayKey, index }, fillSpec.name, fillParsed.value);
          }}
        >
          Apply
        </button>
      </div>
      <div className="scroll">
        <table>
          <thead>
            <tr>
              <th>
                <input
                  type="checkbox"
                  aria-label="Select all"
                  checked={rows.length > 0 && picked.size === rows.length}
                  onChange={(e) => setPicked(e.target.checked ? new Set(rows.map((_, i) => i)) : new Set())}
                />
              </th>
              {specs.map((s) => (
                <th key={s.name} title={s.description}>
                  {s.name}
                  {s.unit && s.unit !== "-" && <small> {s.unit}</small>}
                </th>
              ))}
            </tr>
          </thead>
          <tbody>
            {rows.map((row, index) => {
              const id = refId({ doc, key: arrayKey, index });
              const issues = byElement.get(id) ?? [];
              return (
                <tr key={id} className={selected === id ? "selected" : ""} onClick={() => select(id)}>
                  <td>
                    <input
                      type="checkbox"
                      aria-label={`Select row ${index + 1}`}
                      checked={picked.has(index)}
                      onClick={(e) => e.stopPropagation()}
                      onChange={(e) => {
                        const next = new Set(picked);
                        if (e.target.checked) next.add(index);
                        else next.delete(index);
                        setPicked(next);
                      }}
                    />
                  </td>
                  {specs.map((s) => {
                    const err = validateField(s, row[s.name]) ?? issues.find((i) => i.field === s.name)?.message;
                    return (
                      <td
                        key={s.name}
                        className={`${err ? "has-error" : ""} ${changed.has(`${id}/${s.name}`) ? "changed" : ""}`}
                        title={err ?? undefined}
                      >
                        <input
                          aria-label={`${s.name} row ${index + 1}`}
                          defaultValue={formatValue(row[s.name])}
                          key={formatValue(row[s.name])}
                          placeholder={s.default !== undefined && s.default !== null ? String(s.default) : ""}
                          onBlur={(e) => {
                            if (e.target.value === formatValue(row[s.name])) return;
                            const p = parseInput(s, e.target.value);
                            if (p.error === "must be a number") return;
                            setField({ doc, key: arrayKey, index }, s.name, p.value);
                          }}
                        />
                      </td>
                    );
                  })}
                </tr>
              );
            })}
          </tbody>
        </table>
      </div>
    </div>
  );
}
