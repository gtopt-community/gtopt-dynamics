// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Problems panel (Locate refocuses) and the list of unsaved changes. */

import { useIssues, useChanges, useDocs } from "../hooks";
import { elementAt, label, parseRefId } from "../model/case";
import { useApp } from "../store";

function locate(id: string) {
  const s = useApp.getState();
  s.select(id);
  const ref = parseRefId(id);
  if (ref?.key === "event_array") s.setFocus({ kind: "events", target: null });
  else if (ref) s.setFocus({ kind: "table", target: `${ref.doc}:${ref.key}` });
}

export function Problems() {
  const { issues } = useIssues();
  const docs = useDocs();
  if (!issues.length) return <p className="ok-note">No problems: the case passes the input checks.</p>;
  const sorted = [...issues].sort((a, b) => Number(b.severity === "error") - Number(a.severity === "error"));
  return (
    <div className="scroll">
      <table className="problems">
        <thead>
          <tr>
            <th>Severity</th>
            <th>Element</th>
            <th>Field</th>
            <th>Message</th>
            <th />
          </tr>
        </thead>
        <tbody>
          {sorted.map((i, n) => {
            const [key, index] = i.path.split("/");
            const id = key && index && /^\d+$/.test(index) ? `${i.document}:${key}/${index}` : null;
            const ref = id ? parseRefId(id) : null;
            const name = ref ? label(elementAt(docs, ref), i.path) : (i.element ?? i.path);
            return (
              <tr key={`${i.path}-${n}`} className={i.severity}>
                <td>
                  <span className={`badge ${i.severity}`}>{i.severity}</span>
                </td>
                <td>
                  {name} <small>{key}</small>
                </td>
                <td>{i.field ?? ""}</td>
                <td>{i.message}</td>
                <td>
                  {id && (
                    <button type="button" onClick={() => locate(id)}>
                      Locate
                    </button>
                  )}
                </td>
              </tr>
            );
          })}
        </tbody>
      </table>
    </div>
  );
}

export function Changes() {
  const list = useChanges();
  const saved = useApp((s) => s.saved);
  const setField = useApp((s) => s.setField);
  const docs = useDocs();
  if (!list.length) return <p className="ok-note">No unsaved changes.</p>;
  return (
    <div className="scroll">
      <table className="changes">
        <thead>
          <tr>
            <th>Element</th>
            <th>Field</th>
            <th>Saved</th>
            <th>Now</th>
            <th />
          </tr>
        </thead>
        <tbody>
          {list.map((c) => {
            const [head, field] = [c.split("/").slice(0, 2).join("/"), c.split("/")[2]];
            const ref = parseRefId(head);
            const now = ref ? elementAt(docs, ref) : undefined;
            const was = ref && saved ? elementAt(saved, ref) : undefined;
            return (
              <tr key={c}>
                <td>
                  <button type="button" className="link" onClick={() => ref && locate(head)}>
                    {label(now ?? was, head)}
                  </button>
                </td>
                <td>{field ?? (now ? (was ? "" : "added") : "removed")}</td>
                <td className="num">{field && was ? String(was[field] ?? "—") : ""}</td>
                <td className="num">{field && now ? String(now[field] ?? "—") : ""}</td>
                <td>
                  {ref && field && was && now && (
                    <button type="button" onClick={() => setField(ref, field, was[field])}>
                      Revert
                    </button>
                  )}
                </td>
              </tr>
            );
          })}
        </tbody>
      </table>
    </div>
  );
}
