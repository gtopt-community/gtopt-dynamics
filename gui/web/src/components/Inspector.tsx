// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Right panel: the schema form of the selected element. */

import { useMemo } from "react";

import { modelOf, useChanges, useDocs, useIssues } from "../hooks";
import { elementAt, label, parseRefId } from "../model/case";
import { fieldBadge, originOf, plantsOfType, typeValue, type Badge } from "../model/layers";
import { isProtectionKey, OVERRIDABLE, overridesOf } from "../model/protections";
import { useApp } from "../store";
import { SchemaForm } from "./SchemaForm";

export function Inspector() {
  const selected = useApp((s) => s.selected);
  const schemas = useApp((s) => s.schemas);
  const setField = useApp((s) => s.setField);
  const removeElement = useApp((s) => s.removeElement);
  const setFocus = useApp((s) => s.setFocus);
  const caseInfo = useApp((s) => s.caseInfo);
  const instances = useApp((s) => s.instances);
  const libraryEdits = useApp((s) => s.libraryEdits);
  const unlocked = useApp((s) => s.libraryUnlocked);
  const unlockLibrary = useApp((s) => s.unlockLibrary);
  const docs = useDocs();
  const { byElement } = useIssues();
  const allChanges = useChanges();
  const ref = selected ? parseRefId(selected) : null;
  const element = ref ? elementAt(docs, ref) : undefined;
  const model = ref ? modelOf(schemas, ref.doc, ref.key) : undefined;
  const changed = useMemo(() => {
    const prefix = `${selected}/`;
    return new Set(allChanges.filter((c) => c.startsWith(prefix)).map((c) => c.slice(prefix.length)));
  }, [allChanges, selected]);

  if (!ref || !element || !model || !selected) {
    return (
      <aside className="inspector empty">
        <p>Select an element in the navigator, a diagram or a table.</p>
        <p className="hint">
          <kbd>Ctrl</kbd> <kbd>K</kbd> finds any element or action.
        </p>
      </aside>
    );
  }
  const origin = caseInfo ? originOf(caseInfo, ref.doc, ref.key, element) : null;
  const isUnlocked = unlocked.includes(selected);
  const libraryElement = origin?.kind === "library" && !origin.plant_type;
  // a library protection record: its settings are overridden in the instance
  // file; the other fields (and the library itself) only after asking
  const protection = libraryElement && isProtectionKey(ref.key);
  const overrides = protection ? overridesOf(caseInfo?.protection_overrides, ref.key, element.uid) : null;
  const locked: boolean | ((name: string) => boolean) = protection
    ? (name: string) => !isUnlocked && !OVERRIDABLE.has(name)
    : libraryElement && !isUnlocked;
  const protectionBadge = (name: string): Badge | null => {
    if (!protection || isUnlocked || !OVERRIDABLE.has(name)) return null;
    const ov = overrides?.get(name);
    if (ov) return { text: "override", title: `instance override (${ov.reason ?? "no reason given"})`, kind: "override" };
    if (changed.has(name)) return { text: "override", title: "saved as an instance override of the library value", kind: "override" };
    return { text: "library", title: `library value (${origin?.file ?? ""})`, kind: "library" };
  };
  const typeOf = (field: string) =>
    origin?.plant_type && origin.role && caseInfo ? typeValue(caseInfo, libraryEdits, origin.plant_type, origin.role, field) : undefined;
  const askType = () => {
    if (!origin?.plant_type) return;
    const n = plantsOfType(instances, origin.plant_type);
    const ok = window.confirm(
      `Change plant type "${origin.plant_type}" in ${origin.library ?? "its library"}?\n\n` +
        `Edits of ${label(element)} will change the type, and the ${n} plant${n === 1 ? "" : "s"} of the type ` +
        "that do not override the value follow.",
    );
    if (ok) unlockLibrary(selected);
  };
  const askLibrary = () => {
    const ok = window.confirm(`${label(element)} is defined in the library ${origin?.file ?? ""}, shared with other cases.\n\nEdit it there?`);
    if (ok) unlockLibrary(selected);
  };
  return (
    <aside className="inspector" aria-label="Inspector">
      <header>
        <h2>{label(element)}</h2>
        <div className="sub">
          <span className="chip">{model.title}</span> {model["x-role"]}
        </div>
        {model.description && <p className="desc">{model.description}</p>}
        <div className="provenance" aria-label="Provenance">
          {!origin && <span className="prov file">new · saved in the case's instance file</span>}
          {origin && !origin.plant_type && (
            <span className={`prov ${origin.kind === "library" ? "library" : "file"}`} title={`${origin.kind} file`}>
              {origin.kind === "library" ? "library" : origin.kind === "events" ? "events" : "file"} · {origin.file}
            </span>
          )}
          {origin?.plant_type && (
            <>
              <span className="prov type" title={origin.library ?? ""}>
                plant type {origin.plant_type} · {origin.library}
              </span>
              <span className="prov file">instance · {origin.file}</span>
              <p className="meta">
                {isUnlocked
                  ? `Edits change the type "${origin.plant_type}" (saved in ${origin.library ?? "the library"}).`
                  : `Edits override this plant only (saved in ${origin.file}).`}{" "}
                {!isUnlocked && (
                  <button type="button" className="link" onClick={askType}>
                    Edit the type instead…
                  </button>
                )}
              </p>
            </>
          )}
          {protection && (
            <p className="meta">
              {isUnlocked ? (
                "Edits change the library record."
              ) : (
                <>
                  Settings you change are saved as overrides in the case's instance file; the library stays as is.{" "}
                  <button type="button" className="link" onClick={askLibrary}>
                    Edit the library record…
                  </button>
                </>
              )}
            </p>
          )}
          {libraryElement && !protection && (
            <p className="meta">
              {locked ? (
                <button type="button" className="link" onClick={askLibrary}>
                  Edit the library record…
                </button>
              ) : (
                "Edits change the library record."
              )}
            </p>
          )}
        </div>
        <div className="actions">
          <button
            type="button"
            onClick={() => setFocus({ kind: "neighbourhood", target: selected })}
            title="Network around this element"
          >
            Neighbourhood
          </button>
          <button type="button" className="danger" onClick={() => removeElement(ref)}>
            Delete
          </button>
        </div>
      </header>
      <SchemaForm
        model={model}
        element={element}
        network={docs.network}
        issues={byElement.get(selected) ?? []}
        changed={changed}
        idPrefix={`f-${ref.key}-${ref.index}`}
        onChange={(name, value) => setField(ref, name, value)}
        locked={locked}
        badge={(name) => protectionBadge(name) ?? fieldBadge(origin, name, element[name], typeOf(name))}
      />
    </aside>
  );
}
