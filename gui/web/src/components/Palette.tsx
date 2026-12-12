// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Command palette (Ctrl+K): elements by fuzzy name, and actions in context. */

import uFuzzy from "@leeoniya/ufuzzy";
import { Command } from "cmdk";
import { useMemo, useState } from "react";

import { useDocs } from "../hooks";
import { parseRefId, searchEntries } from "../model/case";
import { redo, undo, useApp } from "../store";

const fuzzy = new uFuzzy({ intraMode: 1 });

interface Action {
  id: string;
  label: string;
  run(): void;
}

export function Palette({ actions }: { actions: Action[] }) {
  const open = useApp((s) => s.paletteOpen);
  const setPalette = useApp((s) => s.setPalette);
  const schemas = useApp((s) => s.schemas);
  const docs = useDocs();
  const [query, setQuery] = useState("");
  const entries = useMemo(() => (schemas ? searchEntries(docs, schemas) : []), [docs, schemas]);
  const haystack = useMemo(() => entries.map((e) => e.text), [entries]);
  const hits = useMemo(() => {
    if (!query.trim()) return entries.slice(0, 30);
    const [idx, info, order] = fuzzy.search(haystack, query, 1);
    if (!idx) return [];
    const ranked = order && info ? order.map((o) => info.idx[o]) : idx;
    return ranked.slice(0, 50).flatMap((i) => (i === undefined || !entries[i] ? [] : [entries[i]]));
  }, [query, entries, haystack]);
  const close = () => {
    setPalette(false);
    setQuery("");
  };
  const all: Action[] = [
    ...actions,
    { id: "undo", label: "Undo", run: undo },
    { id: "redo", label: "Redo", run: redo },
  ];
  const q = query.toLowerCase();

  return (
    <Command.Dialog
      open={open}
      onOpenChange={(o) => (o ? setPalette(true) : close())}
      label="Command palette"
      shouldFilter={false}
      className="palette"
    >
      <Command.Input value={query} onValueChange={setQuery} placeholder="Element, model or action…" />
      <Command.List>
        <Command.Empty>No match.</Command.Empty>
        <Command.Group heading="Actions">
          {all
            .filter((a) => !q || a.label.toLowerCase().includes(q))
            .map((a) => (
              <Command.Item
                key={a.id}
                value={`action-${a.id}`}
                onSelect={() => {
                  close();
                  a.run();
                }}
              >
                {a.label}
              </Command.Item>
            ))}
        </Command.Group>
        <Command.Group heading="Elements">
          {hits.map((e) => (
            <Command.Item
              key={e.id}
              value={e.id}
              onSelect={() => {
                close();
                const s = useApp.getState();
                s.select(e.id);
                const ref = parseRefId(e.id);
                if (ref?.key === "generator_array") s.setFocus({ kind: "plant", target: e.id });
                else s.setFocus({ kind: "neighbourhood", target: e.id });
              }}
            >
              <span>{e.label}</span>
              <span className="chip">{e.kind}</span>
            </Command.Item>
          ))}
        </Command.Group>
      </Command.List>
    </Command.Dialog>
  );
}
