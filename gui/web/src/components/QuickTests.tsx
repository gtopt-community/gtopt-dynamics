// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Quick-test bar of the Events view: adds a ready event sequence. */

import { useState } from "react";

import { useDocs } from "../hooks";
import { items, label } from "../model/case";
import { type QuickTest, quickTestEvents } from "../model/quicktest";
import { RUN_DEFAULTS, settleHorizon, useApp } from "../store";

const KINDS: [QuickTest, string][] = [
  ["fault", "Bus fault, cleared"],
  ["fault_trip", "Bus fault, cleared by opening a line"],
  ["line_trip", "Line trip"],
  ["load_step", "Load step"],
];

export function QuickTests() {
  const docs = useDocs();
  const schemas = useApp((s) => s.schemas);
  const addElement = useApp((s) => s.addElement);
  const runOptions = useApp((s) => s.runOptions);
  const setRunOptions = useApp((s) => s.setRunOptions);
  const [kind, setKind] = useState<QuickTest>("fault");
  const [bus, setBus] = useState("");
  const [line, setLine] = useState("");
  const [time, setTime] = useState("1");
  const [clear, setClear] = useState("0.1");
  const [g, setG] = useState("0.1");
  const [msg, setMsg] = useState<string | null>(null);
  const model = schemas?.dynamic.$defs.event;
  const buses = items(docs.network, "bus_array");
  const lines = items(docs.network, "line_array");
  const usesBus = kind !== "line_trip";
  const usesLine = kind === "line_trip" || kind === "fault_trip";
  const busEl = buses.find((b) => String(b.uid) === bus);
  const lineEl = lines.find((l) => String(l.uid) === line);

  const add = () => {
    if (!model) return;
    const ev = quickTestEvents({
      kind,
      time: Number(time),
      clear: Number(clear),
      g: Number(g),
      ...(busEl && typeof busEl.uid === "number" ? { bus: busEl.uid, busName: label(busEl) } : {}),
      ...(lineEl && typeof lineEl.uid === "number" ? { line: lineEl.uid, lineName: label(lineEl) } : {}),
    });
    if (typeof ev === "string") {
      setMsg(ev);
      return;
    }
    for (const e of ev) addElement("dynamic", model, e);
    // a quick test is judged after the disturbance settles: make the horizon long enough
    const last = Math.max(...ev.map((e) => (typeof e.time === "number" ? e.time : 0)));
    const opts = runOptions ?? RUN_DEFAULTS;
    const need = settleHorizon(last);
    const added = `added ${ev.length} event${ev.length > 1 ? "s" : ""}`;
    if (opts.t_end < need) {
      setRunOptions({ ...opts, t_end: need });
      setMsg(`${added} · run horizon set to ${need} s`);
    } else setMsg(added);
  };

  return (
    <form
      className="quicktests"
      aria-label="Quick test"
      onSubmit={(e) => {
        e.preventDefault();
        add();
      }}
    >
      <label>
        Quick test
        <select value={kind} onChange={(e) => setKind(e.target.value as QuickTest)}>
          {KINDS.map(([k, name]) => (
            <option key={k} value={k}>
              {name}
            </option>
          ))}
        </select>
      </label>
      {usesBus && (
        <label>
          bus
          <select id="qt-bus" value={bus} onChange={(e) => setBus(e.target.value)}>
            <option value="">—</option>
            {buses.map((b) => (
              <option key={String(b.uid)} value={String(b.uid)}>
                {label(b)}
              </option>
            ))}
          </select>
        </label>
      )}
      {usesLine && (
        <label>
          line
          <select id="qt-line" value={line} onChange={(e) => setLine(e.target.value)}>
            <option value="">—</option>
            {lines.map((l) => (
              <option key={String(l.uid)} value={String(l.uid)}>
                {label(l)}
              </option>
            ))}
          </select>
        </label>
      )}
      <label>
        at <input inputMode="decimal" size={4} value={time} onChange={(e) => setTime(e.target.value)} /> s
      </label>
      {(kind === "fault" || kind === "fault_trip") && (
        <label>
          cleared after <input inputMode="decimal" size={5} value={clear} onChange={(e) => setClear(e.target.value)} /> s
        </label>
      )}
      {kind === "load_step" && (
        <label>
          g <input inputMode="decimal" size={5} value={g} onChange={(e) => setG(e.target.value)} /> p.u.
        </label>
      )}
      <button type="submit" disabled={!model}>
        Add events
      </button>
      {msg && <span className="meta" role="status">{msg}</span>}
    </form>
  );
}
