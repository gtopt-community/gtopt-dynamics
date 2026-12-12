// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Event timeline (one lane per element) above the event table. */

import { useDocs } from "../hooks";
import { items, label, refId } from "../model/case";
import { useApp } from "../store";
import { ModelTable } from "./ModelTable";
import { QuickTests } from "./QuickTests";

const KEY = "event_array";

export function EventsView() {
  const docs = useDocs();
  const select = useApp((s) => s.select);
  const selected = useApp((s) => s.selected);
  const events = items(docs.dynamic, KEY);
  const times = events.map((e) => (typeof e.time === "number" ? e.time : 0));
  const tMax = Math.max(1, ...times) * 1.25;
  const target = (e: (typeof events)[number]) => {
    for (const [f, key] of [
      ["bus", "bus_array"],
      ["line", "line_array"],
      ["generator", "generator_array"],
      ["demand", "demand_array"],
    ] as const) {
      const uid = e[f];
      if (typeof uid === "number") return `${f} ${label(items(docs.network, key).find((x) => x.uid === uid), String(uid))}`;
    }
    return "system";
  };
  const lanes = [...new Set(events.map(target))];
  const ticks = Array.from({ length: 6 }, (_, i) => (tMax * i) / 5);

  return (
    <div className="events">
      <QuickTests />
      <div className="timeline" role="list" aria-label="Event timeline">
        {lanes.map((lane) => (
          <div className="lane" key={lane} role="listitem">
            <span className="lane-name">{lane}</span>
            <div className="lane-track">
              {events.map((e, index) => {
                if (target(e) !== lane) return null;
                const id = refId({ doc: "dynamic", key: KEY, index });
                const t = typeof e.time === "number" ? e.time : 0;
                const type = String(e.type ?? "");
                return (
                  <button
                    type="button"
                    key={id}
                    className={`ev ev-${type.includes("clear") || type.includes("close") ? "end" : "start"} ${selected === id ? "selected" : ""}`}
                    style={{ left: `${(100 * t) / tMax}%` }}
                    onClick={() => select(id)}
                    title={`${label(e)} · ${type} at ${t} s`}
                  >
                    <span>{label(e)}</span>
                    <small>{t} s</small>
                  </button>
                );
              })}
            </div>
          </div>
        ))}
        <div className="axis">
          <span className="lane-name" />
          <div className="lane-track">
            {ticks.map((t) => (
              <span key={t} style={{ left: `${(100 * t) / tMax}%` }}>
                {t.toFixed(t < 2 ? 2 : 1)} s
              </span>
            ))}
          </div>
        </div>
      </div>
      <ModelTable doc="dynamic" arrayKey={KEY} />
    </div>
  );
}
