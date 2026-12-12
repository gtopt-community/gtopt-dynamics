// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Overview for navigation only: substations at their GPS position (no map
 * tiles, so no external service).  Click opens the substation's operator page.
 */

import { useEffect, useMemo, useRef, useState } from "react";

import { useIssues } from "../hooks";
import { elementKey, pagesFor, projectGeo } from "../model/diagram";
import { useApp } from "../store";

export function GeoOverview() {
  const index = useApp((s) => s.diagram);
  const setFocus = useApp((s) => s.setFocus);
  const network = useApp((s) => s.network);
  const { byElement } = useIssues();
  const box = useRef<HTMLDivElement>(null);
  const [size, setSize] = useState({ w: 600, h: 400 });
  const [hover, setHover] = useState<string | null>(null);
  useEffect(() => {
    const el = box.current;
    if (!el) return;
    const ro = new ResizeObserver(() => setSize({ w: el.clientWidth, h: el.clientHeight }));
    ro.observe(el);
    return () => ro.disconnect();
  }, []);
  const subs = useMemo(() => index?.geo?.substations ?? [], [index]);
  const pts = useMemo(() => projectGeo(subs, size.w, size.h), [subs, size]);
  const busIndex = useMemo(() => {
    const m = new Map<number, number>();
    const buses = network.bus_array;
    if (Array.isArray(buses)) buses.forEach((b, i) => typeof b.uid === "number" && m.set(b.uid, i));
    return m;
  }, [network]);

  if (!subs.length) return <div className="focus-empty">No GPS coordinates in this case's diagram.</div>;
  return (
    <div className="geo" ref={box} data-testid="geo-overview">
      <svg width={size.w} height={size.h} role="img" aria-label={`${subs.length} substations by GPS position`}>
        {subs.map((s, i) => {
          const p = pts[i];
          if (!p) return null;
          const bad = s.buses.some((b) => {
            const idx = busIndex.get(b);
            return idx !== undefined && byElement.has(`network:bus_array/${idx}`);
          });
          return (
            <circle
              key={`${s.name}-${i}`}
              cx={p.x}
              cy={p.y}
              r={hover === s.name ? 6 : 3.5}
              className={`geo-sub ${bad ? "has-warning" : ""}`}
              onMouseEnter={() => setHover(s.name)}
              onMouseLeave={() => setHover(null)}
              onClick={() => {
                const page = index ? pagesFor(index.pages, s.buses.map((b) => elementKey("bus_array", b)))[0] : undefined;
                if (page) setFocus({ kind: "diagram", target: page.id });
              }}
            >
              <title>{`${s.name} · ${s.buses.length} buses`}</title>
            </circle>
          );
        })}
      </svg>
      {hover && <div className="geo-label">{hover}</div>}
      <div className="geo-note">GPS positions only, no map tiles. Click a substation to open its page.</div>
    </div>
  );
}
