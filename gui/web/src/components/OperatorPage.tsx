// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * The operator's own single-line page (PowerFactory, via the pf2gtopt
 * diagram side-car), drawn in SVG: connectors as drawn, bus bars over
 * their connections, generic glyphs for the rest.  Click selects the
 * gtopt element; buses take the |V| band of the scrubbed time.
 */

import { useEffect, useMemo, useState } from "react";

import { api, type DiagramPage, type DiagramSymbol } from "../api";
import { useDocs, useIssues } from "../hooks";
import { busOf, parseRefId } from "../model/case";
import { busBar, elementKey, elementRef, glyphOf, pageBox, pagesFor } from "../model/diagram";
import { useApp } from "../store";
import { voltageBand } from "../viz/angles";

export function OperatorPage({ values }: { values?: Map<string, number> }) {
  const meta = useApp((s) => s.meta);
  const index = useApp((s) => s.diagram);
  const focus = useApp((s) => s.focus);
  const setFocus = useApp((s) => s.setFocus);
  const selected = useApp((s) => s.selected);
  const select = useApp((s) => s.select);
  const setError = useApp((s) => s.setError);
  const docs = useDocs();
  const { byElement } = useIssues();
  const [filter, setFilter] = useState("");
  const [loaded, setLoaded] = useState<DiagramPage | null>(null);

  // Page of the selection when none is chosen: the most specific page drawing its bus.
  const suggested = useMemo(() => {
    if (!index) return null;
    const ref = selected ? parseRefId(selected) : null;
    const keys = ref ? busOf(docs, ref).map((b) => elementKey("bus_array", b)) : [];
    return pagesFor(index.pages, keys)[0]?.id ?? index.pages[0]?.id ?? null;
  }, [index, selected, docs]);
  const pageId = focus.target && index?.pages.some((p) => p.id === focus.target) ? focus.target : suggested;
  const page = loaded?.id === pageId ? loaded : null;

  useEffect(() => {
    if (!meta || !pageId) return;
    let live = true;
    api.diagramPage(meta.id, pageId).then(
      (p) => live && setLoaded(p),
      (e: unknown) => setError(String(e)),
    );
    return () => {
      live = false;
    };
  }, [meta, pageId, setError]);

  const drawn = useMemo(() => {
    if (!page) return null;
    const refOf = new Map<string, string | null>();
    for (const s of page.symbols) refOf.set(s.id, elementRef(docs.network, s.element));
    return { refOf, box: pageBox(page) };
  }, [page, docs.network]);

  if (!index) return <div className="focus-empty">This case has no operator diagram (pf2gtopt diagram.json).</div>;
  const q = filter.toLowerCase();
  const list = index.pages.filter((p) => !q || p.name.toLowerCase().includes(q)).slice(0, 200);

  const cls = (ref: string | null) => {
    if (!ref) return "";
    const issues = byElement.get(ref) ?? [];
    const v = values?.get(ref);
    return [
      ref === selected ? "selected" : "",
      issues.some((i) => i.severity === "error") ? "has-error" : issues.length ? "has-warning" : "",
      v !== undefined ? `band-${voltageBand(v)}` : "",
      "hit",
    ].join(" ");
  };

  const glyph = (s: DiagramSymbol, ref: string | null) => {
    if (s.visible === false) return null;
    const g = glyphOf(s);
    const t = `translate(${s.x} ${s.y}) rotate(${s.rot})`;
    const name = s.element?.name ?? "";
    const onClick = ref ? () => select(ref) : undefined;
    const title = name ? <title>{`${name} (${s.element?.class ?? ""})`}</title> : null;
    switch (g) {
      case "bus": {
        const [x0, y0, x1, y1] = busBar(s, page?.connectors ?? []);
        const vertical = x0 === x1;
        return (
          <g key={s.id} className={`dg-bus ${cls(ref)}`} onClick={onClick}>
            {title}
            <line className="hitbox" x1={x0} y1={y0} x2={x1} y2={y1} />
            <line x1={x0} y1={y0} x2={x1} y2={y1} />
            <text x={vertical ? x0 + 1.5 : x0} y={vertical ? y0 - 1 : y0 - 1.2}>
              {name}
            </text>
          </g>
        );
      }
      case "node":
        return <circle key={s.id} className={`dg-node ${cls(ref)}`} cx={s.x} cy={s.y} r={0.9} onClick={onClick}>{title}</circle>;
      case "generator":
        return (
          <g key={s.id} className={`dg-sym ${cls(ref)}`} transform={t} onClick={onClick}>
            {title}
            <circle r={3.5} />
            <path d="M-2 0c0.7-1.6 1.3-1.6 2 0s1.3 1.6 2 0" />
          </g>
        );
      case "transformer":
        return (
          <g key={s.id} className={`dg-sym ${cls(ref)}`} transform={t} onClick={onClick}>
            {title}
            <circle cy={-1.4} r={2.2} />
            <circle cy={1.4} r={2.2} />
          </g>
        );
      case "transformer3":
        return (
          <g key={s.id} className={`dg-sym ${cls(ref)}`} transform={t} onClick={onClick}>
            {title}
            <circle cx={-1.2} cy={-1} r={2} />
            <circle cx={1.2} cy={-1} r={2} />
            <circle cy={1.2} r={2} />
          </g>
        );
      case "load":
        return (
          <g key={s.id} className={`dg-sym ${cls(ref)}`} transform={t} onClick={onClick}>
            {title}
            <path d="M0 -3V1M-1.8 1H1.8L0 3.4Z" />
          </g>
        );
      case "switch":
        return <rect key={s.id} className={`dg-sw ${cls(ref)}`} x={s.x - 1} y={s.y - 1} width={2} height={2} onClick={onClick}>{title}</rect>;
      case "shunt":
        return (
          <g key={s.id} className={`dg-sym ${cls(ref)}`} transform={t} onClick={onClick}>
            {title}
            <path d="M0 -3V0M-2 0H2M-2 1H2" />
          </g>
        );
      case "marker":
        return ref ? <circle key={s.id} className={`dg-mark ${cls(ref)}`} cx={s.x} cy={s.y} r={0.7} onClick={onClick}>{title}</circle> : null;
      default:
        return null;
    }
  };

  return (
    <div className="oppage">
      <aside className="pagelist" aria-label="Operator pages">
        <input type="search" id="page-filter" placeholder={`${index.pages.length} pages…`} value={filter} onChange={(e) => setFilter(e.target.value)} />
        <ul>
          {list.map((p) => (
            <li key={p.id}>
              <button type="button" className={`row ${p.id === pageId ? "active" : ""}`} onClick={() => setFocus({ kind: "diagram", target: p.id })}>
                {p.name}
                <span className="meta">{p.kind}</span>
              </button>
            </li>
          ))}
        </ul>
      </aside>
      <div className="sheet" data-testid="operator-page">
        {page && drawn ? (
          <svg viewBox={drawn.box.join(" ")} preserveAspectRatio="xMidYMid meet" role="img" aria-label={page.name}>
            {page.connectors.map((c) => {
              const ref = elementRef(docs.network, c.element);
              const pts = c.points.map((pt) => pt.join(",")).join(" ");
              return (
                <g key={c.id} className={`dg-con ${cls(ref)}`} onClick={ref ? () => select(ref) : undefined}>
                  {c.element?.name && <title>{`${c.element.name} (${c.element.class})`}</title>}
                  {ref && <polyline className="hitbox" points={pts} />}
                  <polyline points={pts} />
                </g>
              );
            })}
            {page.symbols.map((s) => glyph(s, drawn.refOf.get(s.id) ?? null))}
          </svg>
        ) : (
          <div className="focus-empty">Loading page…</div>
        )}
      </div>
    </div>
  );
}
