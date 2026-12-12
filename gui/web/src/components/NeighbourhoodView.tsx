// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Neighbourhood focus view: k hops around the selection, ELK layered layout. */

import {
  Background,
  Controls,
  Handle,
  Position,
  ReactFlow,
  type Edge,
  type Node,
  type NodeProps,
} from "@xyflow/react";
import "@xyflow/react/dist/style.css";
import { memo, useEffect, useMemo, useState } from "react";

import { useDocs, useIssues } from "../hooks";
import { busOf, parseRefId } from "../model/case";
import { neighbourhoodGraph, type GNode } from "../model/graph";
import { layoutGraph, type Positions } from "../model/layout";
import { voltageBand, type VoltageBand } from "../viz/angles";
import { useApp } from "../store";

type FlowData = GNode & {
  selected: boolean;
  issue: "error" | "warning" | null;
  value: string | null;
  band: VoltageBand | null;
  [key: string]: unknown;
};

const GridNode = memo(function GridNode({ data }: NodeProps<Node<FlowData>>) {
  return (
    <div
      className={`gn gn-${data.kind} ${data.selected ? "selected" : ""} ${data.issue ? `has-${data.issue}` : ""} ${data.band ? `band-${data.band}` : ""}`}
    >
      <Handle type="target" position={Position.Top} isConnectable={false} />
      {data.kind === "generator" && <span className="gsym" aria-hidden="true">~</span>}
      <span className="gl">{data.label}</span>
      {data.sub && <span className="gs">{data.sub}</span>}
      {data.value && <span className="gv">{data.value}</span>}
      <Handle type="source" position={Position.Bottom} isConnectable={false} />
    </div>
  );
});

const nodeTypes = { grid: GridNode };

const BANDS: [VoltageBand, string][] = [
  ["low2", "< 0.90"],
  ["low1", "0.90–0.95"],
  ["normal", "0.95–1.05"],
  ["high1", "1.05–1.10"],
  ["high2", "> 1.10"],
];

export function NeighbourhoodView({ values }: { values?: Map<string, number> }) {
  const [hover, setHover] = useState<{ x: number; y: number; title: string; info: string } | null>(null);
  const scrubT = useApp((s) => s.scrubT);
  const docs = useDocs();
  const focus = useApp((s) => s.focus);
  const setFocus = useApp((s) => s.setFocus);
  const selected = useApp((s) => s.selected);
  const select = useApp((s) => s.select);
  const { byElement } = useIssues();

  const seeds = useMemo(() => {
    const ref = focus.target ? parseRefId(focus.target) : null;
    if (ref) return busOf(docs, ref);
    const first = docs.network.bus_array;
    return Array.isArray(first) && typeof first[0]?.uid === "number" ? [first[0].uid] : [];
  }, [focus.target, docs]);
  const graph = useMemo(() => neighbourhoodGraph(docs.network, seeds, focus.k), [docs.network, seeds, focus.k]);
  const topo = useMemo(
    () => graph.nodes.map((n) => n.id).join(",") + "|" + graph.edges.map((e) => e.id).join(","),
    [graph],
  );
  const [pos, setPos] = useState<{ topo: string; at: Positions } | null>(null);

  useEffect(() => {
    let live = true;
    layoutGraph(graph)
      .then((at) => {
        if (live) setPos({ topo, at });
      })
      .catch(() => {
        // Fallback grid when the worker is unavailable.
        const at: Positions = {};
        graph.nodes.forEach((n, i) => (at[n.id] = { x: (i % 5) * 170, y: Math.floor(i / 5) * 90 }));
        if (live) setPos({ topo, at });
      });
    return () => {
      live = false;
    };
    // Layout only when the topology changes, not on every parameter edit.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [topo]);

  const nodes: Node<FlowData>[] = graph.nodes.map((n) => {
    const issues = n.ref ? (byElement.get(n.ref) ?? []) : [];
    return {
      id: n.id,
      type: "grid",
      position: pos?.at[n.id] ?? { x: 0, y: 0 },
      data: {
        ...n,
        selected: n.ref !== null && n.ref === selected,
        issue: issues.some((i) => i.severity === "error") ? "error" : issues.length ? "warning" : null,
        value: n.ref && values?.has(n.ref) ? `${(values.get(n.ref) ?? 0).toFixed(3)} p.u.` : null,
        band: n.ref && values?.has(n.ref) ? voltageBand(values.get(n.ref) ?? 1) : null,
      },
      draggable: false,
    };
  });
  const edges: Edge[] = graph.edges.map((e) => ({
    id: e.id,
    source: e.source,
    target: e.target,
    label: e.label || undefined,
    type: "step",
    className: e.ref === selected ? "selected" : "",
    data: { ref: e.ref, info: e.info, name: e.label },
  }));
  const ready = pos?.topo === topo;

  return (
    <div className="neigh">
      <div className="neigh-bar">
        <label htmlFor="khops">Hops</label>
        <input
          id="khops"
          type="range"
          min={1}
          max={6}
          value={focus.k}
          onChange={(e) => setFocus({ k: Number(e.target.value) })}
        />
        <span className="num">{focus.k}</span>
        <span className="meta">
          {graph.nodes.filter((n) => n.kind === "bus").length} buses ·{" "}
          {graph.nodes.filter((n) => n.kind === "stub").length} boundary lines
        </span>
      </div>
      <div className="flow" data-testid="neighbourhood">
        {ready ? (
          <ReactFlow
            nodes={nodes}
            edges={edges}
            nodeTypes={nodeTypes}
            fitView
            minZoom={0.2}
            nodesConnectable={false}
            onNodeClick={(_, n) => n.data.ref && select(n.data.ref as string)}
            onNodeDoubleClick={(_, n) => n.data.ref && setFocus({ target: n.data.ref as string })}
            onEdgeMouseEnter={(ev, e) => {
              const d = e.data as { info?: string; name?: string } | undefined;
              const box = (ev.currentTarget as Element).closest(".flow")?.getBoundingClientRect();
              if (d?.info && box) setHover({ x: ev.clientX - box.left, y: ev.clientY - box.top, title: d.name ?? "", info: d.info });
            }}
            onEdgeMouseLeave={() => setHover(null)}
            onEdgeClick={(_, e) => {
              const ref = (e.data as { ref?: string | null } | undefined)?.ref;
              if (ref) select(ref);
            }}
            proOptions={{ hideAttribution: false }}
          >
            <Background gap={24} size={1} />
            <Controls showInteractive={false} />
          </ReactFlow>
        ) : (
          <div className="focus-empty">Laying out…</div>
        )}
        {hover && (
          <div className="edge-tip" role="tooltip" style={{ left: hover.x + 12, top: hover.y + 12 }}>
            {hover.title && <strong>{hover.title}</strong>}
            <span>{hover.info}</span>
          </div>
        )}
        {values && (
          <div className="vlegend" aria-label={`Bus voltage at ${(scrubT ?? 0).toFixed(3)} s`}>
            <span>|V| p.u. at {(scrubT ?? 0).toFixed(3)} s</span>
            {BANDS.map(([b, text]) => (
              <span key={b} className={`sw band-${b}`}>
                {text}
              </span>
            ))}
          </div>
        )}
      </div>
    </div>
  );
}
