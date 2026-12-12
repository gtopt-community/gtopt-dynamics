// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** ELK layered layout in a Web Worker (lazy-loaded, off the main thread). */

import type { ELK as ElkApi } from "elkjs/lib/elk-api";

import type { Graph } from "./graph";

let elk: Promise<ElkApi> | null = null;

function engine(): Promise<ElkApi> {
  elk ??= import("elkjs/lib/elk-api").then(
    ({ default: ELK }) =>
      new ELK({
        workerFactory: () =>
          new Worker(new URL("elkjs/lib/elk-worker.min.js", import.meta.url), { type: "classic" }),
      }),
  );
  return elk;
}

export type Positions = Record<string, { x: number; y: number }>;

export async function layoutGraph(graph: Graph): Promise<Positions> {
  const out = await (await engine()).layout({
    id: "root",
    layoutOptions: {
      "elk.algorithm": "layered",
      "elk.direction": "DOWN",
      "elk.edgeRouting": "ORTHOGONAL",
      "elk.layered.spacing.nodeNodeBetweenLayers": "56",
      "elk.spacing.nodeNode": "36",
      "elk.layered.nodePlacement.strategy": "BRANDES_KOEPF",
    },
    children: graph.nodes.map((n) => ({ id: n.id, width: n.width, height: n.height })),
    edges: graph.edges.map((e) => ({ id: e.id, sources: [e.source], targets: [e.target] })),
  });
  const pos: Positions = {};
  for (const c of out.children ?? []) pos[c.id] = { x: c.x ?? 0, y: c.y ?? 0 };
  return pos;
}
