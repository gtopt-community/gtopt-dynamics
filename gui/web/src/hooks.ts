// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Derived views of the store, memoised per document change. */

import { useMemo } from "react";

import type { VerdictStatus } from "./api";
import { issuesByElement, plants, type DocName } from "./model/case";
import { plantSteps, worstOf, zoneSteps, zones } from "./model/health";
import { changes, useApp } from "./store";
import type { DocumentSchema, ModelSchema } from "./schema/types";

export function useDocs() {
  const network = useApp((s) => s.network);
  const dynamic = useApp((s) => s.dynamic);
  return useMemo(() => ({ network, dynamic }), [network, dynamic]);
}

export function usePlants() {
  const { network, dynamic } = useDocs();
  const schemas = useApp((s) => s.schemas);
  return useMemo(
    () => (schemas ? plants(network, dynamic, schemas.dynamic) : []),
    [network, dynamic, schemas],
  );
}

export function useIssues() {
  const check = useApp((s) => s.check);
  return useMemo(() => {
    const issues = check?.issues ?? [];
    return {
      issues,
      byElement: issuesByElement(issues),
      errors: issues.filter((i) => i.severity === "error").length,
      warnings: issues.filter((i) => i.severity !== "error").length,
    };
  }, [check]);
}

export function useChanges() {
  const saved = useApp((s) => s.saved);
  const docs = useDocs();
  return useMemo(() => changes(saved, docs), [saved, docs]);
}

/** Model schema of an array key in a document. */
export function modelOf(
  schemas: Record<DocName, DocumentSchema> | null,
  doc: DocName,
  key: string,
): ModelSchema | undefined {
  return schemas ? Object.values(schemas[doc].$defs).find((m) => m["x-key"] === key) : undefined;
}

/** Health steps of every plant and zone (the latest run vs the current inputs). */
export function useHealthSteps() {
  const plantsList = usePlants();
  const { byElement } = useIssues();
  const runHealth = useApp((s) => s.runHealth);
  const diagram = useApp((s) => s.diagram);
  const saved = useApp((s) => s.saved);
  const docs = useDocs();
  return useMemo(() => {
    // unsaved edits: the run cannot speak for what is on screen
    const stale = saved !== null && (saved.network !== docs.network || saved.dynamic !== docs.dynamic);
    const plantSteps_ = new Map(plantsList.map((p) => [p.name, plantSteps(p, byElement, runHealth, stale)]));
    const byBus = new Map<number, VerdictStatus>();
    for (const p of plantsList) {
      const tested = plantSteps_.get(p.name)?.find((s) => s.id === "tested")?.status ?? "info";
      if (p.bus !== null) byBus.set(p.bus, worstOf([byBus.get(p.bus) ?? "info", tested]));
    }
    const zoneList = zones(docs.network, diagram).map((z) => ({ zone: z, steps: zoneSteps(z, docs.network, byElement, runHealth, stale, byBus) }));
    return { plants: plantSteps_, zones: zoneList, stale, run: runHealth?.run ?? null };
  }, [plantsList, byElement, runHealth, diagram, saved, docs]);
}
