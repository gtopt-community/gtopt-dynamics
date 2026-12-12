// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** |V| of every bus at the scrubbed time of the active run (diagram labels). */

import type { Table } from "apache-arrow";
import { useEffect, useMemo, useState } from "react";

import { api } from "../api";
import { items, label, refId } from "../model/case";
import { useApp } from "../store";
import { valueAt } from "../viz/palette";

export function useBusValues(): Map<string, number> | undefined {
  const meta = useApp((s) => s.meta);
  const run = useApp((s) => s.activeRun);
  const scrubT = useApp((s) => s.scrubT);
  const network = useApp((s) => s.network);
  const [loaded, setLoaded] = useState<{ run: string; table: Table } | null>(null);
  const table = loaded && loaded.run === run && scrubT !== null ? loaded.table : null;
  const buses = useMemo(
    () => items(network, "bus_array").map((b, index) => ({ id: refId({ doc: "network", key: "bus_array", index }), col: `${label(b)}.vm` })),
    [network],
  );

  useEffect(() => {
    if (!meta || !run || scrubT === null) return;
    let live = true;
    api.columns(meta.id, run).then(async (cols) => {
      const names = new Set(cols.map((c) => c.name));
      const wanted = buses.map((b) => b.col).filter((c) => names.has(c));
      if (wanted.length && live) setLoaded({ run, table: await api.trajectory(meta.id, run, wanted, 2000) });
    }, () => undefined);
    return () => {
      live = false;
    };
    // Reload only for another run; scrubbing reuses the table.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [meta, run, buses, scrubT === null]);

  return useMemo(() => {
    if (!table || scrubT === null) return undefined;
    const t = table.getChild("t")?.toArray() as Float64Array | undefined;
    if (!t) return undefined;
    const out = new Map<string, number>();
    for (const b of buses) {
      const y = table.getChild(b.col)?.toArray() as Float64Array | undefined;
      const v = y ? valueAt(t, y, scrubT) : null;
      if (v !== null) out.set(b.id, v);
    }
    return out;
  }, [table, scrubT, buses]);
}
