// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Landing view: cases under the allowed roots, uploads, recent workspaces. */

import { useEffect, useState } from "react";

import { api, type CaseInfo, type WorkspaceMeta } from "../api";
import { useApp } from "../store";

export function CaseBrowser() {
  const open = useApp((s) => s.open);
  const health = useApp((s) => s.health);
  const setError = useApp((s) => s.setError);
  const [cases, setCases] = useState<CaseInfo[] | null>(null);
  const [recent, setRecent] = useState<WorkspaceMeta[]>([]);
  const [path, setPath] = useState("");

  useEffect(() => {
    api.cases().then(setCases, (e: unknown) => setError(String(e)));
    api.workspaces().then(setRecent, () => setRecent([]));
  }, [setError]);

  const go = async (p: Promise<WorkspaceMeta>) => {
    try {
      await open((await p).id);
    } catch (e) {
      setError(e instanceof Error ? e.message : String(e));
    }
  };

  return (
    <main className="browser">
      <header>
        <h1>Open a stability case</h1>
        <p>
          A case is a network <code>*.json</code> with its dynamic side-car <code>*.dyn.json</code>. You edit a
          workspace copy; the original changes only with Save as.
        </p>
      </header>
      <div className="browser-grid">
        <section aria-label="Cases">
          <h2>Cases</h2>
          {cases === null ? (
            <p className="meta">Scanning {health?.roots.join(", ")}…</p>
          ) : cases.length === 0 ? (
            <p className="meta">No cases under {health?.roots.join(", ")}.</p>
          ) : (
            <ul className="cards">
              {cases.map((c) => (
                <li key={c.path}>
                  <button type="button" className="case-card" onClick={() => go(api.openCase(c.path))}>
                    <strong>{c.name}</strong>
                    <small>{c.path}</small>
                    <span className="meta">
                      {c.networks.join(", ")} · {c.dynamics.join(", ") || "no dynamic data"}
                      {c.references.length ? ` · ${c.references.length} reference` : ""}
                    </span>
                    {c.readme && <span className="readme">{c.readme.replace(/^\s*#+\s*/, "")}</span>}
                  </button>
                </li>
              ))}
            </ul>
          )}
        </section>
        <section aria-label="Open">
          <h2>Open a folder</h2>
          <form
            onSubmit={(e) => {
              e.preventDefault();
              if (path.trim()) void go(api.openCase(path.trim()));
            }}
          >
            <label htmlFor="case-path">Path below an allowed root</label>
            <div className="row-input">
              <input id="case-path" type="text" value={path} onChange={(e) => setPath(e.target.value)} placeholder="~/cases/my_case" />
              <button type="submit">Open</button>
            </div>
          </form>
          <h2>Upload</h2>
          <label htmlFor="case-upload">The two JSON files, or a zip</label>
          <input
            id="case-upload"
            type="file"
            multiple
            accept=".json,.zip"
            onChange={(e) => {
              const files = [...(e.target.files ?? [])];
              if (files.length) void go(api.upload(files));
            }}
          />
          {recent.length > 0 && (
            <>
              <h2>Workspaces</h2>
              <ul className="recent">
                {recent.map((w) => (
                  <li key={w.id}>
                    <button type="button" className="link" onClick={() => void open(w.id)}>
                      {w.name}
                    </button>
                    <small> {new Date(w.created).toLocaleString()}</small>
                  </li>
                ))}
              </ul>
            </>
          )}
        </section>
      </div>
    </main>
  );
}
