// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Guided tour of the Kundur two-area case: each step opens a view and
 * outlines the part it explains.  Nothing is edited or run by the tour.
 */

import { useEffect, useState } from "react";

import { usePlants } from "../hooks";
import type { TourStep } from "../model/tour";
import { useApp } from "../store";

export function Tour({ steps, onClose }: { steps: TourStep[]; onClose: () => void }) {
  const [i, setI] = useState(0);
  const setFocus = useApp((s) => s.setFocus);
  const setDock = useApp((s) => s.setDock);
  const plants = usePlants();
  const step = steps[i];
  const g1 = plants[0];
  useEffect(() => {
    if (!step) return;
    const f = step.focus?.(g1);
    if (f) setFocus(f);
    if (step.dock) setDock(step.dock);
    // outline the step's target once the view has rendered
    let el: Element | null = null;
    const id = requestAnimationFrame(() => {
      el = document.querySelector(step.target);
      el?.classList.add("tour-target");
      el?.scrollIntoView({ block: "nearest" });
    });
    return () => {
      cancelAnimationFrame(id);
      el?.classList.remove("tour-target");
    };
    // g1 is stable for the tour; re-running on every plant edit would jump views
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [step, setFocus, setDock]);
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.key === "Escape") onClose();
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [onClose]);
  if (!step) return null;
  return (
    <aside className="tour" role="dialog" aria-label="Guided tour" aria-live="polite">
      <header>
        <strong>{step.title}</strong>
        <span className="meta">
          {i + 1} / {steps.length}
        </span>
      </header>
      <p>{step.body}</p>
      <footer>
        <button type="button" onClick={onClose}>
          Close
        </button>
        <span className="grow" />
        <button type="button" onClick={() => setI(i - 1)} disabled={i === 0}>
          Back
        </button>
        {i < steps.length - 1 ? (
          <button type="button" className="primary" onClick={() => setI(i + 1)}>
            Next
          </button>
        ) : (
          <button type="button" className="primary" onClick={onClose}>
            Done
          </button>
        )}
      </footer>
    </aside>
  );
}
