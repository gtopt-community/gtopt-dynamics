// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Steps of the guided tours (views to open, parts to outline, text). */

import type { Dock, Focus } from "../store";
import { type Plant, refId } from "./case";

export interface TourStep {
  title: string;
  body: string;
  /** element outlined while the step is shown */
  target: string;
  focus?: (g1: Plant | undefined) => Partial<Focus> | null;
  dock?: Dock;
}

const plantOf = (g1: Plant | undefined) => (g1 ? { kind: "plant" as const, target: refId(g1.generator) } : null);

export const KUNDUR_TOUR: TourStep[] = [
  {
    title: "The case",
    body: "Kundur's two-area system: four 900 MVA steam units (G1, G2 in area 1; G3, G4 in area 2) linked by a weak 230 kV tie. The Navigator lists plants, zones and buses; the icons are each plant's health: inputs validated, initialised in equilibrium, quick test passed.",
    target: "nav[aria-label='Navigator']",
  },
  {
    title: "A plant",
    body: "Each plant is a generator with one slot per role: machine (6th-order round rotor), exciter (SEXS), PSS (STAB1) and governor (TGOV1). Click a device to edit it in the inspector on the right; empty slots offer the models of their role.",
    target: ".plant",
    focus: plantOf,
  },
  {
    title: "Templates",
    body: "Apply a full plant in one step: steam (this case's data), salient-pole hydro or a classical machine. The machine base is sized from the scheduled power; Ctrl+Z undoes it.",
    target: ".plant-head .template",
    focus: plantOf,
  },
  {
    title: "Block diagram",
    body: "The exciter as the engine builds it: parameter values on the blocks, limits and their kind. After a run the wires carry the signal values at the time picked on the slider.",
    target: "[data-testid='block-diagram']",
    focus: (g1) => {
      const avr = g1?.devices.find((d) => d.role === "exciter");
      return avr ? { kind: "blocks", target: refId(avr.ref) } : null;
    },
  },
  {
    title: "Events and quick tests",
    body: "The case applies a bolted three-phase fault at B1, the terminal of G1, at 1 s and clears it 100 ms later. Quick tests add a standard disturbance (fault, line trip, load step) and lengthen the run so that it settles before it is judged.",
    target: "[aria-label='Quick test']",
    focus: () => ({ kind: "events", target: null }),
  },
  {
    title: "Run",
    body: "Pick the solver and the horizon and press Run. The run uses the saved documents, so save your edits first. 10–15 s lets the inter-area swing settle.",
    target: ".runopts",
    dock: "run",
  },
  {
    title: "Verdicts and health",
    body: "When the run ends: initialisation residual, rotor-angle spread to the centre of inertia, swing damping, final voltages and speed, each good / warning / serious / critical. The plant and zone health icons update with them.",
    target: ".dock-body",
    dock: "run",
  },
  {
    title: "Plots and comparison",
    body: "Plot any signal, scrub in time (the diagrams follow the cursor), export CSV or Parquet, and compare a run with another run or a reference file within a tolerance.",
    target: ".dock-body",
    dock: "plots",
  },
];

