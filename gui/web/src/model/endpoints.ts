// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Plain-language names of block-graph signal endpoints (gui/docs/block-graph-schema.md). */

const NAMES: Record<string, string> = {
  "machine.vt": "terminal voltage |Vt|",
  "machine.vt_re": "terminal voltage, real part",
  "machine.vt_im": "terminal voltage, imaginary part",
  "machine.it": "terminal current",
  "machine.it_re": "terminal current, real part",
  "machine.it_im": "terminal current, imaginary part",
  "machine.pe": "electrical power",
  "machine.pm": "mechanical power",
  "machine.pacc": "accelerating power",
  "machine.qe": "reactive power",
  "machine.ifd": "field current",
  "machine.w": "rotor speed",
  "machine.dw": "speed deviation",
  "machine.delta": "rotor angle",
  "machine.efd": "field voltage",
  "bus.f": "bus frequency 1 + Δf [p.u.]",
  "bus.df": "bus frequency deviation Δf [p.u.]",
  init: "set at initialisation",
  const: "constant",
};

/** "bus frequency 1 + Δf [p.u.] (bus.f)"; unknown endpoints as they are; "" = unsupported. */
export function endpointLabel(endpoint: string): string {
  if (endpoint === "") return "unsupported";
  if (endpoint.startsWith("slot.")) {
    const [, role, sig] = endpoint.split(".");
    return `${sig ?? ""} of the ${role ?? ""} (${endpoint})`;
  }
  const name = NAMES[endpoint];
  return name ? `${name} (${endpoint})` : endpoint;
}

/** Choices of a selector field ("ics") from the model's block graph, if any. */
export function selectorChoices(
  inputs: { select?: string; choices?: Record<string, string> }[] | undefined,
  field: string,
): Record<string, string> | undefined {
  return inputs?.find((s) => s.select === field && s.choices)?.choices;
}
