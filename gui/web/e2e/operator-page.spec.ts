// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Operator page from a diagram side-car.  The diagram is synthetic
 * (generated here from the Kundur network: buses on a grid, one
 * connector per branch) so no operator data is needed.
 */
import { copyFileSync, mkdirSync, readFileSync, writeFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

import { expect, test } from "@playwright/test";

interface Bus {
  uid: number;
  name: string;
}
interface Line {
  uid: number;
  name: string;
  bus_a: number;
  bus_b: number;
}

function syntheticCase(): string {
  const here = dirname(fileURLToPath(import.meta.url));
  const src = join(here, "..", "..", "..", "cases", "kundur_k2a");
  const dir = join(process.env.STABGUI_WORKDIR ?? "", "e2e-cases", "k2a_diagram");
  mkdirSync(dir, { recursive: true });
  for (const f of ["k2a.json", "k2a.dyn.json"]) copyFileSync(join(src, f), join(dir, f));
  const net = JSON.parse(readFileSync(join(src, "k2a.json"), "utf-8")) as { bus_array: Bus[]; line_array: Line[] };
  const pos = new Map(net.bus_array.map((b, i) => [b.uid, { x: 20 + (i % 4) * 40, y: 20 + Math.floor(i / 4) * 40 }]));
  const symbols = net.bus_array.map((b) => ({
    id: `b${b.uid}`,
    symbol: "TermStrip",
    ...pos.get(b.uid),
    rot: 0,
    w: 1,
    h: 1,
    element: { class: "bus", array: "bus_array", uid: b.uid, name: b.name },
  }));
  const connectors = net.line_array.map((l) => {
    const a = pos.get(l.bus_a) ?? { x: 0, y: 0 };
    const b = pos.get(l.bus_b) ?? { x: 0, y: 0 };
    return {
      id: `l${l.uid}`,
      points: [[a.x, a.y], [a.x, b.y], [b.x, b.y]],
      from: `b${l.bus_a}`,
      to: `b${l.bus_b}`,
      element: { class: "line", array: "line_array", uid: l.uid, name: l.name },
    };
  });
  const diagram = {
    format: "gtopt-diagram",
    version: 1,
    pages: [{ id: "1", name: "Synthetic Kundur", kind: "network", extent: [10, 10, 150, 130], symbols, connectors }],
    geo: { substations: [{ name: "Area 1", lat: -33, lon: -70, buses: [1, 2, 5, 6] }, { name: "Area 2", lat: -34, lon: -71, buses: [3, 4, 10, 11] }] },
  };
  writeFileSync(join(dir, "k2a.diagram.json"), JSON.stringify(diagram));
  return dir;
}

test("operator page selects case elements; map opens the page", async ({ page }) => {
  const dir = syntheticCase();
  await page.goto("/");
  await page.getByLabel("Path below an allowed root").fill(dir);
  await page.getByRole("button", { name: "Open", exact: true }).click();

  await page.getByRole("tab", { name: "Operator page" }).click();
  const sheet = page.getByTestId("operator-page");
  await expect(sheet.locator(".dg-bus")).toHaveCount(11);
  await sheet.locator(".dg-bus").filter({ hasText: "B7" }).locator("line.hitbox").click({ force: true });
  await expect(page.getByRole("heading", { name: "B7", level: 2 })).toBeVisible();
  await sheet.locator(".dg-con").first().locator("polyline.hitbox").click({ force: true });
  await expect(page.getByRole("heading", { name: "L5-6", level: 2 })).toBeVisible();

  await page.getByRole("tab", { name: "Map" }).click();
  await expect(page.getByTestId("geo-overview").locator("circle")).toHaveCount(2);
  await page.getByTestId("geo-overview").locator("circle").first().click();
  await expect(page.getByRole("tab", { name: "Operator page" })).toHaveAttribute("aria-selected", "true");
});
