// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Kundur two-area case: open, edit a parameter, run, plot. */
import { expect, test } from "@playwright/test";

const shots = process.env.STABGUI_SCREENSHOTS;

async function shot(page: import("@playwright/test").Page, name: string) {
  if (shots) await page.screenshot({ path: `${shots}/${name}.png` });
}

test("open kundur_k2a, edit, run and plot", async ({ page }) => {
  await page.goto("/");
  await expect(page.getByRole("heading", { name: "Open a stability case" })).toBeVisible();
  await shot(page, "01-case-browser");
  await page.getByRole("button", { name: /^kundur_k2a(?!_lib)/ }).click();

  // Plant view of G1 with its slots.
  await page.getByRole("navigation", { name: "Navigator" }).getByRole("button", { name: /\bG1\b/ }).click();
  await expect(page.getByRole("region", { name: "Exciter / AVR" })).toBeVisible();
  await shot(page, "02-plant-frame");

  // Edit the exciter gain: an invalid value is flagged inline, a valid one marks the change.
  await page.getByRole("region", { name: "Exciter / AVR" }).getByRole("button", { name: /sexs/ }).click();
  const tb = page.locator("#f-sexs_array-0-tb");
  await tb.fill("-1");
  await expect(page.locator(".field.has-error")).toHaveCount(1);
  await expect(page.getByRole("button", { name: "Run", exact: true })).toHaveCount(0);
  await tb.fill("12");
  await expect(page.locator(".field.has-error")).toHaveCount(0);
  // Both edits were one typing burst: a single undo step back to the saved value.
  await expect(page.getByRole("button", { name: /1 changes/ })).toBeEnabled();
  await shot(page, "03-inspector-edit");

  // Undo / redo of the edit.
  await page.waitForTimeout(900);
  await page.getByRole("button", { name: "Undo" }).click();
  await expect(page.getByRole("button", { name: /0 changes/ })).toBeDisabled();
  await page.getByRole("button", { name: "Redo" }).click();
  await expect(page.getByRole("button", { name: /1 changes/ })).toBeEnabled();

  // Neighbourhood of the generator bus.
  await page.getByRole("tab", { name: "Neighbourhood" }).click();
  await expect(page.getByTestId("neighbourhood").locator(".gn-bus").first()).toBeVisible();
  await shot(page, "04-neighbourhood");

  // Run (saves first) and wait for the engine.
  await page.getByRole("tab", { name: "Run" }).click();
  // 12 s: the fault at 1 s has settled, so the quick tests are judged
  await page.getByLabel("Horizon").fill("12");
  await page.getByRole("button", { name: "Save and run" }).click();
  await expect(page.locator(".runhead .state")).toHaveText("finished", { timeout: 90_000 });
  await shot(page, "05-run");

  // Screening verdicts of the finished run.
  const verdicts = page.getByRole("region", { name: "Run verdicts" });
  await expect(verdicts.locator(".vtile")).toHaveCount(5);
  await expect(verdicts.locator('[data-verdict="init"] .status-chip')).toHaveText("Good");
  await expect(verdicts.getByText("Rotor angle spread")).toBeVisible();
  await shot(page, "08-verdicts");

  // Plant and zone health from the run: validated, initialised, quick test.
  await page.getByRole("navigation", { name: "Navigator" }).getByRole("button", { name: /\bG1\b/ }).click();
  const healthList = page.getByRole("list", { name: "Health" });
  await expect(healthList.locator("li").filter({ hasText: "Validated" })).toHaveClass(/s-good/);
  await expect(healthList.locator("li").filter({ hasText: "Initialised" })).toHaveClass(/s-good/);
  await expect(healthList.locator("li").filter({ hasText: "Quick test" })).toHaveClass(/s-good/);
  await expect(page.getByRole("navigation", { name: "Navigator" }).getByText("4/4 healthy")).toBeVisible();
  await expect(page.getByRole("navigation", { name: "Navigator" }).getByText(/Zones \d+\/\d+ healthy/)).toBeVisible();
  await shot(page, "10-health");

  // Guided tour: each step opens its view and outlines the part it explains.
  await page.getByRole("button", { name: "Tour", exact: true }).click();
  const tour = page.getByRole("dialog", { name: "Guided tour" });
  await expect(tour).toContainText("1 / 8");
  await tour.getByRole("button", { name: "Next" }).click();
  await expect(page.locator(".plant.tour-target")).toBeVisible();
  await tour.getByRole("button", { name: "Next" }).click();
  await tour.getByRole("button", { name: "Next" }).click();
  await expect(page.locator("[data-testid='block-diagram'].tour-target")).toBeVisible();
  await shot(page, "11-tour");
  await page.keyboard.press("Escape");
  await expect(tour).toHaveCount(0);

  // Plant template: G4 becomes a classical machine in one undo step.
  await page.getByRole("navigation", { name: "Navigator" }).getByRole("button", { name: /\bG4\b/ }).click();
  await page.locator("#template-4").selectOption("classical");
  await expect(page.getByRole("region", { name: "Exciter / AVR" })).not.toContainText("G4.avr");
  await expect(page.locator(".plant")).toContainText("gencls");
  await shot(page, "12-template");
  await page.getByRole("button", { name: "Undo" }).click();
  await expect(page.locator(".plant")).toContainText("sixth");

  // Plot rotor angles.
  await page.getByRole("button", { name: "Plot results" }).click();
  await page.getByRole("button", { name: "Rotor angles" }).click();
  await expect(page.locator(".chart canvas").first()).toBeVisible();
  await expect(page.locator(".u-legend .u-series")).toHaveCount(5);
  await shot(page, "06-plots");

  // Operating point table.
  await page.getByRole("tab", { name: "Operating point" }).click();
  await expect(page.getByRole("heading", { name: "Generators" })).toBeVisible();

  // Quick test: a cleared fault adds two events.
  await page.getByRole("tab", { name: "Events" }).click();
  const qt = page.getByRole("form", { name: "Quick test" });
  await qt.locator("#qt-bus").selectOption({ label: "B8" });
  await qt.getByRole("button", { name: "Add events" }).click();
  await expect(qt.getByRole("status")).toHaveText("added 2 events");
  await expect(page.getByRole("button", { name: /fault_B8/ })).toBeVisible();

  // Block diagram of the AVR from the engine's block graph; a block focuses its parameter.
  await page.getByRole("tab", { name: "Plant" }).click();
  await page.getByRole("button", { name: "Block diagram of G1.avr" }).click();
  const bd = page.getByTestId("block-diagram");
  await expect(bd.getByRole("button", { name: "exc lag" })).toBeVisible();
  await expect(page.getByRole("heading", { name: "G1.avr", level: 2 })).toBeVisible();
  // SEXS: Vref − |Vt| + Vs + VOEL + VUEL + VSCL
  await expect(bd.locator(".bd-sign.minus")).toHaveCount(1);
  await expect(bd.locator(".bd-sign.plus")).toHaveCount(5);
  await expect(bd.getByText("non-windup limit")).toBeVisible();
  // Live values of the last run on the wires, at the time picked on the slider.
  await expect(bd.locator(".bd-live").first()).toBeVisible();
  const efd = bd.locator(".bd-live").filter({ has: page.locator("title", { hasText: "G1.avr.efd" }) }).first();
  const slider = page.getByLabel("Time of the values shown");
  await slider.fill("0.5");
  const before = await efd.textContent();
  await slider.fill("1.05");
  await expect(efd).not.toHaveText(before ?? "");
  await shot(page, "07-block-diagram");
  await bd.getByRole("button", { name: "exc lag" }).click();
  await expect(page.locator("#f-sexs_array-0-k")).toBeFocused();

  // Compare the run with itself scaled by 1.05: error, tolerance verdict.
  await page.getByRole("tab", { name: "Compare" }).click();
  await page.locator("#cmp-a-col").selectOption("G1.dw");
  await page.locator("#cmp-b-src").selectOption("run");
  await page.locator("#cmp-b-col").selectOption("G1.dw");
  await page.locator("#cmp-b-scale").fill("1.05");
  await page.getByRole("button", { name: "Compare", exact: true }).click();
  const cmp = page.getByRole("list", { name: "Comparison" });
  await expect(cmp.locator(".status-chip")).toHaveText("Not judged");
  await cmp.getByPlaceholder("none").fill("1e-9");
  await expect(cmp.locator(".status-chip")).not.toHaveText("Not judged");
  await cmp.getByPlaceholder("none").fill("1");
  await expect(cmp.locator(".status-chip")).toHaveText("Good");
  await cmp.getByPlaceholder("none").fill("2e-4");
  await expect(cmp.locator(".status-chip")).toHaveText("Warning");
  // a taller window and dock, so the overlay and the error chart both show
  await page.setViewportSize({ width: 1440, height: 1500 });
  await page.evaluate(() => document.documentElement.style.setProperty("--dock-h", "1000px"));
  await expect(page.getByText(/^Error A − B/)).toBeVisible();
  await shot(page, "09-compare");
});
