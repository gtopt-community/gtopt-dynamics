// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Multi-file Kundur: files, provenance, overrides and a plant-type edit. */
import { expect, test } from "@playwright/test";

const shots = process.env.STABGUI_SCREENSHOTS;

test("kundur_k2a_lib: provenance, override, plant-type edit", async ({ page }) => {
  await page.setViewportSize({ width: 1440, height: 1000 });
  await page.goto("/");
  await page.getByRole("button", { name: /^kundur_k2a_lib / }).click();

  const files = page.getByRole("list", { name: "Case files" });
  await expect(files.locator("li")).toHaveCount(4);
  await expect(files).toContainText("../../lib/plant_types/typical.json");
  await expect(files).toContainText("events_fault_b1.json");

  // G3: an instance of steam_kundur whose inertia is overridden.
  const nav = page.getByRole("navigation", { name: "Navigator" });
  await nav.getByRole("button", { name: /\bG3\b/ }).click();
  await expect(page.locator("#template-3")).toContainText("steam_kundur");
  await page.getByRole("region", { name: "Machine" }).getByRole("button", { name: /sixth/ }).click();
  const insp = page.getByRole("complementary", { name: "Inspector" });
  await expect(insp.getByLabel("Provenance")).toContainText("plant type steam_kundur");
  await expect(insp.getByLabel("Provenance")).toContainText("instance · kundur.dyn.json");
  await expect(insp.locator(".field", { has: page.locator("#f-sixth_array-2-h") }).locator(".fbadge")).toHaveText("override");
  await expect(insp.locator(".field", { has: page.locator("#f-sixth_array-2-xd") }).locator(".fbadge")).toHaveText("type");
  await expect(insp.locator(".field", { has: page.locator("#f-sixth_array-2-mbase") }).locator(".fbadge")).toHaveText("type");
  if (shots) await page.screenshot({ path: `${shots}/13-provenance.png` });

  // An edit overrides this plant only.
  await page.locator("#f-sixth_array-2-xd").fill("1.9");
  await expect(insp.locator(".field", { has: page.locator("#f-sixth_array-2-xd") }).locator(".fbadge")).toHaveText("override");

  // Editing the type asks first; then G1's AVR gain moves every steam_kundur plant.
  await nav.getByRole("button", { name: /\bG1\b/ }).click();
  await page.getByRole("region", { name: "Exciter / AVR" }).getByRole("button", { name: /sexs/ }).click();
  page.once("dialog", (d) => {
    expect(d.message()).toContain('Change plant type "steam_kundur"');
    void d.accept();
  });
  await insp.getByRole("button", { name: "Edit the type instead…" }).click();
  await expect(insp.getByLabel("Provenance")).toContainText('Edits change the type "steam_kundur"');
  await page.locator("#f-sexs_array-0-k").fill("150");
  await nav.getByRole("button", { name: /\bG4\b/ }).click();
  await expect(page.getByRole("region", { name: "Exciter / AVR" })).toContainText("150");

  // Save: the type edit goes to the library copy, the override to the instance file.
  await page.getByRole("button", { name: "Save" }).click();
  await expect(page.getByRole("button", { name: "0 changes" })).toBeVisible();
  await expect(page.getByRole("button", { name: /0 errors/ })).toBeVisible();
  await page.getByRole("region", { name: "Exciter / AVR" }).getByRole("button", { name: /sexs/ }).click();
  await expect(insp.locator(".field", { has: page.locator("#f-sexs_array-3-k") }).locator(".fbadge")).toHaveText("type");
  await expect(page.locator("#f-sexs_array-3-k")).toHaveValue("150");
  // only the type edit and G3's two values were saved: nothing else became an override
  const ws = new URL(page.url()).searchParams.get("ws") ?? "";
  const w = (await page.evaluate(async (id) => (await fetch(`/api/workspaces/${id}`)).json(), ws)) as {
    case: { instances: { overrides?: Record<string, number> }[] };
  };
  expect(w.case.instances.map((i) => i.overrides ?? {})).toEqual([{}, {}, { "machine.h": 6.175, "machine.xd": 1.9 }, { "machine.h": 6.175 }]);
  if (shots) await page.screenshot({ path: `${shots}/14-type-edit.png` });
});
