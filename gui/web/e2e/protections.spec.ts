// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Protections: the EDAC stage table, overrides of a library record, results. */
import { expect, test } from "@playwright/test";

const shots = process.env.STABGUI_SCREENSHOTS;

test("kundur_edac: EDAC stages, an override, the protection results", async ({ page }) => {
  await page.setViewportSize({ width: 1440, height: 1000 });
  await page.goto("/");
  // the case list has loaded once kundur_k2a's card is there
  await expect(page.getByRole("button", { name: /^kundur_k2a / })).toBeVisible();
  const card = page.getByRole("button", { name: /^kundur_edac / });
  test.skip((await card.count()) === 0, "cases/kundur_edac is not in this tree (engine branch)");
  await card.click();
  await page.getByRole("tab", { name: "Protections" }).click();
  const table = page.getByRole("table", { name: "EDAC stages by demand" });
  await expect(table.locator("tbody tr")).toHaveCount(4);
  await expect(table.locator("th.shed-demand")).toHaveCount(2);
  await expect(table.locator("tbody tr").first()).toContainText("f < 49.3 Hz");

  // a library record: its settings are overridden in the instance file
  await table.locator("tbody tr").first().locator("td.cell.shed button").first().click();
  const inspector = page.getByRole("complementary", { name: "Inspector" });
  await expect(inspector.getByRole("heading", { name: "EDAC_L1_s1" })).toBeVisible();
  await expect(inspector).toContainText("saved as overrides");
  const fhz = inspector.locator(".field:has(#f-edac_array-0-f_hz)");
  await expect(fhz.locator(".fbadge")).toHaveText("library");
  await fhz.locator("input").fill("49.35");
  await expect(fhz.locator(".fbadge")).toHaveText("override");
  await expect(inspector.locator("#f-edac_array-0-name")).toBeDisabled();
  if (shots) await page.screenshot({ path: `${shots}/20-protections-edac.png` });

  // run: the protection outputs of the engine
  await page.getByRole("tab", { name: "Run" }).click();
  await page.getByLabel("Horizon").fill("10");
  await page.getByRole("button", { name: "Save and run" }).click();
  await expect(page.locator(".runhead .state")).toHaveText("finished", { timeout: 120_000 });
  const ws = new URL(page.url()).searchParams.get("ws") ?? "";
  const runs = (await page.evaluate(async (id) => (await fetch(`/api/workspaces/${id}/runs`)).json(), ws)) as { id: string }[];
  const status = await page.evaluate(
    async ([id, run]) => (await fetch(`/api/workspaces/${id}/runs/${run}/protection`)).status,
    [ws, runs[0]?.id ?? ""],
  );
  test.skip(status === 404, "gtopt_stab has no --protection-out yet");
  const res = page.getByRole("region", { name: "Protection results" });
  await expect(res.locator(".vtile")).toHaveCount(4);
  await expect(res.getByText("Frequency nadir")).toBeVisible();
  await expect(res.getByRole("img", { name: "event timeline" })).toBeVisible();
  await expect(res.locator(".shed-bars li").first()).toContainText("MW");
  await res.locator(".vtile button").first().click();
  if (shots) await page.screenshot({ path: `${shots}/21-protection-results.png` });
});

test("ieee39_ufls: the UFLS stages on the 19 loads", async ({ page }) => {
  await page.setViewportSize({ width: 1440, height: 1000 });
  await page.goto("/");
  // the case list has loaded once kundur_k2a's card is there
  await expect(page.getByRole("button", { name: /^kundur_k2a / })).toBeVisible();
  const card = page.getByRole("button", { name: /^ieee39_ufls / });
  test.skip((await card.count()) === 0, "cases/ieee39_ufls is not in this tree (engine branch)");
  await card.click();
  await page.getByRole("tab", { name: "Protections" }).click();
  const table = page.getByRole("table", { name: "EDAC stages by demand" });
  await expect(table.locator("tbody tr")).toHaveCount(5);
  await expect(table.locator("th.shed-demand")).toHaveCount(19);
  await expect(table.locator("tbody tr").first()).toContainText("f < 59.5 Hz");
  if (shots) await page.screenshot({ path: `${shots}/22-protections-ieee39.png` });
});
