// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Operating point picker: fingerprint check, refusal, NOT COHERENT runs. */
import { expect, test, type Page } from "@playwright/test";

const shots = process.env.STABGUI_SCREENSHOTS;

/** Whether the engine gives the case's fingerprint (gtopt_stab --fingerprint). */
async function engineFingerprint(page: Page): Promise<boolean> {
  const ws = new URL(page.url()).searchParams.get("ws") ?? "";
  const r = (await page.evaluate(async (id) => (await fetch(`/api/workspaces/${id}/operating-points`)).json(), ws)) as { case_fingerprint: string | null };
  return r.case_fingerprint !== null;
}

test("kundur_k2a_lib: a mismatch is refused, or runs NOT COHERENT; a match runs", async ({ page }) => {
  await page.setViewportSize({ width: 1440, height: 1000 });
  await page.goto("/");
  await page.getByRole("button", { name: /^kundur_k2a_lib / }).click();
  await page.getByRole("tab", { name: "Run" }).click();
  await page.getByLabel("Horizon").fill("2");
  await expect(page.getByRole("group", { name: "Start from" })).toBeVisible();
  // the shipped points carry gtopt's fingerprints: verifiable only by an engine with --fingerprint
  const gtopt = await engineFingerprint(page);

  const picker = page.getByLabel("Operating point from gtopt");
  await expect(picker.locator("option")).toHaveCount(4);
  await picker.selectOption("example:s2-t1-b1");
  await expect(page.getByLabel("Fingerprint check")).toContainText(gtopt ? "network differs from the case" : "cannot verify the network here");
  const run = page.getByRole("button", { name: /^(Save and run|Run)$/ });
  await expect(run).toBeDisabled();
  await page.getByRole("group", { name: "Start from" }).scrollIntoViewIfNeeded();
  if (shots && gtopt) await page.screenshot({ path: `${shots}/15-oppoint-mismatch.png` });

  // run anyway: every verdict, plot and export of the run says NOT COHERENT
  await page.getByLabel("run anyway (the run records the mismatch)").check();
  await run.click();
  await expect(page.locator(".runhead .state")).toHaveText("finished", { timeout: 90_000 });
  await expect(page.locator(".runhead .nc-badge")).toHaveText("NOT COHERENT with case");
  const tiles = page.getByRole("region", { name: "Run verdicts" }).locator(".vtile");
  const n = await tiles.count();
  expect(n).toBeGreaterThan(0);
  await expect(tiles.locator(".nc-badge")).toHaveCount(n);
  await expect(page.locator(".health-list .nc-badge")).toBeVisible();
  await expect(page.getByRole("navigation", { name: "Navigator" }).locator(".nc-badge")).toHaveCount(2);
  if (shots && gtopt) await page.screenshot({ path: `${shots}/18-not-coherent-run.png` });
  await page.getByRole("tab", { name: "Plots" }).click();
  await page.getByRole("button", { name: "Rotor angles" }).click();
  await expect(page.locator(".charts-bar .nc-badge")).toBeVisible();
  await expect(page.locator(".chart-nc .nc-badge").first()).toBeVisible();
  await expect(page.getByRole("link", { name: "CSV (NOT COHERENT)" })).toBeVisible();
  if (shots && gtopt) await page.screenshot({ path: `${shots}/19-not-coherent-plot.png` });

  test.skip(!gtopt, "gtopt_stab has no --fingerprint yet");
  // the matching block-2 point (90 % load) runs coherent
  await page.getByRole("tab", { name: "Run" }).click();
  await picker.selectOption("example:s1-t1-b2");
  await expect(page.getByLabel("Fingerprint check")).toContainText("network matches the case");
  await run.click();
  await expect(page.getByLabel("Run notes")).toContainText("operating point example:s1-t1-b2", { timeout: 90_000 });
  await expect(page.locator(".runhead .state")).toHaveText("finished", { timeout: 90_000 });
  await expect(page.locator(".runhead .nc-badge")).toHaveCount(0);
  if (shots) await page.screenshot({ path: `${shots}/16-oppoint-run.png` });
});
