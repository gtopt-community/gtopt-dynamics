// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** Coherence panel: V1-V7 from gtopt's coherence report, nothing else. */
import { expect, test } from "@playwright/test";

const shots = process.env.STABGUI_SCREENSHOTS;

test("kundur_k2a_lib: the coherence rows come from gtopt's report", async ({ page }) => {
  await page.setViewportSize({ width: 1440, height: 1000 });
  await page.goto("/");
  await page.getByRole("button", { name: /^kundur_k2a_lib / }).click();
  await page.getByRole("tab", { name: "Coherence" }).click();
  const panel = page.getByRole("region", { name: "Coherence with gtopt" });
  await expect(panel.locator("tbody tr")).toHaveCount(7);
  await expect(panel.locator('[data-check="V3"]')).toContainText("gtopt's coherence report (import gtopt's output directory)");

  // gtopt's report (validation framework JSON), imported like its points
  const ws = new URL(page.url()).searchParams.get("ws") ?? "";
  const report = {
    ok: false,
    num_errors: 1,
    num_warnings: 1,
    diagnostics: [
      { severity: "error", family: "coherence", rule: "V1.zero_impedance", element_class: "Line", uid: "4", name: "", field: "x", value: "0", message: "x is zero" },
      { severity: "warning", family: "coherence", rule: "V2.dc_link", element_class: "", uid: "", name: "", field: "", value: "", message: "DC link as injections" },
    ],
  };
  const status = await page.evaluate(
    async ([id, body]) => {
      const form = new FormData();
      form.append("file", new Blob([body], { type: "application/json" }), "coherence_out.json");
      return (await fetch(`/api/workspaces/${id}/operating-points/upload`, { method: "POST", body: form, headers: { "X-GTOpt-GUI": "1" } })).status;
    },
    [ws, JSON.stringify(report)] as const,
  );
  expect(status).toBe(200);
  await page.getByRole("tab", { name: "Run" }).click();
  await page.getByRole("tab", { name: "Coherence" }).click();
  await expect(panel.locator('[data-check="V1"] .status-chip')).toHaveText("Critical");
  await expect(panel.locator('[data-check="V2"] .status-chip')).toHaveText("Warning");
  await expect(panel.locator('[data-check="V3"] .status-chip')).toHaveText("Good");
  if (shots) await page.screenshot({ path: `${shots}/17-coherence.png` });
});
