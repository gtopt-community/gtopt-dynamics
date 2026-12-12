// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Headless end-to-end test of the built GUI against the real backend and
 * engine.  The backend serves gui/web/dist; build it first
 * (`npm run build` in gui/web).  Workspaces go to a fresh temp dir.
 */
import { mkdtempSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";

import { defineConfig, devices } from "@playwright/test";

const port = Number(process.env.STABGUI_E2E_PORT ?? 8799);
const workdir = process.env.STABGUI_WORKDIR ?? mkdtempSync(join(process.env.TMPDIR ?? tmpdir(), "stabgui-e2e-"));
// Workers inherit it: specs write synthetic cases below the workdir (an allowed root).
process.env.STABGUI_WORKDIR = workdir;

export default defineConfig({
  testDir: ".",
  testMatch: /.*\.spec\.ts/,
  // A run has no timeout in the GUI; the test still bounds itself.
  timeout: 180_000,
  fullyParallel: false,
  workers: 1,
  reporter: [["list"]],
  outputDir: "test-results",
  use: {
    baseURL: `http://127.0.0.1:${port}`,
    viewport: { width: 1440, height: 900 },
    trace: "retain-on-failure",
  },
  projects: [{ name: "chromium", use: { ...devices["Desktop Chrome"], viewport: { width: 1440, height: 900 } } }],
  webServer: {
    command: `sh -c 'ulimit -c unlimited; cd ../../server && exec .venv/bin/python -m stabgui --port ${port}'`,
    url: `http://127.0.0.1:${port}/api/health`,
    env: { STABGUI_WORKDIR: workdir, GTOPT_GUI_AUTH: "off" },
    reuseExistingServer: false,
    timeout: 60_000,
  },
});
