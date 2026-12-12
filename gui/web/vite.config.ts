// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import react from "@vitejs/plugin-react";
import { defineConfig } from "vitest/config";

const backend = process.env.STABGUI_BACKEND ?? "http://127.0.0.1:8765";

export default defineConfig({
  plugins: [react()],
  server: {
    host: "127.0.0.1",
    proxy: { "/api": { target: backend, changeOrigin: false } },
  },
  build: { outDir: "dist", sourcemap: true, chunkSizeWarningLimit: 1500 },
  test: {
    environment: "jsdom",
    include: ["src/**/*.test.{ts,tsx}"],
  },
});
