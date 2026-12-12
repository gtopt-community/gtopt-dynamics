// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import { formatVerdictValue, worstStatus } from "./status";

describe("verdict status", () => {
  it("worst status wins, info only when nothing is judged", () => {
    expect(worstStatus(["good", "warning", "info"])).toBe("warning");
    expect(worstStatus(["good", "critical", "serious"])).toBe("critical");
    expect(worstStatus(["info"])).toBe("info");
    expect(worstStatus([])).toBe("info");
  });

  it("formats values", () => {
    expect(formatVerdictValue(87.654, "deg")).toBe("87.7 deg");
    expect(formatVerdictValue(4.2, "%")).toBe("4.2%");
    expect(formatVerdictValue(2.1e-14, "p.u.")).toBe("2.1e−14 p.u.");
    expect(formatVerdictValue(-0.0123)).toBe("−0.0123");
    expect(formatVerdictValue(null, "deg")).toBe("—");
    expect(formatVerdictValue(Number.NaN)).toBe("—");
  });
});
