// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import { compareVerdict } from "./compare";

const r = (max_abs: number, rms: number) => ({ a: [0, 2, 1], max_abs, rms });

describe("comparison verdict", () => {
  it("steps by tolerance", () => {
    expect(compareVerdict(r(0.01, 0.005), 0.02).status).toBe("good");
    expect(compareVerdict(r(0.05, 0.01), 0.02).status).toBe("warning");
    expect(compareVerdict(r(0.1, 0.03), 0.02).status).toBe("serious");
    expect(compareVerdict(r(0.2, 0.05), 0.02).status).toBe("critical");
    expect(compareVerdict(r(0.2, 0.05), null).status).toBe("info");
    expect(compareVerdict(r(0.2, 0.05), 0).status).toBe("info");
  });
  it("relative error against A's range", () => {
    expect(compareVerdict(r(0.1, 0.05), null).relMax).toBeCloseTo(5);
    expect(compareVerdict({ a: [1, 1], max_abs: 0.1, rms: 0.1 }, null).relMax).toBeNull();
  });
});
