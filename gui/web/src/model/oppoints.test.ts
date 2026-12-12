// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
import { describe, expect, it } from "vitest";

import type { OpPointInfo, OpPointList, RunOptions } from "../api";
import { pointBlocks, pointLabel, shortFingerprint } from "./oppoints";

const point = (over: Partial<OpPointInfo>): OpPointInfo => ({
  id: "f:s1-t1-b1",
  source: "f.json",
  scenario: 1,
  stage: 1,
  block: 1,
  fingerprint: "stabgui-net-v0:sha256:0123456789abcdef",
  case_fingerprint: "gtopt-network-v1:sha256:0123456789abcdef",
  match: "match",
  generators: 4,
  demands: 2,
  out_of_service: 0,
  ...over,
});
const opts: RunOptions = { solver: "bdf", t_end: 10, lu: "builtin" };

describe("operating points", () => {
  it("labels by scenario, stage and block", () => {
    expect(pointLabel(point({}))).toBe("scenario 1 · stage 1 · block 1");
    expect(pointLabel(point({ scenario: null, stage: null, block: null }))).toBe("f:s1-t1-b1");
  });
  it("shortens fingerprints after the last colon", () => {
    expect(shortFingerprint("stabgui-net-v0:sha256:0123456789abcdef")).toBe("stabgui-net-v0:sha256:0123456789ab…");
    expect(shortFingerprint("")).toBe("none");
  });
  it("blocks a run on a mismatching point unless allowed", () => {
    const list: OpPointList = { case_fingerprint: "x", algorithm: "a", points: [point({}), point({ id: "bad", match: "mismatch" })] };
    expect(pointBlocks(list, opts)).toBe(false);
    expect(pointBlocks(list, { ...opts, operating_point: "f:s1-t1-b1" })).toBe(false);
    expect(pointBlocks(list, { ...opts, operating_point: "bad" })).toBe(true);
    expect(pointBlocks(list, { ...opts, operating_point: "bad", allow_network_mismatch: true })).toBe(false);
    expect(pointBlocks(null, { ...opts, operating_point: "bad" })).toBe(false);
  });
});
