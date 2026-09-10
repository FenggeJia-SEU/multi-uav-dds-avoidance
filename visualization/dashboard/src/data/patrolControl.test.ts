import { describe, expect, it } from "vitest";
import { isPatrolStatus, patrolApiUrl } from "./patrolControl";

const status = () => ({ protocol: "sand-table-patrol/1", transport: "ZRDDS", domain_id: 93,
  phase: "RUNNING", run_id: "run", started_at_ms: 1000, motion_start_at_ms: 9000,
  fleet_size: 3, map_ready: true, online_uav_ids: [7201, 7202, 7203], error: null });

describe("managed patrol control contract", () => {
  it("accepts the bounded local status and derives its HTTP endpoint", () => {
    expect(isPatrolStatus(status())).toBe(true);
    expect(patrolApiUrl("ws://127.0.0.1:8766/ws")).toBe("http://127.0.0.1:8766/api/v1/patrol");
  });
  it("rejects malformed status and non-loopback control", () => {
    expect(isPatrolStatus({ ...status(), fleet_size: 2 })).toBe(false);
    expect(isPatrolStatus({ ...status(), motion_start_at_ms: Number.NaN })).toBe(false);
    expect(isPatrolStatus({ ...status(), online_uav_ids: [7201, 7201] })).toBe(false);
    expect(() => patrolApiUrl("ws://192.0.2.1:8766/ws")).toThrow();
  });
});
