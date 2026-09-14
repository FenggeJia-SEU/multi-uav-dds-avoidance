import { describe, expect, it } from "vitest";
import fixture from "../../../tests/fixtures/formation-controller.json";
import { formationHistory, formationView, isFormationMetadata } from "./formation";
import { comparableResults, isSimulationMetadata, type SimulationMetadata } from "./algorithmSimulation";
import { isVisualizationSnapshot } from "./snapshot";
import { makeTestSnapshot } from "./testSnapshot";
import type { VisualizationSnapshot } from "../types";

function metadata(): SimulationMetadata {
  return { ...structuredClone(fixture), transport: "ZRDDS", domain_id: 84, run_id: "formation-run", phase: "RUNNING" } as SimulationMetadata;
}
function frame(t = fixture.timestamp_ms): VisualizationSnapshot {
  const sim = metadata(); sim.timestamp_ms = t;
  const value = makeTestSnapshot(0, t), template = value.uavs[0];
  return { ...value, timestamp_ms: t, data_mode: "LIVE", simulation: sim,
    source: { kind: "SIMULATION", session_id: "session", state: "HEALTHY", stale_after_ms: 300, last_update_age_ms: 0 },
    uavs: sim.vehicles.map(v => ({ ...structuredClone(template), uav_id: v.uav_id, status: "ONLINE", state_timestamp_ms: t-100, state_age_ms: 100,
      position_enu_m: v.goal_enu_m, velocity_enu_mps: { east: 0, north: 0, up: 0 } })), alerts: [], system_status: [] };
}
describe("native formation metadata and observation", () => {
  it("accepts the C++ fixture with three members and a fourth crossing UAV", () => {
    expect(isFormationMetadata(fixture.formation)).toBe(true);
    expect(isSimulationMetadata(metadata())).toBe(true);
    expect(isVisualizationSnapshot(frame())).toBe(true);
    expect(metadata().vehicles).toHaveLength(4);
    expect(metadata().formation?.slots).toHaveLength(3);
  });
  it("rejects nonfinite errors, forged members, malformed flags and unsupported versions", () => {
    for (const patch of [{ rms_error_m: NaN }, { max_error_m: Infinity }, { script_time_ms: 35001 }, { version: 1 },
      { control_source: "VIRTUAL_REFERENCE" }, { leader_uav_id: 64002 }, { available: 1 }, { shape: "toString" },
      { sample_count: 1 }, { recovery_count: 0.5 }, { slots: [] }]) {
      expect(isFormationMetadata({ ...fixture.formation, ...patch })).toBe(false);
    }
    const f = structuredClone(fixture.formation); f.slots[1].uav_id = 64004;
    expect(isFormationMetadata(f)).toBe(false);
    for (const patch of [{ role: "LEADER" }, { fusion_state: "SWITCHING" },
      { command_available: 1 }, { avoidance_intervention: "false" }]) {
      const invalid = structuredClone(fixture.formation); Object.assign(invalid.slots[1], patch);
      expect(isFormationMetadata(invalid)).toBe(false);
    }
  });
  it("requires null instantaneous errors while the controller is waiting for data", () => {
    const f = { ...structuredClone(fixture.formation), available: false, rms_error_m: null, max_error_m: null,
      slots: fixture.formation.slots.map(s => ({ ...s, error_m: null as number | null })) };
    expect(isFormationMetadata(f)).toBe(true);
    f.slots[0].error_m = 0; expect(isFormationMetadata(f)).toBe(false);
  });
  it("rejects wrong configuration, missing members and formation disguised as real telemetry", () => {
    expect(isSimulationMetadata({ ...metadata(), config_id: "pr5-v1:formation-recovery:60000" })).toBe(false);
    const m = metadata(); m.vehicles.pop(); expect(isSimulationMetadata(m)).toBe(false);
    const real = frame(); real.source!.kind = "REAL";
    expect(isVisualizationSnapshot(real)).toBe(false); expect(formationView(real,"CONNECTED",false,0)).toBeNull();
    expect(isSimulationMetadata({ ...metadata(), formation: undefined })).toBe(false);
  });
  it("compares only the same formation script and version", () => {
    const current = metadata(); const other = { ...metadata(), config_id: "formation-fusion-v2:formation-switch:60000" };
    expect(comparableResults([other,current],"formation-recovery")).toEqual([current]);
  });
  it("shows healthy data and withholds errors after the 300 ms state-age boundary", () => {
    expect(formationView(frame(),"CONNECTED",false,200)?.usable).toBe(true);
    expect(formationView(frame(),"CONNECTED",false,201)?.usable).toBe(false);
    expect(formationView(frame(),"DISCONNECTED",false,0)?.usable).toBe(false);
  });
  it("withholds formation geometry when a member or the crossing UAV is missing", () => {
    for (const id of [64002,64004]) {
      const f = frame(); f.uavs = f.uavs.filter(u => u.uav_id !== id);
      expect(formationView(f,"CONNECTED",false,0)?.usable).toBe(false);
    }
  });
  it("does not combine new DDS positions with old or future controller metadata", () => {
    for (const delta of [-501,501]) {
      const f = frame(); f.simulation!.timestamp_ms += delta;
      expect(formationView(f,"CONNECTED",false,0)?.usable).toBe(false);
    }
  });
  it("paused analysis uses the frame state and ignores later connection loss", () => {
    const view = formationView(frame(),"DISCONNECTED",true,10000);
    expect(view?.usable).toBe(true); expect(view?.historical).toBe(true);
    const invalid = frame(); invalid.uavs[0].status = "STALE";
    expect(formationView(invalid,"CONNECTED",true,0)?.usable).toBe(false);
  });
  it("ended experiments are explicitly historical rather than currently stable", () => {
    const f = frame(); f.simulation!.phase = "COMPLETED"; f.source!.state = "STOPPED";
    const view = formationView(f,"SIMULATION_ENDED",false,10000);
    expect(view?.historical).toBe(true); expect(view?.usable).toBe(true);
    expect(view?.reason).toContain("最后统计");
  });
  it("deduplicates controller samples and breaks curves during missing data", () => {
    const a = frame(), b = frame(a.timestamp_ms+100), c = frame(a.timestamp_ms+200), d = frame(a.timestamp_ms+300);
    c.uavs.pop();
    d.simulation!.formation!.sample_count += 3; d.simulation!.metrics.elapsed_ms += 300;
    const history = formationHistory([a,b,c,d]);
    expect(history).toHaveLength(3); expect(history[1].rms).toBeNull(); expect(history[2].rms).not.toBeNull();
  });
  it("keeps the visible prefix and resets between runs, sessions and clock rollback", () => {
    const a = frame(), b = frame(a.timestamp_ms+100);
    b.simulation!.formation!.sample_count += 3;
    expect(formationHistory([a])).toHaveLength(1);
    expect(formationHistory([a,b])).toHaveLength(2);
    b.simulation!.run_id = "new"; expect(formationHistory([a,b])).toHaveLength(1);
    b.simulation!.run_id = a.simulation!.run_id; b.source!.session_id = "new";
    expect(formationHistory([a,b])).toHaveLength(1);
    b.source!.session_id = a.source!.session_id; b.timestamp_ms = a.timestamp_ms-1;
    expect(formationHistory([a,b])).toHaveLength(1);
  });
});
