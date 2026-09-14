import { afterEach, describe, expect, it, vi } from "vitest";
import fixture from "../../../tests/fixtures/algorithm-controller.json";
import { comparableResults, isSimulationMetadata, isSimulationStatus, requestSimulation, simulationApiUrl,
  simulationScenariosFor, type SimulationMetadata } from "./algorithmSimulation";
import { historyReducer, initialHistory, sourceStreamState } from "./sourceSession";
import { isVisualizationSnapshot } from "./snapshot";
import { makeTestSnapshot } from "./testSnapshot";
import type { VisualizationSnapshot } from "../types";
function metadata(): SimulationMetadata { return { ...structuredClone(fixture), transport: "ZRDDS", domain_id: 84, run_id: "test-run" } as SimulationMetadata; }
function frame(): VisualizationSnapshot { return { ...makeTestSnapshot(0, 100000), data_mode: "LIVE", simulation: metadata(), source: { kind: "SIMULATION", session_id: "one", state: "HEALTHY", stale_after_ms: 300, last_update_age_ms: 0 } }; }
const status = () => ({ protocol: "algorithm-simulation/1", transport: "ZRDDS", domain_id: 84, phase: "COMPLETED", current: metadata(), results: [metadata()], error: null });
afterEach(() => vi.unstubAllGlobals());
describe("native algorithm experiment contract", () => {
  it("keeps avoidance and formation scenario selectors disjoint", () => {
    expect(simulationScenariosFor("AVOIDANCE")).toEqual([
      "head-on", "crossing", "overtaking", "convergence",
    ]);
    expect(simulationScenariosFor("FORMATION")).toEqual([
      "formation-switch", "formation-recovery",
    ]);
    expect(simulationScenariosFor("AVOIDANCE").filter(
      scenario => simulationScenariosFor("FORMATION").includes(scenario),
    )).toEqual([]);
  });
  it("accepts C++ metadata only with native managed provenance", () => {
    expect(isSimulationMetadata(metadata())).toBe(true); expect(isSimulationStatus(status())).toBe(true);
    for (const patch of [{ transport: "MOCK" }, { domain_id: 80 }, { config_id: "tuned-for-orca" }, { planner: "toString" }, { run_id: "" }]) expect(isSimulationMetadata({ ...metadata(), ...patch })).toBe(false);
    const corrupt = metadata(); corrupt.metrics.minimum_separation_m = NaN; expect(isSimulationMetadata(corrupt)).toBe(false);
    corrupt.metrics.minimum_separation_m = null; corrupt.metrics.collision_pairs = 0.5; expect(isSimulationMetadata(corrupt)).toBe(false);
  });
  it("validates prediction-assistance provenance and bounded evidence", () => {
    const predictive = { ...metadata(), planner: "prediction-assisted-orca", prediction_assistance: {
      version: 1, source: "CPP_TRAJECTORY_WORLD_MODEL", baseline_planner: "ORCA",
      model_ready_plans: 40, evaluated_peer_tracks: 40, predicted_conflict_plans: 16,
      interventions: 8, first_intervention_ms: 300, maximum_lead_time_ms: 3750,
    } } as SimulationMetadata;
    expect(isSimulationMetadata(predictive)).toBe(true);
    expect(isSimulationMetadata({ ...metadata(), prediction_assistance: predictive.prediction_assistance })).toBe(false);
    expect(isSimulationMetadata({ ...predictive, prediction_assistance: { ...predictive.prediction_assistance!, source: "BROWSER" } })).toBe(false);
    expect(isSimulationMetadata({ ...predictive, prediction_assistance: { ...predictive.prediction_assistance!, interventions: 0 } })).toBe(false);
  });
  it("rejects experiment metadata masquerading as real telemetry or demo", () => {
    expect(isVisualizationSnapshot(frame())).toBe(true);
    const real = frame(); real.source!.kind = "REAL"; expect(isVisualizationSnapshot(real)).toBe(false);
    expect(isVisualizationSnapshot({ ...frame(), data_mode: "DEMO" })).toBe(false);
  });
  it("compares only versioned identical scenario configurations without mutating history", () => {
    const head = metadata(); const other = { ...metadata(), config_id: "pr3-v1:crossing:60000" };
    const results = [head, other]; expect(comparableResults(results, "head-on")).toEqual([head]); expect(results).toHaveLength(2);
  });
  it("keeps a full 60-second run, resets between runs, and preserves a paused copy", () => {
    let history = initialHistory;
    for (let i=0; i<650; ++i) history = historyReducer(history, { type: "receive", snapshot: { ...frame(), timestamp_ms: 100000+i*100 } });
    expect(history.live).toHaveLength(650);
    history = historyReducer(history, { type: "pause" });
    const next = frame(); next.source!.session_id = "two";
    history = historyReducer(history, { type: "receive", snapshot: next });
    expect(history.live).toHaveLength(1); expect(history.frozen).toHaveLength(650);
    history = historyReducer(history, { type: "resume" }); expect(history.frozen).toBeNull();
    const stopped = frame(); stopped.source!.state = "STOPPED"; expect(sourceStreamState(stopped)).toBe("SIMULATION_ENDED");
    stopped.source!.state = "FAILED"; expect(sourceStreamState(stopped)).toBe("SOURCE_FAILED");
  });
  it("derives only a loopback simulation endpoint and clears query credentials", () => {
    expect(simulationApiUrl("ws://127.0.0.1:8765/ws?x=1")).toBe("http://127.0.0.1:8765/api/v1/simulation");
    for (const url of ["ws://192.168.1.2/ws", "ws://localhost.evil.test/ws", "ws://user:secret@localhost/ws", "http://localhost/ws"]) expect(() => simulationApiUrl(url)).toThrow();
  });
  it("sends typed commands and rejects readonly or malformed services", async () => {
    const fetcher = vi.fn().mockResolvedValue({ ok: true, status: 200, json: async () => status() }); vi.stubGlobal("fetch", fetcher);
    const signal = new AbortController().signal;
    await requestSimulation("http://localhost/api/v1/simulation", signal, { action: "start", scenario: "head-on", planner: "none" });
    expect(fetcher).toHaveBeenCalledWith(expect.any(String), expect.objectContaining({ signal, method: "POST", body: '{"action":"start","scenario":"head-on","planner":"none"}' }));
    fetcher.mockResolvedValue({ ok: false, status: 404 }); await expect(requestSimulation("url", signal)).rejects.toThrow("不提供算法控制");
    fetcher.mockResolvedValue({ ok: true, status: 200, json: async () => ({ transport: "MOCK" }) }); await expect(requestSimulation("url", signal)).rejects.toThrow("ZRDDS");
  });
});
