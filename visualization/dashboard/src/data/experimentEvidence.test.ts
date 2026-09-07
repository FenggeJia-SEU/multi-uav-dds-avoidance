import { describe, expect, it } from "vitest";
import fixture from "../../../tests/fixtures/algorithm-controller.json";
import { isSimulationMetadata, simulationConfigId, comparableResults, type SimulationMetadata, type SimFault } from "./algorithmSimulation";
import { experimentCsv, faultComparison, faultStage } from "./experimentEvidence";
function result(fault: SimFault = "none"): SimulationMetadata {
  const r = { ...structuredClone(fixture), transport:"ZRDDS", domain_id:84, run_id:fault } as SimulationMetadata;
  r.config_id=simulationConfigId("head-on",fault);
  if (fault!=="none") r.fault={version:1,profile:fault,target_uav_id:64002,start_ms:4000,end_ms:7000,scope:"PRE_DDS_STATE_WRITER"};
  return r;
}
describe("fault evidence and comparison", () => {
  it("accepts all fixed C++ fault contracts and retains normal configuration IDs", () => {
    for (const fault of ["none","state-loss","state-delay","state-outage"] as SimFault[]) expect(isSimulationMetadata(result(fault))).toBe(true);
    expect(simulationConfigId("head-on")).toBe("pr3-v1:head-on:60000");
  });
  it("rejects invented scope, time, target, profile and configuration", () => {
    for (const patch of [{scope:"NETWORK_LOSS"},{start_ms:0},{end_ms:9000},{target_uav_id:1},{version:true},{profile:"toString"}]) {
      const r=result("state-outage"); Object.assign(r.fault!,patch); expect(isSimulationMetadata(r)).toBe(false);
    }
    const r=result("state-outage"); r.config_id=simulationConfigId("head-on"); expect(isSimulationMetadata(r)).toBe(false);
  });
  it("algorithm comparisons filter out different fault conditions", () => {
    const rows=[result(),result("state-outage")];
    expect(comparableResults(rows,"head-on")).toEqual([rows[0]]);
    expect(comparableResults(rows,"head-on","state-outage")).toEqual([rows[1]]);
  });
  it("fault comparisons fix the planner and retain each original result", () => {
    const rows=[result(),result("state-outage"),{...result(),planner:"none" as const}];
    expect(faultComparison(rows,"head-on","orca")).toEqual([rows[1],rows[0]]); expect(rows).toHaveLength(3);
  });
  it("uses half-open injection window and distinguishes stopped plans", () => {
    const r=result("state-outage"); r.phase="RUNNING";
    for (const [ms,label] of [[3999,"尚未到"],[4000,"处于"],[6999,"处于"],[7000,"已离开"]] as const) {
      r.metrics.elapsed_ms=ms; expect(faultStage(r)).toContain(label);
    }
    r.phase="STOPPED"; expect(faultStage(r)).toContain("已结束");
  });
  it("CSV is Unicode, escaped and includes configuration and missing-state counts", () => {
    const r=result("state-delay"); r.run_id='=cmd,"quoted"';
    const csv=experimentCsv([r]); expect(csv.startsWith("\uFEFF")).toBe(true);
    expect(csv).toContain('"\'=cmd,""quoted"""'); expect(csv).toContain(r.config_id); expect(csv).toContain("状态不齐周期");
  });
  it("does not export invalid results as evidence", () => {
    const r=result(); r.metrics.elapsed_ms=NaN; expect(() => experimentCsv([r])).toThrow();
  });
});
