import { describe, expect, it } from "vitest";
import { createElement } from "react";
import { renderToStaticMarkup } from "react-dom/server";
import { RecordingPanel } from "../components/RecordingPanel";
import { classifyRecordingProvenance, createRecording,
  parseRecording, playbackReducer, initialPlayback, recordingFilename,
  recordingProvenanceChain, recordingProvenanceNote, validateRecording } from "./recording";
import { makeTestSnapshot } from "./testSnapshot";
import { defaultEnvironmentMaps } from "./environmentMap";
import { DDS_TOPICS, type DdsDiagnostics } from "./ddsDiagnostics";
import { predictTrajectory, DEFAULT_PREDICTION } from "./trajectoryPrediction";
import fixture from "../../../tests/fixtures/algorithm-controller.json";
import type { VisualizationSnapshot } from "../types";
function demoFrames() { return [0,100,350,1000].map((t,i) => makeTestSnapshot(i,100000+t)); }
function record() { return parseRecording(createRecording(nativeFrames(),123456)); }
function nativeFrames(): VisualizationSnapshot[] {
  return demoFrames().map(f => ({ ...f, data_mode: "LIVE", source: { kind: "SIMULATION", session_id: "one", state: "HEALTHY", stale_after_ms: 300, last_update_age_ms: 0 },
    simulation: { ...structuredClone(fixture), transport: "ZRDDS", domain_id: 84, run_id: "run-one" } } as VisualizationSnapshot));
}
function patrolFrames(): VisualizationSnapshot[] {
  return nativeFrames().map((frame, index) => {
    const timestamp = frame.timestamp_ms;
    const qos = { reliability: "BEST_EFFORT" as const, durability: "VOLATILE" as const,
      history: "KEEP_LAST" as const, history_depth: 1, deadline_ms: 300,
      liveliness: "AUTOMATIC" as const, lease_ms: 1500 };
    const dds: DdsDiagnostics = { available: true, domain_id: 93, observer_id: 9301,
      observed_at_ms: timestamp, observer_uptime_ms: 1000 + index * 100,
      topics: DDS_TOPICS.map(name => {
        const supported = name === "UAV_STATE" || name === "SYSTEM_STATUS";
        return { name, samples_total: index + 1, last_received_ms: timestamp,
          last_source_timestamp_ms: timestamp, last_receive_age_ms: 0,
          reader_qos: qos, writer_qos: { ...qos, lifespan_ms: 500 },
          qos_events_supported: supported, deadline_missed_total: supported ? 0 : null,
          liveliness_changes_total: supported ? 0 : null, liveliness_alive: supported ? true : null,
          alive_writers: supported ? 1 : null, not_alive_writers: supported ? 0 : null };
      }), events: [] };
    const uavs = frame.uavs.map((uav, slot) => ({ ...uav, uav_id: 7201 + slot,
      velocity_enu_mps: { east: 0.35, north: 0, up: 0 } }));
    const patrol = { ...frame, uavs, dds, environment_maps: defaultEnvironmentMaps(timestamp) };
    delete patrol.simulation;
    return patrol;
  });
}
describe("bounded recording contract", () => {
  it("round trips snapshots and preserves native provenance without rewriting it as live playback", () => {
    const frames = nativeFrames();
    const recording = parseRecording(createRecording(frames));
    expect(recording.source).toBe("SIMULATION"); expect(recording.frames).toEqual(frames);
    expect(recording.frames[0].simulation?.transport).toBe("ZRDDS");
  });
  it("preserves prediction settings for repeatable offline analysis", () => {
    const r=parseRecording(createRecording(nativeFrames(),123456,{horizonS:6,model:"maneuver"}));
    expect(r.prediction).toEqual({horizonS:6,model:"maneuver"});
    for (const prediction of [{horizonS:3,model:"smooth"},{horizonS:4,model:"toString"},{horizonS:"4",model:"smooth"}])
      expect(() => validateRecording({...r,prediction})).toThrow();
  });
  it("exports only the supplied visible prefix and declares buffer scope", () => {
    const frames = nativeFrames(); const r = parseRecording(createRecording(frames.slice(0,2)));
    expect(r.scope).toBe("VISIBLE_BUFFER"); expect(r.frames).toHaveLength(2); expect(frames).toHaveLength(4);
  });
  it("accepts same-session warm-up frames before metadata arrives", () => {
    const frames=nativeFrames(); delete frames[0].simulation;
    expect(parseRecording(createRecording(frames)).frames).toHaveLength(4);
  });
  it("accepts a real telemetry recording without inventing simulation metadata", () => {
    const frames = nativeFrames(); frames.forEach(f => { delete f.simulation; f.source!.kind = "REAL"; });
    const recording = parseRecording(createRecording(frames));
    expect(recording.source).toBe("REAL");
    expect(recording.provenance).toBe("REAL_TELEMETRY");
  });
  it("classifies a Domain 93 three-UAV surveyed-map record as DDS patrol", () => {
    const recording = parseRecording(createRecording(patrolFrames(), 123456));
    expect(recording.provenance).toBe("DDS_PATROL_SIMULATION");
    expect(recordingFilename(recording.provenance, 123456)).toBe("dds-patrol-simulation-recording-123456.json");
    expect(recordingProvenanceChain(recording.provenance)).toContain("Domain 93 三机巡检");
    expect(recordingProvenanceNote(recording.provenance)).toContain("不是实飞");
  });
  it("distinguishes algorithm and generic DDS records", () => {
    expect(classifyRecordingProvenance(nativeFrames())).toBe("DDS_ALGORITHM_SIMULATION");
    const generic = nativeFrames(); generic.forEach(frame => { delete frame.simulation; });
    expect(classifyRecordingProvenance(generic)).toBe("DDS_SIMULATION");
  });
  it("rejects the removed CSV and browser-demo recording sources", () => {
    const csv = demoFrames().map(frame => ({ ...frame, data_mode: "REPLAY" })) as unknown as VisualizationSnapshot[];
    expect(classifyRecordingProvenance(csv)).toBeUndefined();
    expect(() => createRecording(csv)).toThrow();
    expect(() => createRecording(demoFrames())).toThrow();
  });
  it("adds provenance to compatible DDS files and rejects a forged provenance field", () => {
    const current = record();
    const legacy: Partial<typeof current> = { ...current };
    delete legacy.provenance;
    expect(validateRecording(legacy).provenance).toBe("DDS_ALGORITHM_SIMULATION");
    expect(() => validateRecording({ ...current, provenance: "REAL_TELEMETRY" })).toThrow("来源类型");
  });
  it("rejects malformed, empty, oversized and unsupported files", () => {
    for (const v of [null, [], {}, { ...record(), format:"2" }, { ...record(), frames: [] }, { ...record(), frames:Array(901).fill(nativeFrames()[0]) }])
      expect(() => validateRecording(v)).toThrow();
    expect(() => parseRecording("not JSON")).toThrow();
    expect(() => parseRecording(' '.repeat(32*1024*1024+1))).toThrow("32 MiB");
  });
  it("rejects nonfinite telemetry and large per-frame collections", () => {
    const r = record(); r.frames[0].uavs[0].position_enu_m.east = Infinity;
    expect(() => validateRecording(r)).toThrow();
    const r2 = record(); r2.frames[0].uavs = Array(65).fill(r2.frames[0].uavs[0]);
    expect(() => validateRecording(r2)).toThrow();
  });
  it("rejects mixed sessions, runs, planners, timestamps and provenance", () => {
    for (const change of [(f: VisualizationSnapshot) => { f.source!.session_id = "two"; },
      (f: VisualizationSnapshot) => { f.simulation!.run_id = "two"; },
      (f: VisualizationSnapshot) => { f.simulation!.planner = "none"; },
      (f: VisualizationSnapshot) => { f.timestamp_ms = 99999; },
      (f: VisualizationSnapshot) => { f.source!.kind = "REAL"; }]) {
      const frames = nativeFrames(); change(frames[1]); expect(() => createRecording(frames)).toThrow();
    }
  });
  it("rejects a forged source declaration even if the telemetry shape is valid", () => {
    const r = record(); expect(() => validateRecording({ ...r, source:"REAL" })).toThrow();
  });
  it("historical analysis is independent of current browser time", () => {
    const f = nativeFrames()[0];
    const prediction = predictTrajectory(f,DEFAULT_PREDICTION,{historical:true,elapsedMs:999999,streamState:"FILE_REPLAY"});
    expect(prediction).toEqual(predictTrajectory(f,DEFAULT_PREDICTION,{historical:true,elapsedMs:0,streamState:"FILE_REPLAY"}));
  });
});
describe("recording source presentation", () => {
  function render(frames: VisualizationSnapshot[], provenance?: Parameters<typeof RecordingPanel>[0]["provenance"]) {
    return renderToStaticMarkup(createElement(RecordingPanel, { frames, fileReplay: true,
      provenance, speed: 1, prediction: DEFAULT_PREDICTION, onSpeed: () => undefined,
      onLoad: () => undefined }));
  }
  it("shows the exact DDS patrol source and its non-flight boundary", () => {
    const html = render(patrolFrames(), "DDS_PATROL_SIMULATION");
    expect(html).toContain("DDS 三机巡检仿真记录");
    expect(html).toContain("不是实飞");
  });
  it("offers a direct replay action for the current DDS history", () => {
    const html = renderToStaticMarkup(createElement(RecordingPanel, { frames: patrolFrames(), fileReplay: false,
      speed: 1, prediction: DEFAULT_PREDICTION, onSpeed: () => undefined, onLoad: () => undefined }));
    expect(html).toContain("回放本轮");
    expect(html).not.toContain("CSV");
  });
});
describe("offline time-based playback", () => {
  const load = () => playbackReducer(initialPlayback,{type:"load",recording:record()});
  it("loads paused at first frame", () => { const s=load(); expect(s.playing).toBe(false); expect(s.cursor).toBe(0); });
  it("can start a current DDS run replay immediately", () => {
    const s=playbackReducer(initialPlayback,{type:"load",recording:record(),autoplay:true});
    expect(s.playing).toBe(true); expect(s.cursor).toBe(0);
  });
  it("follows irregular recorded timestamps, not frame count", () => {
    let s=playbackReducer(load(),{type:"toggle"});
    s=playbackReducer(s,{type:"tick",elapsedMs:200}); expect(s.cursor).toBe(1);
    s=playbackReducer(s,{type:"tick",elapsedMs:149}); expect(s.cursor).toBe(1);
    s=playbackReducer(s,{type:"tick",elapsedMs:1}); expect(s.cursor).toBe(2);
  });
  it("seeks pause, resumes at that point, supports 2x and stops at the end", () => {
    let s=playbackReducer(load(),{type:"seek",cursor:2});
    expect(s.playing).toBe(false); s=playbackReducer(s,{type:"speed",speed:2}); s=playbackReducer(s,{type:"toggle"});
    s=playbackReducer(s,{type:"tick",elapsedMs:325}); expect(s.cursor).toBe(3); expect(s.playing).toBe(false);
    s=playbackReducer(s,{type:"toggle"}); expect(s.cursor).toBe(0); expect(s.positionMs).toBe(0);
  });
  it("does not advance while paused and ignores invalid timing or speed", () => {
    const s=load(); expect(playbackReducer(s,{type:"tick",elapsedMs:500})).toEqual(s);
    expect(playbackReducer(s,{type:"speed",speed:99})).toEqual(s);
    expect(playbackReducer(s,{type:"seek",cursor:NaN})).toEqual(s);
    expect(playbackReducer(s,{type:"tick",elapsedMs:Infinity})).toEqual(s);
  });
  it("clamps seek and releases all imported state on source change", () => {
    expect(playbackReducer(load(),{type:"seek",cursor:-3}).cursor).toBe(0);
    expect(playbackReducer(load(),{type:"seek",cursor:100}).cursor).toBe(3);
    expect(playbackReducer(load(),{type:"close"})).toEqual(initialPlayback);
  });
  it("single-frame recordings remain paused", () => {
    const r=record(); r.frames=r.frames.slice(0,1);
    const s=playbackReducer(initialPlayback,{type:"load",recording:r});
    expect(playbackReducer(s,{type:"toggle"}).playing).toBe(false);
  });
});
