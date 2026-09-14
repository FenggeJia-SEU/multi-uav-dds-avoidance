import { createElement } from "react";
import { renderToStaticMarkup } from "react-dom/server";
import { describe, expect, it } from "vitest";
import { DdsPanel } from "../components/DdsPanel";
import { DDS_TOPICS, isDdsDiagnostics, observationState, sampleFreshness, topicSampleRate, type DdsDiagnostics } from "./ddsDiagnostics";
import { emptySnapshot, historyReducer, initialHistory } from "./sourceSession";
import { parseSnapshot } from "./snapshot";
import type { VisualizationSnapshot } from "../types";

function frame(uptime = 2000, total = 20, session = "observer-session"): VisualizationSnapshot {
  const qos = { reliability: "BEST_EFFORT" as const, durability: "VOLATILE" as const,
    history: "KEEP_LAST" as const, history_depth: 1, deadline_ms: 300,
    liveliness: "AUTOMATIC" as const, lease_ms: 1500 };
  const dds: DdsDiagnostics = { available: true, domain_id: 81, observer_id: 9001,
    observed_at_ms: 100000 + uptime, observer_uptime_ms: uptime,
    topics: DDS_TOPICS.map(name => {
      const supported = name === "UAV_STATE" || name === "SYSTEM_STATUS";
      return { name, samples_total: total, last_received_ms: total ? 100000 + uptime : null,
        last_source_timestamp_ms: total ? 100000 + uptime : null, last_receive_age_ms: total ? 0 : null,
        reader_qos: { ...qos, deadline_ms: name === "MISSION_COMMAND" ? null : 300 },
        writer_qos: { ...qos, lifespan_ms: 500 }, qos_events_supported: supported,
        deadline_missed_total: supported ? 0 : null, liveliness_changes_total: supported ? 0 : null,
        liveliness_alive: null, alive_writers: null, not_alive_writers: null };
    }), events: [] };
  return { ...emptySnapshot("SIMULATION"), timestamp_ms: 100000 + uptime, dds,
    source: { kind: "SIMULATION", session_id: session, state: "HEALTHY", generation: uptime,
      last_update_age_ms: 0, stale_after_ms: 3000 } };
}
function render(snapshot: VisualizationSnapshot, streamState: "CONNECTED" | "DISCONNECTED" = "CONNECTED") {
  return renderToStaticMarkup(createElement(DdsPanel, { snapshot, frames: [snapshot], streamState, paused: false, receivedAgeMs: 0 }));
}

describe("DDS diagnostics contract", () => {
  it("accepts all eight real topic projections and legacy diagnostics", () => {
    expect(isDdsDiagnostics(frame().dds)).toBe(true);
    const legacy = frame(); legacy.dds!.topics.pop();
    expect(parseSnapshot(JSON.stringify(legacy))).not.toBeNull();
    expect(render(frame())).toContain("编队指令");
    expect(render(frame())).toContain("环境地图");
    expect(render(frame())).toContain("目标识别");
    expect(parseSnapshot(JSON.stringify(frame()))).not.toBeNull();
    expect(parseSnapshot(JSON.stringify(emptySnapshot("REAL")))).not.toBeNull();
  });
  it("rejects missing/duplicate topics and unsupported fabricated QoS event counters", () => {
    const missing = frame(); missing.dds!.topics.splice(0, 1);
    expect(parseSnapshot(JSON.stringify(missing))).toBeNull();
    const duplicate = frame(); duplicate.dds!.topics[1] = duplicate.dds!.topics[0];
    expect(isDdsDiagnostics(duplicate.dds)).toBe(false);
    const fabricated = frame(); fabricated.dds!.topics[3].deadline_missed_total = 0;
    expect(isDdsDiagnostics(fabricated.dds)).toBe(false);
  });
  it("rejects malformed QoS, clock, domain and first-sample metadata", () => {
    for (const patch of [{ domain_id: 231 }, { observer_uptime_ms: -1 }, { observer_id: 0 }]) {
      expect(isDdsDiagnostics({ ...frame().dds, ...patch })).toBe(false);
    }
    const invalid = frame(); invalid.dds!.topics[0].reader_qos!.deadline_ms = -1;
    expect(isDdsDiagnostics(invalid.dds)).toBe(false);
    const unseen = frame(0, 0); unseen.dds!.topics[0].last_receive_age_ms = 0;
    expect(isDdsDiagnostics(unseen.dds)).toBe(false);
  });
  it("bounds and validates ordered callback events", () => {
    const snapshot = frame();
    snapshot.dds!.events = [{ id: 1, topic: "UAV_STATE", kind: "DEADLINE_MISSED", observed_at_ms: 100001, count: 2, alive: null }];
    expect(isDdsDiagnostics(snapshot.dds)).toBe(true);
    snapshot.dds!.events.push({ ...snapshot.dds!.events[0] });
    expect(isDdsDiagnostics(snapshot.dds)).toBe(false);
    snapshot.dds!.events = Array.from({ length: 65 }, (_, i) => ({ ...snapshot.dds!.events[0], id: i + 1 }));
    expect(isDdsDiagnostics(snapshot.dds)).toBe(false);
  });
});

describe("measured receive rate and freshness", () => {
  it("uses sample deltas and monotonic uptime, not gateway frames or wall clock", () => {
    const first = frame(1000, 10), last = frame(3000, 30);
    first.timestamp_ms = 500000; last.timestamp_ms = 1;
    expect(topicSampleRate(last, [first, last], "UAV_STATE")).toBe(10);
    expect(topicSampleRate(last, [first, last, last, last], "UAV_STATE")).toBe(10);
    expect(topicSampleRate(last, [last, last], "UAV_STATE")).toBeNull();
  });
  it("reports zero for measured silence and unknown for short or interrupted windows", () => {
    expect(topicSampleRate(frame(3000, 10), [frame(1000, 10), frame(3000, 10)], "UAV_STATE")).toBe(0);
    expect(topicSampleRate(frame(300, 2), [frame(100, 1)], "UAV_STATE")).toBeNull();
    expect(topicSampleRate(frame(10000, 50), [frame(1000, 10)], "UAV_STATE")).toBeNull();
  });
  it("does not compare counters across session/domain/observer restart or counter reset", () => {
    const old = frame(1000, 10), next = frame(3000, 30, "new");
    expect(topicSampleRate(next, [old], "UAV_STATE")).toBeNull();
    next.source!.session_id = old.source!.session_id;
    next.dds!.domain_id = 82;
    expect(topicSampleRate(next, [old], "UAV_STATE")).toBeNull();
    next.dds!.domain_id = 81; next.dds!.observer_id = 9002;
    expect(topicSampleRate(next, [old], "UAV_STATE")).toBeNull();
    expect(topicSampleRate(frame(2000, 1), [old], "UAV_STATE")).toBeNull();
    expect(topicSampleRate(frame(500, 20), [old], "UAV_STATE")).toBeNull();
  });
  it("never infers a fault from a never-seen or infinite-deadline topic", () => {
    expect(sampleFreshness(frame(0, 0).dds!.topics[0], 10000)).toBe("UNSEEN");
    expect(sampleFreshness(frame().dds!.topics[0], 301)).toBe("LATE");
    expect(sampleFreshness(frame().dds!.topics[3], 60000)).toBe("EVENT");
  });
  it("keeps stale feed metadata stale despite WebSocket heartbeats", () => {
    const snapshot = frame(); snapshot.source!.state = "STALE";
    expect(observationState(snapshot, "CONNECTED", false, 0)).toBe("STALE");
    snapshot.source!.state = "HEALTHY";
    expect(observationState(snapshot, "DISCONNECTED", false, 0)).toBe("STALE");
    expect(observationState(snapshot, "CONNECTED", false, 3001)).toBe("STALE");
  });
  it("historical observations survive today's disconnection without taking future data", () => {
    const snapshot = frame(1000, 10);
    let history = historyReducer(initialHistory, { type: "receive", snapshot });
    history = historyReducer(history, { type: "pause" });
    history = historyReducer(history, { type: "receive", snapshot: frame(2000, 20) });
    const frozen = history.frozen![0];
    expect(frozen.dds!.topics[0].samples_total).toBe(10);
    expect(observationState(frozen, "DISCONNECTED", true, 10000)).toBe("HISTORY");
    expect(topicSampleRate(frozen, history.frozen!, "UAV_STATE")).toBeNull();
  });
});

describe("DDS view evidence labels", () => {
  it("shows topic responsibilities without inventing live data for the local demo", () => {
    const html = render({ ...frame(), data_mode: "DEMO" });
    expect(html).toContain("旧版合成记录未连接 DDS");
    expect(html).toContain("MISSION_COMMAND");
    expect(html).not.toContain("Domain 81");
    expect(html).not.toContain("10.0 Hz");
  });
  it("renders measured provenance and distinguishes Reader/Writer policies", () => {
    const html = render(frame());
    expect(html).toContain("Domain 81");
    expect(html).toContain("Observer 9001");
    expect(html).toContain("不适用");
    expect(html).toContain("尚无回调");
    expect(html).toContain("未采集");
  });
  it("shows lost-data uncertainty even when the cached callback said alive", () => {
    const snapshot = frame(); snapshot.dds!.topics[0].liveliness_alive = true;
    const html = render(snapshot, "DISCONNECTED");
    expect(html).toContain("观测已过期");
    expect(html).toContain("未知（观测过期）");
    expect(html).not.toContain("存活 / 恢复</td>");
  });
});
