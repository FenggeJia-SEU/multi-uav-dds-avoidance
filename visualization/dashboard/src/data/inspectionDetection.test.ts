import { describe, expect, it } from "vitest";
import { fireDetection, inspectionClasses, inspectionClassesForSource,
  inspectionClassLabel } from "./inspectionDetection";
import type { PerceptionObstacleSnapshot } from "../types";

const detection = (class_id: number, source_id = 7201): PerceptionObstacleSnapshot => ({
  source_id, class_id, detection_index: 0, frame_id: 1,
  capture_timestamp_ms: 100, valid_until_ms: 700, confidence: 0.95,
  center_enu_m: { east: 0, north: 0, up: 0 }, radius_m: 0.1,
});

describe("sand-table inspection semantics", () => {
  it("labels stable DDS classes and excludes a generic avoidance obstacle", () => {
    expect(inspectionClassLabel(2)).toBe("油罐");
    expect(inspectionClassLabel(3)).toBe("树木");
    expect(inspectionClassLabel(4)).toBe("楼房");
    expect(inspectionClassLabel(5)).toBe("火情");
    expect([...inspectionClasses([detection(1), detection(2), detection(4)])]).toEqual([2, 4]);
  });

  it("attributes a fire alarm to the detecting aircraft", () => {
    expect(fireDetection([detection(2), detection(5, 7203)])?.source_id).toBe(7203);
  });

  it("shows only the current camera frame and returns to scanning", () => {
    const current = [detection(2, 7201), detection(4, 7201), detection(3, 7202)];
    expect([...inspectionClassesForSource(current, 7201)]).toEqual([2, 4]);
    expect([...inspectionClassesForSource(current, 7202)]).toEqual([3]);
    expect([...inspectionClassesForSource([], 7201)]).toEqual([]);
  });
});
