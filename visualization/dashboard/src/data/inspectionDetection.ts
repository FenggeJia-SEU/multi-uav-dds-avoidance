import type { PerceptionObstacleSnapshot } from "../types";

export const INSPECTION_CLASS_LABELS: Record<number, string> = {
  2: "油罐", 3: "树木", 4: "楼房", 5: "火情",
};

export function inspectionClassLabel(classId: number): string | null {
  return INSPECTION_CLASS_LABELS[classId] ?? null;
}

export function inspectionClasses(
  detections: PerceptionObstacleSnapshot[],
): Set<number> {
  return new Set(detections.map(item => item.class_id)
    .filter(classId => inspectionClassLabel(classId) !== null));
}

/** Semantic classes present in this snapshot for one camera; no history. */
export function inspectionClassesForSource(
  detections: PerceptionObstacleSnapshot[],
  sourceId: number,
): Set<number> {
  return inspectionClasses(detections.filter(item => item.source_id === sourceId));
}

export function fireDetection(
  detections: PerceptionObstacleSnapshot[],
): PerceptionObstacleSnapshot | undefined {
  return detections.find(item => item.class_id === 5);
}
