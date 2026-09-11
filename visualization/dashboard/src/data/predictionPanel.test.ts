import { createElement } from "react";
import { renderToStaticMarkup } from "react-dom/server";
import { expect, it } from "vitest";
import { PredictionPanel } from "../components/PredictionPanel";
import { predictionFrame } from "./predictionTestFixtures";
import { DEFAULT_PREDICTION, predictTrajectory } from "./trajectoryPrediction";
import { validatePredictionHistory } from "./predictionValidation";

function render(frame = predictionFrame(), connected = true, historical = false) {
  const prediction = predictTrajectory(frame, DEFAULT_PREDICTION, { historical, streamState: connected ? "CONNECTED" : "DISCONNECTED" });
  return renderToStaticMarkup(createElement(PredictionPanel, { prediction,
    evidence: validatePredictionHistory([frame], DEFAULT_PREDICTION), settings: DEFAULT_PREDICTION,
    snapshot: frame, historical, selectedPair: prediction.pairs[0]?.key ?? null, selectedUavId: 1,
    showForecast: true, showUncertainty: true, onSettings() {}, onSelectPair() {}, onShowForecast() {}, onShowUncertainty() {} }));
}

it("shows separate observer evidence and the assumptions behind a live DDS forecast", () => {
  const html = render();
  expect(html).toContain("DDS 接收遥测"); expect(html).toContain("预计侵入");
  expect(html).toContain("尚未用实机标定"); expect(html).toContain("独立于 DDS COLLISION_ALERT");
  expect(html).toContain("2.25"); expect(html).toContain('aria-pressed="true"');
});
it("identifies the C++ history model and exposes its sample evidence", () => {
  const frame = predictionFrame();
  frame.trajectory_world_model = { version: 1, model: "RECENT_MOTION_TREND_CA_V1",
    generated_at_ms: frame.timestamp_ms, history_window_ms: 3000, horizon_ms: 7000, step_ms: 250,
    tracks: frame.uavs.map(uav => ({ uav_id: uav.uav_id, source_timestamp_ms: uav.state_timestamp_ms,
      history_sample_count: 5, history_span_ms: 400,
      estimated_velocity_enu_mps: { ...uav.velocity_enu_mps },
      estimated_acceleration_enu_mps2: { east: 0, north: 0, up: 0 }, fit_rmse_m: 0.01,
      points: Array.from({ length: 29 }, (_, index) => ({ offset_ms: index * 250,
        position_enu_m: { east: uav.position_enu_m.east + uav.velocity_enu_mps.east * index / 4,
          north: uav.position_enu_m.north, up: uav.position_enu_m.up } })) })) };
  const html = render(frame);
  expect(html).toContain("C++ 历史轨迹世界模型");
  expect(html).toContain("最近 5 个样本");
  expect(html).toContain("拟合 RMSE");
});
it("withdraws current pair predictions on disconnect and labels historical analysis explicitly", () => {
  expect(render(predictionFrame(), false)).toContain("预测不可用");
  expect(render(predictionFrame(), false)).not.toContain("预计侵入");
  expect(render(predictionFrame(), false, true)).toContain("历史帧分析");
});
it("labels synthetic and CSV input without presenting it as DDS measurement", () => {
  const frame = predictionFrame(); frame.data_mode = "DEMO";
  expect(render(frame)).toContain("合成演示输入"); expect(render(frame)).not.toContain("DDS 接收遥测");
  frame.data_mode = "REPLAY";
  frame.safety_envelope = { configured: false, horizontal_m: null, vertical_m: null, source: "NOT_CONFIGURED" };
  expect(render(frame)).toContain("CSV 历史输入"); expect(render(frame)).toContain("不判定侵入风险");
});
