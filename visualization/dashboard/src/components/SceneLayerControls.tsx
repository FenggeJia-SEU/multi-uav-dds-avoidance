import { DEFAULT_SCENE_LAYERS, SCENE_LAYER_OPTIONS, type SceneLayers } from "../data/sceneDisplay";
import type { UavSnapshot } from "../types";

export function SceneLayerControls({ layers, onChange, selected }:
  { layers: SceneLayers; onChange: (layers: SceneLayers) => void; selected?: UavSnapshot }) {
  return <div className="scene-layer-controls">
    <fieldset>
      <legend>显示图层</legend>
      {SCENE_LAYER_OPTIONS.map(({ key, label }) => <label key={key}>
        <input type="checkbox" checked={layers[key]}
          onChange={event => onChange({ ...layers, [key]: event.target.checked })} />{label}
      </label>)}
      <button type="button" onClick={() => onChange({ ...DEFAULT_SCENE_LAYERS })}>恢复默认图层</button>
    </fieldset>
    {layers.projection && <p>投影到 ENU 零高度参考平面（U=0），非地形或离地高度。
      {selected && <strong> UAV-{selected.uav_id}：U={selected.position_enu_m.up.toFixed(2)} m</strong>}</p>}
    <p>机体为示意图标；方向标记表示水平速度方向与标量速度大小，非实机姿态。水平速度低于 0.1 m/s 或状态过期时不显示方向标记。</p>
  </div>;
}