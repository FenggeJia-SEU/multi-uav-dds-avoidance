import { useEffect, useMemo, useRef } from "react";
import { Waypoints } from "lucide-react";
import * as echarts from "echarts/core";
import { LineChart } from "echarts/charts";
import { GridComponent, TooltipComponent, LegendComponent } from "echarts/components";
import { CanvasRenderer } from "echarts/renderers";
import { FORMATION_SHAPES, FORMATION_STATES, formationHistory, type FormationView } from "../data/formation";
import { formatMetric } from "../data/snapshot";
import type { VisualizationSnapshot } from "../types";
import { uavColor } from "./AirspaceScene";

echarts.use([LineChart, GridComponent, TooltipComponent, LegendComponent, CanvasRenderer]);

function ErrorChart({ frames }: { frames: VisualizationSnapshot[] }) {
  const mount = useRef<HTMLDivElement>(null), chart = useRef<echarts.ECharts | null>(null);
  const history = useMemo(() => formationHistory(frames), [frames]);
  useEffect(() => {
    if (!mount.current) return;
    const instance = echarts.init(mount.current); chart.current = instance;
    const resize = new ResizeObserver(() => instance.resize()); resize.observe(mount.current);
    return () => { resize.disconnect(); instance.dispose(); chart.current = null; };
  }, []);
  useEffect(() => {
    chart.current?.setOption({ animation: false, backgroundColor: "transparent",
      grid: { left: 48, right: 20, top: 38, bottom: 36 },
      tooltip: { trigger: "axis", backgroundColor: "#101f2b", borderColor: "#355463", textStyle: { color: "#d8e8f2" } },
      legend: { textStyle: { color: "#a7c4d4" } },
      xAxis: { type: "value", name: "s", min: 0, axisLabel: { color: "#9ab4c4" }, splitLine: { show: false } },
      yAxis: { type: "value", name: "m", min: 0, axisLabel: { color: "#9ab4c4" }, splitLine: { lineStyle: { color: "#20333e" } } },
      series: [
        { name: "三机 RMS", type: "line", showSymbol: false, connectNulls: false, lineStyle: { color: "#47ddff", width: 2 }, itemStyle: { color: "#47ddff" }, data: history.map(p => [p.seconds,p.rms]) },
        { name: "三机最大误差", type: "line", showSymbol: false, connectNulls: false, lineStyle: { color: "#f3b85c", width: 2 }, itemStyle: { color: "#f3b85c" }, data: history.map(p => [p.seconds,p.maximum]) },
      ],
    });
  }, [history]);
  return <div className="formation-chart" ref={mount} role="img" aria-label="编队队位误差随运行时间变化；缺帧处断开曲线" />;
}

export function FormationPanel({ view, snapshot, frames, showSlots, onShowSlots }: {
  view: FormationView | null; snapshot: VisualizationSnapshot; frames: VisualizationSnapshot[];
  showSlots: boolean; onShowSlots: (value: boolean) => void;
}) {
  if (!view) return <section className="panel formation-panel"><p className="eyebrow">FORMATION / NATIVE DDS</p>
    <h2><Waypoints size={18} /> DDS 编队实验</h2><p>选择“DDS 仿真”，在上方场景中选择“编队 · 三角 / 横队 / 纵队”或“编队 · 穿越避障与恢复”，然后运行。</p>
    <p>三架独立 UAV 节点通过 DDS 上报状态、接收速度指令；编队仅在软件仿真中运行。</p></section>;
  const f = view.metadata, usable = view.usable;
  const switching = snapshot.simulation?.scenario === "formation-switch";
  return <section className="panel formation-panel" aria-label="DDS 编队误差与恢复">
    <div className="panel-heading"><div><p className="eyebrow">FORMATION / NATIVE DDS</p><h2><Waypoints size={18} /> 编队与恢复</h2></div>
      <span className={`formation-badge${usable ? "" : " unavailable"}`}>{view.historical ? "历史统计" : usable ? FORMATION_STATES[f.tracking_state] : "本帧不可用"}</span></div>
    <p className="formation-note" role="status">{view.reason} · 虚拟参考点编队，64001–64003 为成员{!switching && "，64004 为穿越机（不计入编队误差）"}。</p>
    <div className="formation-stages" aria-label="编队脚本阶段">
      {(switching ? [["TRIANGLE", "0–8 s · 三角巡航"], ["LINE", "8–14 s 切横队"], ["COLUMN", "20–26 s 切纵队"]]
        : [["TRIANGLE", "三角编队巡航"], ["AVOIDING", "穿越机触发避让"], ["RECOVERING", "归队并确认稳定"]]).map(([key, label]) =>
          <div key={key} className={(switching ? f.shape === key : key === "TRIANGLE" ? !f.avoidance_intervention && !f.recovery_pending : f.tracking_state === key) ? "active" : ""}>{label}</div>)}
    </div>
    <p className="formation-note">脚本进度 {formatMetric(f.script_time_ms/1000)} / 35 s · 当前{f.transitioning ? "正在切换到" : "队形"} {FORMATION_SHAPES[f.shape]}。队形自动平滑切换；缺帧冻结脚本，35 s 后停留终点等待到达。</p>
    <label className="formation-toggle"><input type="checkbox" checked={showSlots} onChange={e => onShowSlots(e.target.checked)} /> 显示虚拟参考点、期望队位和误差连线</label>
    <div className="formation-metrics">
      <div><span>当前三机 RMS / 最大误差</span><strong>{formatMetric(usable ? f.rms_error_m : null, 2)} <small>/ {formatMetric(usable ? f.max_error_m : null, 2)} m</small></strong></div>
      <div><span>本轮累计 RMS / 峰值</span><strong>{formatMetric(f.overall_rms_m, 2)} <small>/ {formatMetric(f.peak_error_m, 2)} m</small></strong></div>
      <div><span>已确认恢复 / 最近恢复耗时</span><strong>{f.recovery_count} <small>/ {formatMetric(f.last_recovery_ms === null ? null : f.last_recovery_ms/1000, 2)} s</small></strong></div>
      <div><span>有效观测数（成员 × 周期）/ 恢复状态</span><strong>{f.sample_count} <small>/ {f.recovery_pending ? "待确认" : f.recovery_count ? "已确认" : "尚无恢复事件"}</small></strong></div>
    </div>
    <div className="formation-members">{f.slots.map((slot, i) => <div key={slot.uav_id} style={{ borderColor: uavColor(i) }}>
      <b style={{ color: uavColor(i) }}>UAV-{slot.uav_id}</b><strong>{formatMetric(usable ? slot.error_m : null, 2)} m</strong>
      <small>期望 E {formatMetric(slot.target_enu_m.east)} / N {formatMetric(slot.target_enu_m.north)} / U {formatMetric(slot.target_enu_m.up)}</small>
    </div>)}</div>
    <ErrorChart frames={frames} />
    <p className="formation-note">误差由 C++ 控制器按收到的 DDS 位置与本周期期望队位计算；三维机体来自独立 DDS Reader。侧带只传参考目标与指标，不代替实测轨迹。曲线仅包含时间轴当前位置之前的数据。</p>
    <p className="formation-note">恢复判据：避障修正速度超过 0.2 m/s 后，三机最大队位误差 ≤ 0.5 m、无新的避障干预且非切换状态，连续保持 2 s。耗时从最近干预计起，包含缺帧等待；归队成功不代表从未侵入安全距离。</p>
  </section>;
}
