import { Clock3, Crosshair, ScanLine } from "lucide-react";
import type { VisualizationSnapshot } from "../types";
import { formatClock, formatMetric } from "../data/snapshot";
import { UNCERTAINTY_MODELS, uncertaintyRadius, type PairPredictionRisk, type PredictionResult,
  type PredictionSettings } from "../data/trajectoryPrediction";
import type { PredictionEvidence } from "../data/predictionValidation";

export const PREDICTION_RISK_LABELS: Record<PairPredictionRisk, string> = {
  INTRUSION: "已在包络内", WARNING: "预计侵入", POSSIBLE: "误差包络可能相交", CLEAR: "窗口内未检出", UNKNOWN: "未配置安全包络",
};
interface Props {
  prediction: PredictionResult; evidence: PredictionEvidence; settings: PredictionSettings;
  snapshot: VisualizationSnapshot; historical: boolean; selectedPair: string | null; selectedUavId: number | null;
  showForecast: boolean; showUncertainty: boolean;
  onSettings: (settings: PredictionSettings) => void; onSelectPair: (key: string) => void;
  onShowForecast: (value: boolean) => void; onShowUncertainty: (value: boolean) => void;
}
export function PredictionPanel({ prediction: p, evidence: e, settings, snapshot, historical, selectedPair, selectedUavId,
  showForecast, showUncertainty, onSettings, onSelectPair, onShowForecast, onShowUncertainty }: Props) {
  const focused = p.vehicles.find(v => v.uavId === selectedUavId) ?? p.vehicles[0];
  const model = UNCERTAINTY_MODELS[settings.model];
  const inputLabel = snapshot.data_mode === "DEMO" ? "合成演示输入" : snapshot.data_mode === "REPLAY" ? "CSV 历史输入" : "DDS 接收遥测";
  const topic = snapshot.dds?.available ? snapshot.dds.topics.find(t => t.name === "UAV_STATE") : undefined;
  return <section className="panel prediction-panel" aria-label="轨迹预测与预警验证">
    <div className="panel-heading compact"><div><p className="eyebrow">TRAJECTORY FORECAST</p><h2><ScanLine size={19} /> 预测与预警</h2></div>
      <span className={`prediction-state prediction-${p.status.toLowerCase()}`}>{historical ? "历史帧分析" : p.status === "READY" ? "正在预测" : p.status === "PARTIAL" ? "部分可用" : "预测不可用"}</span></div>
    <p className="prediction-note">{inputLabel} → 前端只读计算。{p.reason}。</p>
    <div className="prediction-controls">
      <label>预测窗口<select value={settings.horizonS} onChange={e => onSettings({ ...settings, horizonS: Number(e.target.value) })}>
        {[2, 4, 6].map(t => <option key={t} value={t}>{t} 秒</option>)}</select></label>
      <label>误差假设<select value={settings.model} onChange={e => onSettings({ ...settings, model: e.target.value as PredictionSettings["model"] })}>
        {Object.entries(UNCERTAINTY_MODELS).map(([key, value]) => <option key={key} value={key}>{value.label}</option>)}</select></label>
    </div>
    <div className="prediction-toggles">
      <label><input type="checkbox" checked={showForecast} onChange={e => onShowForecast(e.target.checked)} />预测轨迹与 CPA</label>
      <label><input type="checkbox" checked={showUncertainty} disabled={!showForecast} onChange={e => onShowUncertainty(e.target.checked)} />选中机的误差包络</label>
    </div>
    <p className="prediction-note">线框球表示选中机在不同预测时刻的位置误差范围；机体周围的线框圆柱表示当前安全距离。</p>
    <div className="prediction-freshness">
      <div><span>停止外推门槛</span><strong>{p.freshnessMs} <small>ms</small></strong></div>
      <div><span>UAV_STATE Deadline</span><strong>{formatMetric(p.deadlineMs, 0)} <small>ms</small></strong></div>
      <div><span>{focused ? `UAV-${focused.uavId} 状态年龄` : "状态年龄"}</span><strong>{formatMetric(focused?.ageMs, 0)} <small>ms</small></strong></div>
      <div><span>{settings.horizonS} 秒末包络半径</span><strong>{focused ? formatMetric(uncertaintyRadius(focused.ageMs, settings.horizonS, settings), 2) : "--"} <small>m</small></strong></div>
    </div>
    <p className="prediction-note">模型假设：位置误差 {model.positionM} m，速度误差 {model.velocityMps} m/s，未建模加速度 ≤ {model.accelerationMps2} m/s²。包络尚未用实机标定，不表示置信概率。</p>
    {snapshot.data_mode === "LIVE" && <p className="prediction-note">{topic ? `Reader 累计 Deadline 未满足 ${topic.deadline_missed_total ?? "--"} 次；该 Topic 的回调不等于单架无人机失联。` : "尚无 DDS QoS 诊断，按状态年龄门槛分析。"} 状态年龄也不是单向网络时延。</p>}
    {p.excluded.length > 0 && <ul className="prediction-excluded">{p.excluded.map((u, i) => <li key={`${u.uavId}-${i}`}>UAV-{u.uavId}：{u.reason}</li>)}</ul>}
    <div className="prediction-section-heading"><Crosshair size={16} /><h3>接近关系</h3><small>选择机对显示 CPA</small></div>
    {p.horizontalM === null && <p className="prediction-notice">安全包络未配置，仅展示轨迹和 CPA，不判定侵入风险。DDS 仿真会提供 H/V 阈值。</p>}
    <div className="prediction-pairs">
      {!p.pairs.length && <p className="prediction-note">至少需要两架状态有效的无人机。</p>}
      {p.pairs.map(pair => <button type="button" key={pair.key} aria-pressed={pair.key === selectedPair}
        className={`prediction-pair pair-${pair.risk.toLowerCase()}${pair.key === selectedPair ? " selected" : ""}`} onClick={() => onSelectPair(pair.key)}>
        <span className="prediction-pair-heading"><strong>{pair.selfId} ↔ {pair.peerId}</strong><span>{PREDICTION_RISK_LABELS[pair.risk]}</span></span>
        <span className="prediction-pair-values"><span>最近接近 <b>{formatMetric(pair.tcpaS, 2)} s</b></span><span>间距 <b>{formatMetric(pair.dcpaM, 2)} m</b></span></span>
        <span className="prediction-pair-values"><span>名义侵入 <b>{formatMetric(pair.entryS, 2)} s</b></span><span>包络可能相交 <b>{formatMetric(pair.possibleEntryS, 2)} s</b></span></span>
      </button>)}
    </div>
    <p className="prediction-note">CPA 为预测窗口内的三维最近接近点；名义侵入按 H {formatMetric(p.horizontalM)} m / V {formatMetric(p.verticalM)} m 同时满足计算。包络相交采用 250 ms 分段的保守估计。此处预警独立于 DDS COLLISION_ALERT。</p>
    <div className="prediction-section-heading"><Clock3 size={16} /><h3>后续轨迹验证</h3></div>
    <p className="prediction-note">按当前参数逐帧重算，每秒发起一次 2 秒预测，后续样本到达才评分。回看时只统计时间轴当前位置之前的数据。</p>
    <div className="prediction-freshness">
      <div><span>2 秒预测 RMSE</span><strong>{formatMetric(e.rmseM, 3)} <small>m</small></strong></div>
      <div><span>最大观测误差</span><strong>{formatMetric(e.maximumErrorM, 3)} <small>m</small></strong></div>
      <div><span>已匹配 / 待验证</span><strong>{e.matched} <small>/ {e.pending}</small></strong></div>
      <div><span>假设包络内样本</span><strong>{e.coverage === null ? "--" : formatMetric(e.coverage * 100, 1)} <small>%</small></strong></div>
    </div>
    <div className="prediction-evidence-scroll"><table><caption>名义预警 → 后续采样侵入</caption>
      <thead><tr><th>机对</th><th>采样时刻</th><th>提前量</th></tr></thead><tbody>
        {e.entries.slice(-6).reverse().map((entry, i) => <tr key={`${entry.pair}-${entry.atMs}-${i}`}><td>{entry.pair.replace(":", " ↔ ")}</td><td>{formatClock(entry.atMs)}</td>
          <td>{entry.outcome === "INITIAL" ? "开始已侵入 / 缺前史" : entry.outcome === "NO_ADVANCE" ? "未提前预警" : `${formatMetric(entry.leadS, 2)} s`}</td></tr>)}
        {!e.entries.length && <tr><td colSpan={3}>当前窗口尚未观察到可记录的侵入。</td></tr>}
      </tbody></table></div>
    <p className="prediction-note">预警待核验 {e.pendingWarnings} · 到期未观察到侵入 {e.unconfirmedWarnings} · 数据间断取消 {e.interruptedWarnings}；预测未匹配 {e.unmatched}。未发生侵入可能与避障有关，不直接计作误报。</p>
    <p className="prediction-note">验证窗口 {formatClock(e.startMs ?? NaN)}–{formatClock(e.endMs ?? NaN)}。误差匹配允许目标时刻后 200 ms，并按实际样本时刻计算；侵入核验仅用时间差 ≤100 ms 的接收位置。均为采样口径。</p>
  </section>;
}
