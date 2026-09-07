import { useRef, useState } from "react";
import { Download, FolderOpen } from "lucide-react";
import { createRecording, downloadText, MAX_RECORDING_BYTES, parseRecording, type Recording } from "../data/recording";
import { SIM_FAULTS, SIM_PLANNERS, SIM_SCENARIOS } from "../data/algorithmSimulation";
import type { PredictionSettings } from "../data/trajectoryPrediction";
import { formatMetric } from "../data/snapshot";
import { SOURCE_LABELS } from "../data/sourceSession";
import type { SourceSelection, VisualizationSnapshot } from "../types";

export function RecordingPanel({ frames, fileReplay, source, speed, prediction, onSpeed, onLoad }: {
  frames: VisualizationSnapshot[]; fileReplay: boolean; source?: SourceSelection; speed: number;
  prediction: PredictionSettings;
  onSpeed: (speed: number) => void; onLoad: (recording: Recording) => void;
}) {
  const experiment = frames[frames.length-1]?.simulation;
  const [message, setMessage] = useState("");
  const input = useRef<HTMLInputElement>(null);
  const [loading, setLoading] = useState(false);
  async function importFile(file?: File) {
    if (!file) return;
    setLoading(true);
    try {
      if (file.size > MAX_RECORDING_BYTES) throw new Error("文件超过 32 MiB");
      const recording = parseRecording(await file.text());
      onLoad(recording); setMessage(`已载入 ${recording.frames.length} 帧，点击底部“继续”按记录时间播放。`);
    } catch (e) { setMessage(`导入失败：${e instanceof Error ? e.message : "格式不正确"}`); }
    finally { setLoading(false); if (input.current) input.current.value = ""; }
  }
  return <section className="recording-panel" aria-label="记录导出与离线回放">
    <div><p className="eyebrow">RECORD / REPLAY</p><strong>{fileReplay ? `离线记录 · 来源：${source ? SOURCE_LABELS[source] : "未知"}` : "保存证据 · 离线复现"}</strong></div>
    <button type="button" disabled={!frames.length || loading} onClick={() => {
      try {
        downloadText(`dds-recording-${Date.now()}.json`, createRecording(frames, Date.now(), prediction));
        setMessage(`已导出当前可见的 ${frames.length} 帧；仅含缓冲区，不代表完整飞行日志。`);
      } catch (e) { setMessage(e instanceof Error ? e.message : "无法导出"); }
    }}><Download size={16} /> 导出当前记录</button>
    <button type="button" disabled={loading} onClick={() => input.current?.click()}><FolderOpen size={16} /> {loading ? "读取中…" : "打开记录文件"}</button>
    <input className="file-input" ref={input} type="file" accept=".json,application/json" aria-label="选择记录 JSON" onChange={e => void importFile(e.target.files?.[0])} />
    {fileReplay && <label>回放速度<select value={speed} onChange={e => onSpeed(Number(e.target.value))}><option value={0.5}>0.5×</option><option value={1}>1×</option><option value={2}>2×</option></select></label>}
    <p className="recording-note">{fileReplay ? "离线只读 · 在线状态、QoS 和预测均对应历史帧；选择上方数据源可退出文件回放。" : "导出当前位置之前的帧，保留轨迹、DDS 诊断与实验指标。最多 900 帧 / 32 MiB；CSV 回放仍通过回放网关连接。打开文件只断开前端，后台仿真仍继续；如需停止，请先点“停止仿真”。"}</p>
    {fileReplay && experiment && <div className="recording-summary"><strong>历史实验 · {SIM_SCENARIOS[experiment.scenario]} / {SIM_PLANNERS[experiment.planner]} / {SIM_FAULTS[experiment.fault?.profile ?? "none"]}</strong>
      <span>记录运行 {formatMetric(experiment.metrics.elapsed_ms/1000)} s · 状态不齐 {experiment.metrics.incomplete_state_ticks} 周期 · 采样最小间距 {formatMetric(experiment.metrics.minimum_separation_m,2)} m · 到达 {experiment.metrics.reached_uavs}/{experiment.vehicles.length}</span></div>}
    {message && <p className="recording-note" role="status">{message}</p>}
  </section>;
}
