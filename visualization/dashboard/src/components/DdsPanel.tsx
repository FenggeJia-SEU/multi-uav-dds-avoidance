import { useState } from "react";
import { Activity, ArrowRight, Clock3, Database, Radio } from "lucide-react";
import type { StreamState, VisualizationSnapshot } from "../types";
import { DDS_TOPICS, TOPIC_GUIDE, observationState, sampleFreshness, topicSampleRate,
  type DdsTopicName, type EndpointQos } from "../data/ddsDiagnostics";
import { formatClock } from "../data/snapshot";

interface Props {
  snapshot: VisualizationSnapshot;
  frames: VisualizationSnapshot[];
  streamState: StreamState;
  paused: boolean;
  receivedAgeMs: number;
}
const duration = (value: number | null | undefined) => value === undefined ? "未配置" : value === null ? "∞" : `${value} ms`;
const counter = (value: number | null | undefined) => value == null ? "—" : `${Number.isSafeInteger(value) ? "" : "≈"}${value.toLocaleString()}`;
const freshnessLabels = { UNSEEN: "未收到", RECENT: "近期收到", LATE: "超过 Deadline", EVENT: "按需发布" };
function QosTable({ reader, writer }: { reader?: EndpointQos | null; writer?: EndpointQos | null }) {
  const rows = [
    ["Reliability · 可靠性", reader?.reliability, writer?.reliability],
    ["Durability · 持久性", reader?.durability, writer?.durability],
    ["History · 历史", reader ? `${reader.history} / ${reader.history_depth}` : undefined, writer ? `${writer.history} / ${writer.history_depth}` : undefined],
    ["Deadline · 更新期限", reader ? duration(reader.deadline_ms) : undefined, writer ? duration(writer.deadline_ms) : undefined],
    ["Lifespan · 样本寿命", "不适用", writer ? duration(writer.lifespan_ms) : undefined],
    ["Liveliness · 存活策略", reader?.liveliness, writer?.liveliness],
    ["Lease · 存活租期", reader ? duration(reader.lease_ms) : undefined, writer ? duration(writer.lease_ms) : undefined],
  ];
  return <div className="dds-table-scroll"><table className="qos-table">
    <caption>本地实体创建时配置 · ∞ 表示无限期</caption>
    <thead><tr><th scope="col">QoS 策略</th><th scope="col">Reader</th><th scope="col">Writer</th></tr></thead>
    <tbody>{rows.map(([label, r, w]) => <tr key={label}><th scope="row">{label}</th><td>{r ?? "未采集"}</td><td>{w ?? "未采集"}</td></tr>)}</tbody>
  </table></div>;
}
export function DdsPanel({ snapshot, frames, streamState, paused, receivedAgeMs }: Props) {
  const [selected, setSelected] = useState<DdsTopicName>("UAV_STATE");
  const [onlySelectedEvents, setOnlySelectedEvents] = useState(false);
  const observation = observationState(snapshot, streamState, paused, receivedAgeMs);
  const dds = observation === "UNAVAILABLE" ? undefined : snapshot.dds;
  const topic = dds?.topics.find(t => t.name === selected);
  const guide = TOPIC_GUIDE[selected];
  const extraAge = paused ? 0 : receivedAgeMs + (snapshot.source?.last_update_age_ms ?? 0);
  const events = (dds?.events ?? []).filter(e => !onlySelectedEvents || e.topic === selected).slice().reverse();
  const observedTopics = dds?.topics.filter(t => t.samples_total > 0).length;
  const receivedTotal = dds?.topics.reduce((total, t) => total + t.samples_total, 0);
  const deadlineTotal = dds?.topics.reduce((total, t) => total + (t.deadline_missed_total ?? 0), 0);
  const liveLabel = { LIVE: "正在观测", HISTORY: "历史帧", STALE: "观测已过期", UNAVAILABLE: "尚无 DDS 实测" }[observation];
  return <section className="dds-workspace" aria-label="DDS 通信观测">
    <div className="dds-intro">
      <div><p className="eyebrow">DATA DISTRIBUTION SERVICE</p><h2>DDS 通信观测</h2><p>从八类 Topic 看数据如何流动，从 QoS 看何时需要关注。</p></div>
      <span className={`dds-observation ${observation.toLowerCase()}`} role="status"><Radio size={16} />{liveLabel}</span>
    </div>
    {observation === "UNAVAILABLE" && <div className="dds-notice">
      <strong>{snapshot.data_mode === "DEMO" ? "旧版合成记录未连接 DDS" : snapshot.data_mode === "REPLAY" ? "CSV 回放未记录 DDS 诊断" : "等待带 DDS 诊断的网关快照"}</strong>
      <p>下方仍可查看八类 Topic 的职责。运行新版 DDS feed 后会显示实际接收数据；无实机时可使用独立域 81 的通信样例，再选择“DDS 仿真”。</p>
    </div>}
    {observation === "STALE" && <div className="dds-notice"><strong>显示最后一次观测；当前接收速率与存活状态未知。</strong><p>网关连接正常也不代表 DDS 发布端健康。请检查 feed 进程与数据来源。</p></div>}
    <div className="dds-path" aria-label="DDS 观测数据路径">
      <div><Database size={19} /><span>发布节点<strong>八类 DDS Topic</strong></span></div><ArrowRight size={18} aria-hidden="true" />
      <div><Radio size={19} /><span>DDS Reader 观测点<strong>{dds ? `Domain ${dds.domain_id} · Observer ${dds.observer_id}` : "等待观测点"}</strong></span></div><ArrowRight size={18} aria-hidden="true" />
      <div><Activity size={19} /><span>只读网关与面板<strong>{dds ? `观测时间 ${formatClock(dds.observed_at_ms)}` : "未采集运行数据"}</strong></span></div>
    </div>
    <div className="dds-summary">
      <div><span>已收到数据的 Topic</span><strong>{observedTopics ?? "—"}<small> / {dds?.topics.length ?? DDS_TOPICS.length}</small></strong></div>
      <div><span>Reader 有效样本累计</span><strong>{counter(receivedTotal)}</strong></div>
      <div><span>Deadline 未满足累计</span><strong>{counter(deadlineTotal)}<small> / 2 类 Topic</small></strong></div>
      <div><span>事件保留</span><strong>{dds ? dds.events.length : "—"}<small> / 最近 64 条</small></strong></div>
    </div>
    <section className="panel dds-topics">
      <div className="panel-heading compact"><div><p className="eyebrow">TOPIC EXPLORER</p><h2>八类主题 · 点击查看 QoS</h2></div><small>频率取约 2 秒窗口</small></div>
      <div className="dds-table-scroll"><table className="topic-table">
        <thead><tr><th scope="col">Topic / 职责</th><th scope="col">接收状态</th><th scope="col">样本累计</th><th scope="col">接收速率</th><th scope="col">距上次接收</th><th scope="col">Deadline 累计</th><th scope="col">Liveliness 回调状态</th></tr></thead>
        <tbody>{DDS_TOPICS.map(name => {
          const row = dds?.topics.find(t => t.name === name);
          const freshness = sampleFreshness(row, extraAge);
          const rate = observation === "STALE" ? null : topicSampleRate(snapshot, frames, name);
          const life = !row ? "未采集" : !row.qos_events_supported ? "未采集" : observation === "STALE" ? "未知（观测过期）"
            : row.liveliness_alive === null ? "尚无回调" : row.liveliness_alive ? "存活 / 恢复" : "检测到失联";
          return <tr key={name} className={selected === name ? "selected" : ""}>
            <th scope="row"><button type="button" aria-pressed={selected === name} onClick={() => setSelected(name)}><strong>{name}</strong><span>{TOPIC_GUIDE[name].label}</span></button></th>
            <td><span className={`dds-fresh ${observation === "STALE" ? "late" : freshness.toLowerCase()}`}>{!row ? "未采集" : observation === "STALE" ? "观测过期" : freshnessLabels[freshness]}</span></td>
            <td>{counter(row?.samples_total)}</td><td>{rate === null ? "—" : `${rate.toFixed(1)} Hz`}</td>
            <td>{row?.last_receive_age_ms == null ? "—" : `${Math.round(row.last_receive_age_ms + extraAge)} ms`}</td>
            <td>{row?.qos_events_supported ? counter(row.deadline_missed_total) : "未采集"}</td>
            <td className={row?.liveliness_alive === false && observation !== "STALE" ? "dds-loss" : ""}>{life}</td>
          </tr>;
        })}</tbody>
      </table></div>
      <p className="dds-footnote">有效样本指 Reader 收到 valid_data=true 的数据，包含业务校验或目标过滤前的样本；不是网络包数、业务接收数或无人机数量。按需发布的 Topic 不以“零速率”判为故障。</p>
    </section>
    <div className="dds-detail-grid">
      <section className="panel dds-detail" aria-label={`${selected} 的 QoS 详情`}>
        <div className="panel-heading compact"><div><p className="eyebrow">LOCAL ENDPOINT QOS</p><h2>{guide.label} · 配置</h2></div><span className="dds-key">Key: {guide.key}</span></div>
        <p className="dds-purpose">{guide.purpose}</p>
        <QosTable reader={topic?.reader_qos} writer={topic?.writer_qos} />
        <p className="dds-footnote">Reader / Writer 配置来自本地 DDS 实体创建参数，不代表远端 Writer 的 QoS，也不代表已完成端点匹配。观测进程本身也创建 Writer，但不发布业务数据。</p>
        <div className="dds-writer-counts"><span>存活 Writer <b>{counter(topic?.alive_writers)}</b></span><span>非存活 Writer <b>{counter(topic?.not_alive_writers)}</b></span><span>存活变化累计 <b>{counter(topic?.liveliness_changes_total)}</b></span></div>
        <p className="dds-footnote">Writer 数来自 DDS 回调，可能包含观测节点；回调状态沿用现有健康模块的失联 / 恢复判定，不能直接换算为在线无人机数。</p>
      </section>
      <section className="panel dds-events" aria-label="DDS 事件时间线">
        <div className="panel-heading compact"><div><p className="eyebrow">QOS EVENT TIMELINE</p><h2>事件时间线</h2></div><label><input type="checkbox" checked={onlySelectedEvents} onChange={e => setOnlySelectedEvents(e.target.checked)} /> 仅所选 Topic</label></div>
        <p className="dds-purpose">只记录真实回调。累计次数保留到观测会话结束，恢复后不清零。</p>
        <div className="dds-event-list">{events.length ? events.map(event => <article key={event.id} className={`dds-event ${event.kind === "DEADLINE_MISSED" ? "deadline" : event.alive ? "alive" : "lost"}`}>
          <Clock3 size={16} /><div><strong>{event.kind === "DEADLINE_MISSED" ? "Deadline 未满足" : event.alive ? "Liveliness 存活 / 恢复" : "Liveliness 检测到失联"}</strong><span>{event.topic} · 变化 +{counter(event.count)}</span></div><time>{formatClock(event.observed_at_ms)}</time>
        </article>) : <div className="dds-event-empty"><Clock3 size={24} /><strong>{dds ? "当前保留范围内暂无对应事件" : "等待 DDS 事件"}</strong><span>仅 UAV_STATE 和 SYSTEM_STATUS 已接入 Deadline / Liveliness 回调。</span></div>}</div>
      </section>
    </div>
    <div className="dds-explain"><strong>验收观察点</strong><p>Deadline 关注“是否按期更新”，Liveliness 关注“发布者是否存活”。AUTOMATIC 模式下，进程仍在但停止写入，可出现 Deadline 未满足而 Liveliness 仍存活。实测数据新鲜度、DDS 回调与网关连接状态需要分别观察。</p></div>
  </section>;
}
