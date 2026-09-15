import { useState } from "react";
type View = "AIRSPACE" | "DDS" | "PREDICTION" | "FORMATION";
const steps: { title: string; view: View; task: string; evidence: string }[] = [
  { title: "01 算法对照", view: "AIRSPACE", task: "连接 DDS 仿真，选择迎面对遇 / 正常发布，依次运行无避障、ORCA、预测辅助 ORCA。", evidence: "对照相同初始条件下的碰撞、最小间距、到达数，以及世界模型的预测冲突、干预次数和最大提前量。" },
  { title: "02 DDS 通信", view: "DDS", task: "选择 UAV_STATE 查看 Reader 样本、Deadline、Liveliness 和本地 QoS。", evidence: "说明浏览器连接、状态新鲜度和 DDS 发布者存活是三个不同观察量。" },
  { title: "03 故障恢复", view: "DDS", task: "保持迎面对遇 / ORCA，切换状态中断 3 s，运行后观察第 4–7 秒及恢复阶段。", evidence: "记录状态不齐周期和真实回调；配置是 Writer 前注入，不能称为实测网络丢包率。" },
  { title: "04 预测预警", view: "PREDICTION", task: "回到正常发布运行一次，暂停并拖动时间轴，查看 CPA、误差包络与后续轨迹验证。", evidence: "区分前端只读预测与 DDS COLLISION_ALERT；保留误差和未命中的结果。" },
  { title: "05 编队展示", view: "FORMATION", task: "运行编队队形切换，再运行编队穿越避障，对照队位误差与恢复次数。", evidence: "实际位置来自 DDS；白色队位是参考目标。队形切换和避障后归队分别演示。" },
  { title: "06 记录复现", view: "PREDICTION", task: "先点“回放本轮”直接重放 DDS 轨迹；需要留存时导出/打开 JSON，用 0.5×、1×、2×播放。结果 CSV 只作指标表。", evidence: "离线模式不连接网关；回放是有限缓冲区，保留原始来源声明但不证明文件真实性。" },
];
export function DefenseGuide({ onView }: { onView: (view: View) => void }) {
  const [step, setStep] = useState(0);
  return <section className="defense-guide" aria-label="系统操作引导"><details>
    <summary>操作引导 · 从场景运行到结果复现</summary>
    <nav aria-label="操作步骤">{steps.map((s,i) => <button type="button" key={s.title} aria-pressed={step === i} onClick={() => { setStep(i); onView(s.view); }}>{s.title}</button>)}</nav>
    <p><strong>{steps[step].task}</strong></p><p>{steps[step].evidence}</p>
  </details></section>;
}
