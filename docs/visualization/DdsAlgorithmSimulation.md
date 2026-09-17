# C++ 算法经 DDS 接入前端

两种编队场景、自动队形切换及归队指标见 [DDS 编队仿真](DdsFormationSimulation.md)，沿用本文的原生进程与 Topic 链路。

本轮把已有 C++ 规划器和运动学节点组成可交互实验。浏览器选择场景和算法，网关启动原生 ZRDDS 进程；轨迹、速度、指令、告警和 Topic/QoS 观测均来自 `visualization_dds_feed` 的 DDS Reader。本地合成 DEMO 已删除；`algorithm_simulation_benchmark` 使用 Mock，只用于可移植算法回归，不能作为真实 DDS 证据。

## 运行链路与课程亮点

| 参与者 / Topic | 作用 |
| --- | --- |
| UAV 64001、64002（汇聚增加 64003） | 每机一个独立进程、一个 DDS Participant，复用 SimulationUavNode 与指令看门狗 |
| UAV_STATE | UAV 发布实际运动学状态；控制器、其他 UAV 和观测端订阅 |
| 控制器 64000 | 汇集新鲜状态，执行现有检测器与 APF / VO / RVO / ORCA / Delay-aware ORCA；自由空域还可显式选择预测辅助 ORCA；无避障仍走同一指令链路 |
| AVOIDANCE_COMMAND | 控制器发布各机速度，UAV 经原有 Adapter 校验和执行；active=false 仍执行 desired_velocity |
| COLLISION_ALERT | 每架 UAV 用本机观测和 DDS 邻机状态检测并发布；self_id 必须等于本机 Participant ID |
| MISSION_COMMAND | 控制器发布 START / PAUSE；任务状态机控制仿真积分，停止后仍短暂发布状态心跳 |
| SYSTEM_STATUS | 控制器发布必需 UAV 状态新鲜度及最大控制周期耗时；communication_healthy 表示本控制器本周期取得完整新鲜机群，不等同于完整 DDS QoS 健康判定 |
| Reader 64010 | 独立进程订阅上述五类 Topic；复用 Deadline / Liveliness / Topic 诊断面板 |

控制器 stdout 只输出实验配置、目标和采样指标，网关为其附加运行 ID，作为独立元数据通道。这个通道不承载前端位置、速度、DDS 告警或指令。UI 分别标明控制器统计与 Reader 实测观测，不能将 HTTP/WebSocket 连通解释为 DDS 健康。

每个新实验结束旧进程、重建 DDS 参与者及前端会话；旧会话的迟到输出会丢弃。结束后保留本轮最多 900 帧轨迹供时间轴回看；结果表保留本次网关运行最近 20 轮，重启网关不保留该表。需要跨会话保存时导出受校验 JSON/CSV 记录。

## 固定对照配置

- 场景：迎面对遇、交叉冲突、同向追赶、三机汇聚；四个既有场景都在冲突时进行三维高度避让并恢复原任务高度。
- 场景由 ScenarioFactory 构建，固定版本 `pr3-v1:<scenario>:60000`；相同场景的起点、目标、巡航速度和引导律不因算法改变。
- 高度 5 m，典型初始距中心 12 m，巡航 2 m/s；追赶场景前机 1 m/s，各机终点不同；恢复场景目标延伸到对侧 24 m。
- 仿真每次调用积分 100 ms。C++ 进程约 10 Hz 调度，慢周期不补跑；DDS 版本使用实际墙钟时间计算年龄/耗时，因此结果可能不同于固定逻辑时钟的 Mock 回归。
- 复用现有规划器默认参数，不修改生产默认值；实验运动学限速 8 m/s。
- 新鲜度为 300 ms，恰好 300 ms 有效；必需状态缺失、过期或在未来时不生成或续期控制指令，已有指令超时由 UAV 看门狗归零。
- 启动需完整机群持续新鲜 1 秒；15 秒未就绪标记失败。开始后最长 60 秒；全部抵达且速度降至 0.1 m/s 以内才标记完成。超时、手动停止和失败分开显示。
- 完成/超时后指标冻结，发送 PAUSE，保留约 2 秒心跳后释放本轮进程，前端保留轨迹。停止仿真控制进程生命周期；时间轴“暂停”只暂停显示。

| 指标 | 解释和限制 |
| --- | --- |
| 最小采样间距 | 控制器在完整新鲜状态周期测得的机心 3D 距离最小值；各 DDS 状态采样时刻可能不同，不是连续时间最小值或安全证明 |
| 碰撞机对 | 本轮出现过采样距离 < 1 m 的唯一机对数。仅几何判据，没有碰撞动力学；无避障穿越后仍可能抵达目标 |
| 侵入安全距离机对 | 采样距离 < 3 m 的唯一机对数；未碰撞不等于全程满足安全距离 |
| 到达目标 | 距离 ≤ 0.25 m 且速度 ≤ 0.1 m/s 的当前 UAV 数 |
| 路程合计 | 累积相邻新鲜接收位置之间的距离，缺帧大间隔不连线；丢帧可能低估，不作真实总里程保证 |
| 状态不齐周期 | 运行期间控制器没有取得完整新鲜机群的周期数，不是 DDS 丢包率 |
| 指令发布成功 | publishAvoidanceCommand 返回成功次数，不是接收/执行 ACK 数；执行通过 DDS 速度和轨迹验证 |
| DDS 告警接收 | 控制器实际读取的本实验机群告警样本数，包含刷新和清除样本，不是独立冲突事件数 |
| 最大控制耗时 | 控制器运行周期内缓存、检测、规划、发布操作的最大实测耗时；不含 sleep，不是端到端网络时延 |

前端只在相同 config_id 内展示对照，停止/超时记录保留明确标签，不生成“算法必胜”的分数。
自由空域可依次运行 ORCA 和预测辅助 ORCA；后者额外显示世界模型就绪、预测冲突、提前
干预及最大提前量。最终命令仍由 ORCA 约束求解，详细边界见
[预测辅助提前避障](../prediction/PredictionAssistedAvoidance.md)。编队场景不会提供该选项。

## Windows 启动

构建需原项目的 Windows x64 + VS2017/v140 + ZRDDS SDK。CMake 已为原生目标复制 DLL 和 licence；每个仿真进程使用独立临时工作目录隔离 SDK 日志。演示仅使用 Domain 84，原生测试使用 85，启动器拒绝实机常用 Domain 80。HTTP 请求不能修改 Domain 或可执行文件路径。**同一网络 Domain 84 只运行一套本实验；不要把任何实机节点配置为 84/85。**

按根目录 `README.md` 完成 Windows ZRDDS 构建、CTest、前端测试和生产构建后，在两个 PowerShell 窗口分别运行 Gateway 与 Dashboard。默认网关为 `127.0.0.1:8765`，浏览器为 `http://127.0.0.1:4173`；页面选择“DDS 仿真”，连接 `ws://127.0.0.1:8765/ws`。

网关原始命令（将 EXE 换为实际 Debug 输出绝对路径）：

```powershell
python visualization/gateway.py --host 127.0.0.1 --port 8765 algorithm --node-executable ".\out\build\x64-Debug-v140-ZRDDS\Debug\algorithm_simulation_node.exe" --feed-executable ".\out\build\x64-Debug-v140-ZRDDS\Debug\visualization_dds_feed.exe" --log-dir ".\out\evidence\algorithm-runs"
```

`live` 网关仍不允许 POST 控制，CSV 轨迹网关已删除。实机来源保持只读遥测路径，不启用仿真控制。网关只绑定本机，算法控制 API 仅接受固定场景/算法和 start/stop，单次请求限 4096 字节。结束仅终止本次启动的子进程，不按进程名批量终止任何程序。运行日志保留在指定目录，临时 licence 不复制进证据目录。

## 验证与答辩步骤

1. 启动两端并选择 DDS 仿真。未开始时显示等待和空场景，无伪造 UAV。
2. 选“迎面对遇”，运行无避障。观察两机相遇、活动告警、碰撞机对 > 0、最终到达；本轮轨迹保留。
3. 运行 ORCA。观察绕行、恢复、目标到达；再运行“预测辅助 ORCA”，确认世界模型就绪、
   提前干预和最大提前量出现。结果表并列显示同一配置的三次实测记录。检查“碰撞”为 0，
   安全距离侵入单独解释；不得把采样指标称为连续时间安全证明。
4. 切到 DDS 通信页，展示五类 Topic 的样本计数以及 Deadline / Liveliness 观测。观测器创建的端点也在统计中，不能将其数值直接称为无人机数量。
5. 选 APF，允许运行到超时：显示算法局部停滞的限制，不以动画强行引导它通过。
6. 运行中暂停时间轴、拖动、继续；显示暂停不应暂停实际仿真。停止并重启实验，应有新会话且无跨轮连线。
7. 停掉网关，应显示断连且不生成替代 UAV。重新启动后可以恢复服务。

自动验证入口：`algorithm_simulation_tests`；Python `test_simulation_control.py`；Vitest `algorithmSimulation.test.ts`；原生 `algorithm_simulation_native_dds`。最后一项在独立 Domain 85 启动真实 DDS 多进程，验证无避障、ORCA、预测辅助 ORCA、五类 Topic、轨迹/指令/告警/SYSTEM_STATUS 和预测决策证据，并终止控制器检查两机看门狗停稳。它不需要无人机硬件，但需要 Windows ZRDDS；无 SDK 的 Linux 测试不得替代这项验收。

## 待实机验收记录

| 编号 | 状态 | 后续条件与验收 |
| --- | --- | --- |
| HW-PR3-01 | 待实机 | 启动实机遥测链路，确认 REAL 来源、ENU 轨迹、断连/过期提示符合只读遥测契约；实机运行保持原 Domain，验证演示 Domain 84/85 不影响实机 |
| HW-PR3-02 | 待实机 | 在已有授权场地按受版本控制的部署 profile 确认任务工作与指令超时停稳；保存状态、指令和实际运动证据 |

这些物理项不影响软件能力的独立验收；Windows 原生 DDS 和页面人工验收必须记录结果。若后续物理验收失败，保留日志、提交号、配置和复现步骤，单独修复。
