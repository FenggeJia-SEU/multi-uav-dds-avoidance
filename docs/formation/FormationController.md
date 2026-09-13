# 编队 PR1：测量领机驱动的 Formation Controller

## 本 PR 的交付边界

在本 PR 合并时，`FormationGuidance` / `formation-switch` / `formation-recovery` 演示使用虚拟参考点；后续 PR2 已升级该演示，见下文状态说明。
新增模块位于 `multi_uav::formation`，使用指定领机发布的实际 `UAV_STATE` 计算跟随机目标。
两套入口名称分开，原有仿真、避障参数、实机控制入口和任务生命周期保持原行为。

本 PR 提供控制器、编队命令 Topic、Mock/ZRDDS 收发、独立三机闭环仿真、诊断兼容。
后续编队 PR2 已新增 `FormationAvoidanceCoordinator`，并在 DDS 软件仿真中把
`preferred_velocity` 接到现有避障输入，由避障与安全策略决定最终执行速度；详见
`docs/visualization/DdsFormationSimulation.md`。
`FormationControlResult::tracking()` 为 false 时，调用方应采用 HOLD，不能继续使用旧期望速度。
MISSION 的 PAUSE/ABORT/RETURN_HOME 等优先级应由 PR2 的应用编排统一处理。

## 编队控制

每个 `FormationController` 固定 `follower_id` 和 `leader_id`，领机不能等于跟随机。
控制律为 `v_pref = v_leader + Kp * (p_leader + offset - p_self)`，最后按三维速度模长限幅。
限幅取命令速度上限与本地控制器上限的较小值。默认 Kp 为 0.9，本地上限为 3 m/s。

控制前把领机与本机状态按各自速度短时投影到同一 `now_ms`；默认状态最大年龄 300 ms，
年龄恰好 300 ms 可用，301 ms 不可用。只使用有限数值，时间不能位于未来。
控制结果包含期望速度、目标位置、位置误差及跟踪/等待/停止原因。
失联、命令过期、禁用、非法本机状态及数值溢出均输出零期望速度。
时钟回退会废弃当前命令，保留序号基线，恢复后必须收到更大的有效序号才重新跟踪。

`formationOffset()` 支持 TRIANGLE、LINE、COLUMN，跟随机索引从 0 开始。
偏移使用固定 ENU 米制坐标：东/北/上；不随领机航向旋转，不使用机体系偏移。
领机自主移动，本 PR 不控制领机路线。偏移生成器保证静态槽位间距，不能保证切换过程无碰撞。
平滑变队、加速度约束、全局可行性与避障优先级归 PR2。

`FormationFollower` 是独立端点上的最小编排：取编队命令、消费领机状态、调用控制器。
它会取走该端点的 `takeReceivedStates()`；共享检测/监控链路应统一分发状态并直接调用纯控制器，
不能让多个组件竞争同一接收队列。传入本机状态，保留既有“状态不回送发布者”语义。

## FORMATION_COMMAND 契约

| 字段 | 含义 |
| --- | --- |
| target_uav_id | 指定跟随机，同时是 DDS Key；0 不允许广播 |
| leader_uav_id | 唯一领机；发布端须等于当前通信节点 ID |
| sequence_number | 同一发布会话中，每个目标严格递增，禁用/重新启用也不能归零 |
| timestamp_ms / valid_until_ms | 毫秒时间戳，有效区间 `[timestamp_ms, valid_until_ms)`，最长 5000 ms |
| active | true 启用跟随；false 禁用并输出零期望速度，不承担起飞、解锁或任务控制 |
| offset_east_m / offset_north_m / offset_up_m | 相对领机的固定 ENU 偏移 |
| max_speed_mps | 正数速度上限，最大 100 m/s；仍受本地控制器更小上限约束 |

业务结构 `core::FormationCommand` 使用 `offset` 三维对象，IDL 使用对应的三个 double 标量。
新增的 ZRDDS 2.5 绑定沿用仓库现有标量类型支持模板，已包含在补丁中，无需本地先运行 IDL 生成器。
新增绑定仍必须由 VS2017/v140 的真实 SDK 编译和收发测试确认。

发布 API：`publishFormationCommand(command)`。
接收 API：`takeLatestFormationCommand(expected_leader_id, now_ms, output)`。
实机控制进程使用独立的控制器 DDS 身份（9001–9003），因此另有
`takeLatestFormationCommandFor(target_uav_id, expected_leader_id, now_ms, output)`：
它按物理目标 UAV 和领机取命令，不错误地把控制器自身 ID 当作编队目标。旧 API 保留原有
“本地通信身份即目标 UAV”语义，已有仿真和节点无需修改。
接收端首次取命令后绑定该领机，直到通信 stop/start；不同领机不能在同一接收会话自动接管。
通信层及控制器均拒绝重复、乱序、未来、过期、不合法命令。
先校验业务时间再推进去重基线，错误的未来高序号命令不会阻止后续有效命令。
成功 take 后消费待取命令，保留序号基线；失败不改写输出。接收待处理队列上限 64 条。
超出队列上限时淘汰最旧的待处理消息；调用方需按控制周期取数并周期续租，不能依赖积压历史命令。

接收方通信 stop/start 会清空缓存与基线，应用须同步显式 reset；正常暂停不能 reset。
领机单独重启不得从小序号悄悄重新接管：需要协调重启/重置接收方会话。
此 ID 校验是业务一致性规则，不是 DDS 安全认证或对恶意发布者的身份保证。

## DDS QoS 与可观测性

| 配置 | 本 PR 值 |
| --- | --- |
| Reliability | RELIABLE |
| Durability | VOLATILE，后加入者等待新的续租消息 |
| History | KEEP_LAST，depth=8，按目标 Key |
| Lifespan | Writer 5000 ms，应用继续检查更短命令有效期 |
| Liveliness | AUTOMATIC，lease=5000 ms |
| Deadline | 默认无限，不为按需指令制造周期性告警 |

建议每 500 ms 续租一次，业务有效期 1500 ms；演示及测试采用更短/不同周期验证边界。
当前新增 Topic 只上报实际有效样本计数和本地 QoS，未新增 Deadline/Liveliness 业务回调。
前端显示第六类 Topic；兼容旧五类 Topic 快照和录制。无编队发布端时样本数为 0 是正常现象。
当前 UI 的编队场景已在后续 PR2 升级为测量领机 + 避障融合 v2；本节保留 PR1 的 Topic 边界说明。

`ICommunication` 提供默认返回 false 的可选扩展，已有测试替身无需伪造编队能力。
Mock/ZRDDS 实现完整收发。`FaultInjectingCommunication` 对新 Topic 透传，现有故障旋钮只影响其命名通道。
本 PR 不将“新 Topic 支持故障注入”或“新增控制器已接入前端场景”作为完成项。

## 验收目标

- `formation_controller_tests`：领机真实位置/速度、三维偏移、限速、时间对齐、失联、未来数据、非法数值、序号、禁用、过期、时钟回退。
- `formation_communication_mock_tests`：目标过滤、字段保真、去重、有效期、领机绑定、会话重启以及 `FormationFollower` 编排。
- `formation_controller_closed_loop_tests` / `formation_controller_demo`：每次一领机两跟随机；三角/横队/纵队独立运行；领机变向、停止、2 秒消息中断后收敛。
- `formation_communication_zrdds_integration_tests`：真实 SDK 的序列化收发、六类诊断、QoS、域 88/89 隔离、独立端点编排与时效。测试在可执行文件目录运行，复用现有 licence helper。
- `formation_process_transport_tests`：以 Mock 子进程验证测试控制管道、数值保真、同进程停止/重启、正常退出和进程边界退出，以及子进程异常和非零退出不能被误报为通过。
- 前端 `ddsDiagnostics.test.ts`：第六类 Topic 的解析和展示、旧五类数据兼容、缺失/重复主题拒绝。
- 原有全量 CTest、前端测试和生产构建应继续通过。

Mock 的无噪声收敛结果仅说明软件闭环行为；不是实机定位精度、飞行误差或避障保证。
Windows 原生 DDS 与实机结果须在对应环境验收后填写，不能由 Linux Mock 结果代替。

### 原生测试进程拓扑

原生编队测试的领机、跟随机、其他接收机及隔离域接收机分别运行在独立进程中，
每个进程最多持有一个 Participant，与项目的节点部署方式一致。
测试主进程通过匿名管道调用各节点 API 和取得断言数据；节点之间的
`FORMATION_COMMAND` / `UAV_STATE` 仍经真实 DDS 传输，管道不转发节点间消息。

原生编队测试完成业务断言后，四个单 Participant 子进程通过进程边界退出，主进程
逐一核对退出码。该策略只用于测试夹具，不改变 `ZrddsCommunication::stop()` 的正常
释放语义。通用停止/重启契约仍由 Mock 通信测试、进程控制测试以及现有 ZRDDS 通信
集成测试覆盖。

原因是 ZRDDS 2.5.0 在短时间内停止、重启并连续销毁同一 Domain 的多个 Participant
时存在 SDK 内部竞态：仍在运行的节点可能在 `DataReaderImplDisAssociateWriter()` 中
处理远端 Writer 删除，同时进入本地 Participant 释放，最终访问已失效对象。这个错误
发生在 SDK 网络线程和 DLL 内部，Formation 业务收发、QoS、域隔离和闭环断言此前均已
完成。测试夹具不再把该厂商运行库压力场景计为 Formation 功能失败。

新增 FormationCommand 反序列化绑定已对齐仓库 MissionCommand 等生成代码的约定：
Key 读取失败返回错误；Key 已读完、非 Key 尾部字段不足时，将不足字段及其后续
字段置零并返回成功。完整样本正常解码。任何不完整样本的 max_speed_mps 都为 0，
仍会被业务校验拒绝；valid_data=false 的生命周期通知也不会进入编队控制。
该修正针对已发现的绑定契约差异，其能否消除原生退出异常须以 Windows 回归为准。
