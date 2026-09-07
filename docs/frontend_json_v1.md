# 前端只读可视化数据契约 v1（Frontend JSON Schema v1）

## 文档状态

版本：v1

状态：
PR1 设计冻结版本。

修改此文件需要同步检查：
- JsonSnapshotSerializer
- FrontendSnapshot
- WebSocket/HTTP输出
- PR2前端解析逻辑

## 1. 文档目的

本文档定义 Multi-UAV DDS Collision Avoidance System 前端 PR1 的只读可视化数据契约。

该数据契约用于连接：

DDS / Monitoring
|
v
只读可视化数据网关
|
v
HTTP / WebSocket JSON
|
v
浏览器前端

本契约只描述监控数据展示接口，不包含任何飞控操作。

前端网关必须保持只读：

- 不提供解锁接口；
- 不提供起飞、降落接口；
- 不提供速度控制；
- 不提供任务下发；
- 不修改 DDS Topic；
- 不修改 IDL；
- 浏览器不得直接连接 ZRDDS。

---

## 2. JSON 根对象

```json
{
  "schema_version": "1.0",
  "timestamp_ms": 0,
  "data_mode": "REALTIME",
  "uavs": [],
  "alerts": [],
  "system_status": {},
  "safety_envelope": {}
}
```

## 3. 根字段定义

|字段|类型|描述|当前状态|
|---|---|---|---|
|schema_version|string|数据契约版本号|已确认|
|timestamp_ms|uint64|当前快照时间，单位 ms|已确认|
|data_mode|enum|REALTIME / REPLAY / DEMO|待实现|
|uavs|array|无人机状态列表|已确认|
|alerts|array|当前冲突告警列表|已确认|
|system_status|object|系统健康状态|待补充|
|safety_envelope|object|安全距离信息|UNKNOWN|

Replay 说明：

现有 20 列监控 CSV 不包含完整 `CollisionAlert` 所需的
`peer_id`、`sequence_number` 和 `alert_timestamp_ms`，
因此 Replay 模式输出 `alerts: []`，不得根据
`conflict` / `tcpa` / `dcpa` 反向构造告警。

CSV Replay 使用现有 20 列监控 CSV 时，没有可靠的
system-level `communication_health`、`dropped_state_count`
和 `compute_time_ms` 来源，对应 JSON 字段输出 `null`。

## System Status 对象

最小字段：

|JSON字段|描述|状态|
|-|-|-|
|communication_health|通信健康|已确认|
|compute_time_ms|计算耗时|已确认|
|dropped_state_count|丢失状态数量|已确认|

## 数据来源审计

|数据|来源|状态|
|-|-|-|
|UAV状态|monitoring::UAVStatus|已确认|
|冲突告警|core::CollisionAlert|已确认|
|避障状态|core::AvoidanceCommand|已确认|
|系统状态|SystemStatusDataCollector|已确认|
|CSV回放|csv_logger输出|待实现|
|DEMO数据|frontend demo provider|待实现|

## 4. UAV 状态对象

### 4.1 数据来源

来源：
multi_uav::core::UavState

已确认字段：
UAV 编号；
状态时间戳；
ENU 三维位置；
ENU 三维速度。

### 4.2 JSON 示例

```json
{
  "uav_id": 1,
  "timestamp_ms": 123456,
  "position_enu_m": {
    "east_m": 10.0,
    "north_m": 20.0,
    "up_m": 5.0
  },
  "velocity_enu_mps": {
    "east_mps": 1.0,
    "north_mps": 0.5,
    "up_mps": 0.0
  }
}
```

### 4.3 字段定义

|JSON 字段|C++ 来源|单位|状态|
|---|---|---|---|
|uav_id|core::UavState::uav_id|无|已确认|
|timestamp_ms|core::UavState::timestamp_ms|ms|已确认|
|position_enu_m.east_m|core::Position3D::east_m|m|已确认|
|position_enu_m.north_m|core::Position3D::north_m|m|已确认|
|position_enu_m.up_m|core::Position3D::up_m|m|已确认|
|velocity_enu_mps.east_mps|core::Velocity3D::east_mps|m/s|已确认|
|velocity_enu_mps.north_mps|core::Velocity3D::north_mps|m/s|已确认|
|velocity_enu_mps.up_mps|core::Velocity3D::up_mps|m/s|已确认|
|target_enu_m|monitoring::UAVStatus::target_position|m|仅在有效 AvoidanceCommand 存在时可用；当前语义为基于 desired_velocity 的 1 s 预测点；不可用时输出 null|
|mission_mode|当前无真实生产数据来源|无|REALTIME 当前固定输出 "UNKNOWN"；不得从 UAVStatus::mode 猜测任务状态|
|planner|monitoring::UAVStatus::planner|无|已确认；未知时输出 "UNKNOWN"|
|avoidance_active|monitoring::UAVStatus::avoidance_active|bool / null|REALTIME/DEMO 有真实来源时输出 bool；旧 20 列 CSV Replay 无该字段时输出 null，不得推断|
|risk_level|monitoring::UAVStatus::risk_level|enum|已确认；输出 "NONE" / "WARNING" / "CRITICAL"|
|tcpa_s|monitoring::UAVStatus::tcpa_s|s|活动告警存在时可用；无有效值时输出 null|
|dcpa_m|monitoring::UAVStatus::dcpa_m|m|来源为 CollisionAlert::dcpa_3d_m；无有效值时输出 null|
|minimum_separation_m|monitoring::UAVStatus::min_separation_m|m|REALTIME 当前无真实赋值来源；输出 null|
|state_age_ms|monitoring::UAVStatus::state_age_ms|ms|已确认|
|communication_health|无 per-UAV 真实来源|无|当前输出 "UNKNOWN"|

## 5. Collision Alert 对象

### 5.1 数据来源

来源：
multi_uav::core::CollisionAlert

网关只读取已有冲突计算结果。
前端不重新计算：
TCPA；
DCPA；
最小距离。

### 5.2 字段定义

|JSON 字段|C++ 来源|单位|状态|
|---|---|---|---|
|self_uav_id|CollisionAlert::self_id|无|已确认|
|peer_uav_id|CollisionAlert::peer_id|无|已确认|
|sequence_number|CollisionAlert::sequence_number|无|已确认|
|alert_timestamp_ms|CollisionAlert::alert_timestamp_ms|ms|已确认|
|active|CollisionAlert::active|bool|已确认|
|risk_level|CollisionRiskLevel|enum|已确认|
|tcpa_s|CollisionAlert::tcpa_s|s|已确认|
|dcpa_3d_m|CollisionAlert::dcpa_3d_m|m|已确认|
|horizontal_separation_m|CollisionAlert::horizontal_separation_m|m|已确认|
|vertical_separation_m|CollisionAlert::vertical_separation_m|m|已确认|

## 6. 避障状态对象

数据来源：
multi_uav::core::AvoidanceCommand

|JSON 字段|C++ 来源|状态|
|---|---|---|
|uav_id|AvoidanceCommand::uav_id|已确认|
|timestamp_ms|AvoidanceCommand::timestamp_ms|已确认|
|avoidance_active|AvoidanceCommand::active|已确认|
|desired_velocity_enu_mps|AvoidanceCommand::desired_velocity|已确认|

## 7. 字段状态说明

### 7.1 当前已输出字段

由 JsonSnapshotSerializer 输出。

### 7.2 后端已有字段及当前输出策略

|字段|来源|状态|
|---|---|---|
|target_enu_m|UAVStatus::target_position|可输出；无有效 command 时为 null|
|planner|UAVStatus::planner|可输出；未知时为 "UNKNOWN"|
|mission_mode|当前无真实生产数据来源|REALTIME 输出 "UNKNOWN"；UAVStatus::mode 不作为任务状态依据|
|risk_level|UAVStatus::risk_level|可输出|
|min_separation_m|UAVStatus::min_separation_m|REALTIME source unavailable; output null|
|communication_health (per-UAV)|无|UNKNOWN|

### 7.3 UNKNOWN 字段

只有没有任何代码来源的字段才标记 UNKNOWN。

### 7.4 JSON 缺失值策略

数值或对象数据有字段定义但当前无有效真实值时：

- JSON 输出 `null`；
- 不输出 C++ 内部 sentinel，例如 `-1.0`、`-999.0`。

枚举或状态无法确认时：

- JSON 输出 `"UNKNOWN"`。

字段不得因为当前无数据而从 JSON 对象中静默省略。

## 8. 数据模式

JSON 必须包含：

```json
{
  "data_mode": "REALTIME"
}
```

JSON 枚举表示：

- `FrontendDataMode::REALTIME` -> `"REALTIME"`
- `FrontendDataMode::REPLAY` -> `"REPLAY"`
- `FrontendDataMode::DEMO` -> `"DEMO"`

|模式|描述|
|---|---|
|REALTIME|实时监控数据|
|REPLAY|CSV 回放数据|
|DEMO|确定性演示数据|

要求：
三种模式必须明确区分；
不允许混合真实数据和演示数据；
DEMO 数据必须显式标记。
## 9. 数据过期规则

实时数据必须支持状态年龄判断。
当数据超过有效时间：
必须标记：
STALE
不能继续显示为正常实时数据。

## 10. PR1 边界

本数据契约属于前端 PR1：只读可视化数据网关。

本 PR 不包含：
React/Vue 页面；
Three.js 三维场景；
UI 视觉设计；
动画效果；
飞控按钮；
实机控制；
DDS 修改。

后续三维展示属于独立 PR。

## 实现状态

|功能|状态|
|-|-|
|FrontendSnapshot|部分完成|
|JSON序列化|部分完成|
|实时数据转换|未完成|
|CSV回放|未实现|
|DEMO模式|未实现|
|HTTP/WebSocket|未实现|
|测试覆盖|部分完成|
