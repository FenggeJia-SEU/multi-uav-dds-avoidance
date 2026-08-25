# COLLISION_ALERT通信合同

- 文档版本：V0.2
- 更新时间：2026-08-25
- Topic名称：`COLLISION_ALERT`
- 业务负责人：冲突检测与系统集成
- IDL及DDS适配负责人：通信模块
- 当前状态：已根据通信模块审核意见修订，等待正式IDL实现

## 1. 目的

`COLLISION_ALERT`用于传递两架无人机之间的冲突检测结果。

冲突检测模块根据最新的`UAV_STATE`计算TCPA、DCPA、
水平间隔和垂直间隔，并将业务结果转换为告警消息。

该Topic的主要消费者包括：

- 避障决策模块；
- 状态监控与可视化模块；
- 任务控制模块；
- 日志与实验评估模块。

## 2. 模块边界

### 冲突检测模块负责

- 校验无人机状态是否Fresh；
- 计算TCPA和DCPA；
- 判断是否满足冲突条件；
- 生成告警业务字段；
- 管理告警序号和告警生命周期。

### 通信模块负责

- 编写正式IDL；
- 使用`zrddsgen`生成类型支持代码；
- 创建Topic、DataWriter和DataReader；
- 配置Reliability、History、Deadline、Lifespan和Liveliness；
- 完成内部C++结构与DDS结构之间的转换。

### 避障模块负责

- 消费有效的冲突告警；
- 根据冲突对象和风险指标生成避障指令；
- 不重复计算CPA/TCPA/DCPA；
- 不直接创建`COLLISION_ALERT`的DDS读写器。

## 3. Topic定义

| 项目 | 约定 |
|---|---|
| Topic名称 | `COLLISION_ALERT` |
| 发布者 | 每架无人机的冲突检测节点 |
| 订阅者 | 避障、监控、任务控制节点 |
| DDS实例Key | `self_id + peer_id` |
| 时间单位 | 毫秒或秒，按字段后缀区分 |
| 距离单位 | 米 |
| 坐标约定 | 与`UAV_STATE`保持局部ENU坐标系 |
| 时间基准 | 所有`*_timestamp_ms`使用全组统一的同步时钟，不使用进程启动后的相对时间 |
所有毫秒时间戳必须使用相同时间基准，例如同步后的任务时间或Unix时间。
如果不同无人机使用各自的进程启动时间，`UavStateCache`将无法正确判断
Stale和FutureTimestamp。

## 4. 字段定义

| 字段 | 建议类型 | 单位 | 必选 | 说明 |
|---|---|---:|---:|---|
| `self_id` | `uint32` | - | 是 | 发布告警的本机编号，DDS Key之一 |
| `peer_id` | `uint32` | - | 是 | 冲突对象编号，DDS Key之一 |
| `sequence_number` | `uint64` | - | 是 | 当前告警实例的单调递增序号 |
| `alert_timestamp_ms` | `uint64` | ms | 是 | 告警生成时间 |
| `self_state_timestamp_ms` | `uint64` | ms | 是 | 本机状态的来源时间 |
| `peer_state_timestamp_ms` | `uint64` | ms | 是 | 对方状态的来源时间 |
| `active` | `boolean` | - | 是 | 当前冲突是否仍然存在 |
| `risk_level` | `CollisionRiskLevel` | - | 是 | 正式风险等级枚举 |
| `tcpa_s` | `double` | s | 是 | 到达最近点所需时间 |
| `dcpa_3d_m` | `double` | m | 是 | 最近点三维距离 |
| `horizontal_separation_m` | `double` | m | 是 | 最近点水平间隔 |
| `vertical_separation_m` | `double` | m | 是 | 最近点垂直间隔 |

### 4.1 risk_level正式IDL类型

`risk_level`在正式IDL中统一使用以下枚举类型：

```idl
enum CollisionRiskLevel
{
    COLLISION_RISK_NONE,
    COLLISION_RISK_WARNING,
    COLLISION_RISK_CRITICAL
};
```

各枚举成员含义如下：

| IDL枚举成员 | 业务含义 |
|---|---|
| `COLLISION_RISK_NONE` | 当前无冲突，通常与`active=false`同时使用 |
| `COLLISION_RISK_WARNING` | 已满足冲突条件，但尚未进入紧急处置时间 |
| `COLLISION_RISK_CRITICAL` | 已满足冲突条件，且TCPA进入紧急阈值 |

通信模块编写正式IDL和转换代码时必须使用该类型及枚举成员，
不得自行定义其他风险等级名称或数值。


## 5. DDS实例Key

`COLLISION_ALERT`使用以下两个字段组成DDS复合Key：

- `self_id`；
- `peer_id`。

每一个：

`(self_id, peer_id)`

组合代表一个独立的冲突告警实例。

例如：

`self_id=1, peer_id=2`

表示由UAV 1的冲突检测节点发布、针对UAV 2的冲突告警。

### 5.1 Key字段规则

Key字段必须满足：

- `self_id`表示告警发布节点所属的本机；
- `peer_id`表示本机检测到的冲突对象；
- `self_id`不能等于`peer_id`；
- 两个字段必须使用稳定且全局一致的无人机编号；
- 无人机编号在同一次任务运行期间不能改变；
- `sequence_number`不能作为Key；
- 时间戳不能作为Key；
- `active`和`risk_level`不能作为Key。

### 5.2 分布式节点中的实例关系

在每架无人机都运行独立冲突检测节点的模式下，可能同时存在：

`(self_id=1, peer_id=2)`

和：

`(self_id=2, peer_id=1)`

这两个实例分别表示：

- UAV 1对UAV 2的冲突判断；
- UAV 2对UAV 1的冲突判断。

它们属于两个不同的DDS实例，不应被通信模块或订阅者直接当成重复消息。

如果两个节点使用的状态时间、状态新鲜度或检测周期不同，
两个实例的TCPA和DCPA可能存在小范围差异，这是分布式检测的正常现象。

每架无人机的避障模块默认只消费：

`self_id=本机编号`

的告警。

例如，UAV 1的避障模块处理`(1,2)`，不重复处理`(2,1)`，
避免同一冲突在本机被执行两次。

### 5.3 同一无人机对的生命周期

对于同一个：

`(self_id, peer_id)`

实例，冲突产生、持续和解除都使用相同的Key。

例如，UAV 1与UAV 2发生冲突时发布：

- `self_id=1`；
- `peer_id=2`；
- `active=true`。

冲突解除后仍然使用：

- `self_id=1`；
- `peer_id=2`；
- `active=false`。

解除告警不能通过更换Key或创建新的告警实例实现。

### 5.4 Key与序号的区别

Key用于确定“这是哪一对无人机的告警”，
`sequence_number`用于确定“这是该告警实例的第几次更新”。

因此：

- Key在同一告警实例生命周期中保持不变；
- `sequence_number`在同一发布者会话内随每次发布递增；
- 相同Key、相同序号表示重复消息；
- 相同Key、较小序号表示乱序消息；
- 相同Key、较大序号表示新的告警更新。

### 5.5 非法Key处理

出现以下情况时，不应生成或发布`COLLISION_ALERT`：

- `self_id=0`且系统约定0为无效编号；
- `peer_id=0`且系统约定0为无效编号；
- `self_id=peer_id`；
- 无法确认状态所属无人机；
- 无人机编号在任务运行过程中发生变化。

检测到非法Key时，应记录错误日志，但不得将其传递给避障模块。

## 6. 告警生命周期

### 6.1 新冲突

当某一对无人机首次满足冲突条件时：

- `active=true`；
- `risk_level=COLLISION_RISK_WARNING`或
  `COLLISION_RISK_CRITICAL`；
- `sequence_number`按照第8节规则初始化为`0`或继续递增；
- 发布新的`COLLISION_ALERT`消息。

### 6.2 冲突持续

冲突持续期间，检测模块应根据最新状态持续更新：

- `sequence_number`；
- `alert_timestamp_ms`；
- `self_state_timestamp_ms`；
- `peer_state_timestamp_ms`；
- `risk_level`；
- `tcpa_s`；
- `dcpa_3d_m`；
- 水平间隔和垂直间隔。

### 6.3 冲突解除

当之前处于冲突状态的无人机对不再满足冲突条件时，
必须发布一条解除消息：

- `active=false`；
- `risk_level=COLLISION_RISK_NONE`；
- `sequence_number`继续递增。

不能只停止发布，否则订阅者无法区分“冲突解除”和“发布节点失联”。

解除消息中的TCPA、DCPA、水平间隔和垂直间隔，
应使用最后一次有效状态计算得到的当前结果，不得填入未初始化值或NaN。

如果冲突状态无法继续计算的原因是状态过期、通信中断或发布节点失联，
不得直接发布`active=false`，因为这不代表冲突已经解除。

## 7. 风险等级

风险等级正式定义如下：

| 等级 | 含义 |
|---|---|
| `COLLISION_RISK_NONE` | 当前无冲突，通常与`active=false`同时出现 |
| `COLLISION_RISK_WARNING` | 已满足冲突条件，但尚未进入紧急处置时间 |
| `COLLISION_RISK_CRITICAL` | 已满足冲突条件，且TCPA小于或等于紧急阈值 |

紧急TCPA阈值应由配置文件提供，例如：

`critical_tcpa_s`

该阈值不应写死在IDL中。

风险等级需要满足以下一致性要求：

- `active=false`时，`risk_level`必须为
  `COLLISION_RISK_NONE`；
- `active=true`时，`risk_level`不能为
  `COLLISION_RISK_NONE`；
- `tcpa_s`小于或等于`critical_tcpa_s`时，
  `risk_level`为`COLLISION_RISK_CRITICAL`；
- 其余已确认冲突状态的`risk_level`为
  `COLLISION_RISK_WARNING`。

## 8. 序号与乱序处理

`sequence_number`针对每个：

`(self_id, peer_id)`

告警实例单独递增。

订阅者收到消息后：

- 序号大于已接收序号：接受；
- 序号等于已接收序号：视为重复；
- 序号小于已接收序号：视为乱序；

`alert_timestamp_ms`用于辅助判断告警时间，不能完全替代
`sequence_number`。

### 8.1 初始序号与发布者重启

`sequence_number`针对每个：

`(self_id, peer_id)`

实例，在单次发布者会话中独立维护。

序号规则如下：

- 每个告警实例在新的发布者会话中从`0`开始；
- 同一发布者会话中，每次发布后序号递增；
- 同一发布者会话中禁止主动重置或回退序号；
- 发布进程重启或DataWriter重新创建后，视为新的发布者会话；
- 新发布者会话中的序号允许重新从`0`开始。

发布者会话应通过DDS的PublicationHandle、DataWriter标识，
或ZRDDS提供的等价发布者身份进行区分。

订阅者应按以下方式处理：

1. 在同一发布者会话中，较大序号为新消息，相同序号为重复消息，
   较小序号为乱序消息；
2. 检测到Liveliness丢失时，应将对应发布者标记为失联，
   但不得直接将活动告警改为解除状态，也不得仅凭Liveliness丢失
   清除原有序号记录；
3. 如果同一个DataWriter恢复Liveliness，仍然属于原发布者会话，
   `sequence_number`必须继续递增，订阅者不得重新建立序号基准；
4. 只有检测到新的PublicationHandle、新的DataWriter身份，
   或能够明确确认发布进程已经重启时，才建立新的发布者会话；
5. 新发布者会话收到的第一条消息用于建立新的序号基准，
   即使其序号小于旧会话的最后序号，也不得判定为乱序；
6. 旧发布者会话延迟到达的消息不得覆盖新会话中的告警状态；
7. 如果没有检测到发布者会话变化，较小序号仍然按乱序消息处理。

`alert_timestamp_ms`只能用于辅助判断消息时间，
不能单独替代发布者会话身份和`sequence_number`。

## 9. ConflictResult字段映射

| 内部算法字段 | COLLISION_ALERT字段 |
|---|---|
| `ConflictResult.self_id` | `self_id` |
| `ConflictResult.peer_id` | `peer_id` |
| `ConflictResult.conflict` | `active` |
| `ConflictResult.tcpa_s` | `tcpa_s` |
| `ConflictResult.dcpa_3d_m` | `dcpa_3d_m` |
| `ConflictResult.horizontal_separation_m` | `horizontal_separation_m` |
| `ConflictResult.vertical_separation_m` | `vertical_separation_m` |

以下字段由告警发布层补充：

- `sequence_number`；
- `alert_timestamp_ms`；
- `self_state_timestamp_ms`；
- `peer_state_timestamp_ms`；
- `risk_level`。

`ConflictResult`继续作为内部算法输出，不直接承担DDS消息的生命周期、
序号管理和风险等级管理。

## 10. 状态有效性要求

生成冲突告警前，本机和对方状态都必须通过
`UavStateCache`检查。

以下缓存读取结果不得进入CPA计算：

- `NotFound`：状态不存在；
- `Stale`：状态已经过期；
- `FutureTimestamp`：状态时间戳位于未来。

新收到的重复状态和乱序状态不得覆盖缓存中的最新状态。
如果缓存中原有状态仍然为`Fresh`，仍可使用该最新有效状态进行CPA计算。

只有读取结果为`StateReadStatus::Fresh`的状态才能用于冲突检测。

若冲突持续期间任一无人机状态变为Stale：

- 不得继续使用旧状态更新CPA；
- 应记录状态过期事件；
- 应结合Deadline或Liveliness判断通信异常；
- 不应直接将状态过期等同于“冲突解除”；
- 不应直接发布基于过期状态计算的新告警；
- 已存在的告警应等待通信状态判断或状态恢复。

## 11. QoS业务要求

具体QoS参数由通信模块实现，但应满足以下业务要求：

- 告警必须使用可靠传输；
- History使用`KEEP_LAST`，不使用`KEEP_ALL`；
- 告警数据应设置合理Lifespan，避免旧告警长期有效；
- 使用Deadline监测告警更新超时；
- 使用Liveliness区分冲突解除和发布节点失联；
- 冲突持续期间应周期性更新告警；
- 解除消息应具有与活动告警相同的可靠性；
- QoS配置不得改变本合同定义的字段语义。

### 11.1 合同级最低QoS约束

`COLLISION_ALERT`的Publisher和Subscriber必须在各自适用的
QoS策略上满足以下最低约束：

| QoS策略 | 最低约束 |
|---|---|
| Reliability | 必须使用`RELIABLE` |
| History | 必须使用`KEEP_LAST`，History Depth不得小于1 |
| Lifespan | 必须设置有限且大于0的有效期，防止旧告警长期生效 |
| Deadline | 必须设置有限且大于0的周期，用于监测持续告警更新超时 |
| Liveliness | 必须启用，Lease Duration必须有限，用于检测发布节点失联 |
| Compatibility | DataWriter和DataReader的QoS必须兼容 |

其中：

- `RELIABLE`和`KEEP_LAST`属于不可降低的合同级要求；
- Deadline应结合告警发布周期和允许的通信抖动设置；
- Lifespan应保证旧告警在失去业务价值后被淘汰；
- Liveliness至少使用能够检测发布节点失联的模式；
- History Depth、Deadline周期、Lifespan时长、
  Liveliness类型和Lease Duration的具体数值，
  由通信模块在`dds/qos`配置中根据系统频率和实验结果确定；
- QoS超时或Liveliness丢失表示通信状态异常，
  不得直接等同于`active=false`的冲突解除消息。

建议通信模块重点验证：

| QoS策略 | 需要验证的业务问题 |
|---|---|
| Reliability | 告警和解除消息是否可靠送达 |
| KEEP_LAST | 高频更新时是否只保留最新告警 |
| Deadline | 告警是否长时间未更新 |
| Lifespan | 旧告警是否被及时淘汰 |
| Liveliness | 发布节点是否仍然在线 |

具体数值由通信模块结合系统频率进行实验后确定，不在本合同中写死。

## 12. 验收标准

`COLLISION_ALERT`完成实现后，至少验证以下内容：

1. 新冲突能够产生`active=true`告警；
2. 冲突持续时`sequence_number`单调递增；
3. 重复告警能够被识别；
4. 乱序告警能够被拒绝；
5. 冲突解除时产生`active=false`消息；
6. `active=false`时风险等级为`COLLISION_RISK_NONE`；
7. Stale状态不进入CPA计算；
8. 未来时间戳状态不进入CPA计算；
9. 两个不同无人机对不会混用DDS实例；
10. `(1,2)`和`(2,1)`能够作为两个独立实例存在；
11. 避障模块能够读取告警但不重复计算CPA；
12. 可视化模块能够区分`COLLISION_RISK_WARNING`和
    `COLLISION_RISK_CRITICAL`；
13. 发布节点失联不会被误判为冲突解除；
14. 告警解除消息不会被旧的活动告警覆盖；
15. ZRDDS Publisher和Subscriber能够正确传输全部字段；
16. 全部时间戳使用一致的时间基准；
17. 避障节点只消费`self_id`等于本机编号的告警；
18. 新DataWriter会话从`sequence_number=0`开始时，
    订阅者能够建立新的序号基准；
19. 同一DataWriter仅恢复Liveliness时，
    订阅者不会错误地清除原有序号记录；
20. `COLLISION_ALERT`实际QoS满足`RELIABLE`、`KEEP_LAST`
    以及有限Deadline、Lifespan和Liveliness租约要求。
