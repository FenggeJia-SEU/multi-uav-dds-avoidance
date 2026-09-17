# 多无人机冲突检测模块说明与延迟补偿评估

- 文档版本：V1.0
- 更新时间：2026-09-17
- 模块负责人：冲突检测与系统集成
- 当前状态：检测核心、DDS 状态摄取、告警生命周期、通信健康策略与端到端测试均已接入

## 1. 模块目的

冲突检测模块根据多架无人机的最新运动状态，计算本机与其他无人机之间的：

- 到达最近点所需时间（TCPA）；
- 最近点三维距离（DCPA）；
- 最近点水平间隔；
- 最近点垂直间隔；
- 是否满足冲突判定条件。

模块本身不依赖 ZRDDS 自动生成代码，也不直接创建 DDS DataReader 或 DataWriter。通信模块只需将收到的 `UAV_STATE` DDS 数据转换为内部 `UavState`，再写入状态缓存即可。

## 2. 当前处理链路

```text
UAV_STATE / 仿真输入
        |
        v
数值合法性检查
        |
        v
重复、乱序状态检查
        |
        v
线程安全 UavStateCache
        |
        v
同一时刻的原子状态快照
        |
        v
Fresh / Stale / FutureTimestamp 分类
        |
        v
恒速时间对齐
        |
        v
多无人机 CPA 冲突检测
        |
        v
PeerConflictEvaluation
（原始时间戳 + 对齐状态 + ConflictResult）
        |
        +----------------------+
        |                      |
        v                      v
避障模块输入              COLLISION_ALERT转换
```

## 3. 主要代码

| 文件或类型 | 作用 |
|---|---|
| `include/multi_uav/core/Types.hpp` | 定义位置、速度、无人机状态和冲突结果等公共类型 |
| `CpaConflictDetector` | 计算两架无人机的 TCPA、DCPA 和冲突结果 |
| `UavStateCache` | 保存每架无人机的最新状态，处理重复、乱序、新鲜度和并发访问 |
| `UavStateValidation.hpp` | 检查状态编号、时间戳、位置和速度是否有效 |
| `ConstantVelocityStateProjector` | 将不同来源时刻的状态投影到统一检测时刻 |
| `ConflictDetectionService` | 从原子状态快照中批量检测，并输出统一时间基准的本机状态和对方检测结果 |
| `PeerConflictEvaluation` | 将对方原始来源时间戳、对齐后的状态和对应`ConflictResult`绑定输出 |

## 4. 坐标、单位和时间约定

内部算法统一使用局部 ENU 坐标系：

- `east_m`：向东为正，单位为米；
- `north_m`：向北为正，单位为米；
- `up_m`：向上为正，单位为米；
- 速度单位：米每秒；
- 状态时间戳单位：毫秒；
- TCPA 单位：秒；
- DCPA 和安全间隔单位：米。

GPS 经纬度、高度或飞控坐标必须先转换到同一局部 ENU 坐标系，再进入冲突检测模块。

## 5. CPA 检测方法

设本机状态为 `self`，对方状态为 `peer`。

相对位置为：

```text
r = peer.position - self.position
```

相对速度为：

```text
v = peer.velocity - self.velocity
```

理论最近接近时间为：

```text
tcpa = -(r · v) / |v|²
```

检测器将 TCPA 限制在：

```text
[0, lookahead_time_s]
```

最近点相对位置为：

```text
r_cpa = r + v * tcpa
```

然后计算：

```text
horizontal_separation = sqrt(east² + north²)
vertical_separation   = abs(up)
dcpa_3d               = sqrt(east² + north² + up²)
```

当以下两个条件同时满足时判定为冲突：

```text
horizontal_separation <= horizontal_threshold_m
vertical_separation   <= vertical_threshold_m
```

## 6. 默认检测参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `lookahead_time_s` | 30 s | 最大预测时间 |
| `horizontal_threshold_m` | 20 m | 水平安全间隔阈值 |
| `vertical_threshold_m` | 10 m | 垂直安全间隔阈值 |
| `relative_speed_epsilon` | `1.0e-9 m/s` | 判断相对速度是否接近零的阈值 |

所有配置值必须是有限且非负的数。相对速度平方与阈值平方比较，以保持单位一致。

## 7. 状态写入规则

状态写入 `UavStateCache` 时可能返回：

| 状态 | 含义 | 是否修改缓存 |
|---|---|---:|
| `InvalidState` | 编号、位置、速度或时间戳不合法 | 否 |
| `Inserted` | 首次收到该无人机状态 | 是 |
| `Updated` | 收到时间戳更新的状态 | 是 |
| `Duplicate` | 时间戳与缓存值相同 | 否 |
| `OutOfOrder` | 时间戳早于缓存值 | 否 |

只有 `Inserted` 和 `Updated` 会改变缓存。

## 8. 状态新鲜度规则

读取状态时可能返回：

| 状态 | 含义 |
|---|---|
| `Fresh` | 状态存在、未过期且时间戳不晚于检测时刻 |
| `NotFound` | 缓存中不存在该无人机 |
| `Stale` | 状态年龄超过最大允许值 |
| `FutureTimestamp` | 状态时间戳晚于检测时刻 |

默认最大状态年龄为：

```text
max_state_age_ms = 1000 ms
```

边界规则为：

- 状态年龄小于或等于 1000 ms：`Fresh`；
- 状态年龄大于 1000 ms：`Stale`。

`Stale`、`FutureTimestamp` 和非法状态都不得进入 CPA 计算。

## 9. 线程安全和原子快照

`UavStateCache` 使用互斥锁保护内部状态容器。以下操作均受到同步保护：

- 状态写入；
- 单架无人机读取；
- 查询是否存在；
- 查询缓存大小；
- 查询已知无人机编号；
- 创建状态快照。

批量冲突检测使用一次原子快照，而不是在遍历期间多次独立读取缓存。这样可以保证：

- 同一次检测周期中的所有状态来自同一缓存版本；
- 并发写入不会使一个检测周期混合新旧状态；
- 快照返回后保持不变；
- 无人机编号按升序输出，便于稳定测试和日志分析。

## 10. 状态时间对齐

DDS 消息可能因网络延迟在不同时间到达。即使两条状态都属于 `Fresh`，其来源时间戳也可能不同。

为避免直接比较不同时刻的位置，模块采用恒速模型，将状态投影到当前检测时刻：

```text
delta_t_s = (target_timestamp_ms - state.timestamp_ms) / 1000.0

projected_position = original_position + velocity * delta_t_s
```

投影后的状态：

- 无人机编号保持不变；
- 速度保持不变；
- 位置更新到目标时刻；
- 时间戳更新为目标时刻。

若目标时刻早于状态来源时间，投影会被拒绝。

### 10.1 检测结果与对齐状态绑定

`ConflictDetectionService`返回以下统一时间基准信息：

- `evaluation_timestamp_ms`：本次检测周期的统一时刻；
- `self_source_timestamp_ms`：本机状态的原始来源时间；
- `aligned_self_state`：投影到检测时刻的本机状态；
- `PeerConflictEvaluation.peer_source_timestamp_ms`：
  对方状态的原始来源时间；
- `PeerConflictEvaluation.aligned_peer_state`：
  投影到检测时刻的对方状态；
- `PeerConflictEvaluation.conflict_result`：
  使用上述本机和对方对齐状态计算得到的冲突结果。

`aligned_peer_state`和`conflict_result`属于不可拆分的同一次检测输出。
避障模块不得在收到`conflict_result`后重新读取`UavStateCache`，
否则可能混用不同状态快照或不同时间基准的数据。

对方状态年龄应通过以下方式计算：

```text
state_age_s =
    (evaluation_timestamp_ms - peer_source_timestamp_ms) / 1000.0
```

不得使用`aligned_peer_state.timestamp_ms`计算消息年龄，
因为对齐后的时间戳已经等于`evaluation_timestamp_ms`。

## 11. 对称时延补偿评估

### 11.1 场景设置

两架无人机沿东西方向相向飞行：

- 初始水平距离：200 m；
- 本机速度：`+10 m/s`；
- 对方速度：`-10 m/s`；
- 无网络时延时，理论 TCPA：10 s；
- 两架无人机状态具有相同延迟。

### 11.2 实验结果

| 延迟 | 未补偿 TCPA | 补偿后 TCPA | 未补偿误差 | 补偿后误差 | 状态 |
|---:|---:|---:|---:|---:|---|
| 0 ms | 10.000 s | 10.000 s | 0.000 s | 0.000 s | Fresh |
| 100 ms | 10.100 s | 10.000 s | 0.100 s | 0.000 s | Fresh |
| 300 ms | 10.300 s | 10.000 s | 0.300 s | 0.000 s | Fresh |
| 500 ms | 10.500 s | 10.000 s | 0.500 s | 0.000 s | Fresh |
| 800 ms | 10.800 s | 10.000 s | 0.800 s | 0.000 s | Fresh |
| 1000 ms | 11.000 s | 10.000 s | 1.000 s | 0.000 s | Fresh |
| 1001 ms | 11.001 s | 不计算 | 1.001 s | 不计算 | Stale |

### 11.3 结论

- 未补偿 TCPA 误差随时延线性增加；
- 在恒速模型成立且状态仍为 `Fresh` 时，时间投影能够消除该场景中的 TCPA 时延误差；
- 最大状态年龄边界仍可参与计算；
- 超过最大状态年龄的消息被拒绝，不使用过期状态继续预测。

## 12. 非对称时延补偿评估

### 12.1 场景设置

两架无人机执行交叉飞行：

- 本机从 `(0, 0)` 向东飞行；
- 对方从 `(100, -100)` 向北飞行；
- 两架无人机速度均为 10 m/s；
- 理论上在 10 s 后于 `(100, 0)` 相遇；
- 两架无人机状态延迟不同。

### 12.2 实验结果

| 本机延迟 | 对方延迟 | 未补偿 TCPA | 补偿后 TCPA | 未补偿 DCPA | 补偿后 DCPA |
|---:|---:|---:|---:|---:|---:|
| 0 ms | 800 ms | 10.400 s | 10.000 s | 5.657 m | 0.000 m |
| 800 ms | 0 ms | 10.400 s | 10.000 s | 5.657 m | 0.000 m |
| 300 ms | 900 ms | 10.600 s | 10.000 s | 4.243 m | 0.000 m |

### 12.3 结论

- 不同来源时刻的状态直接进入 CPA，会同时产生 TCPA 和 DCPA 偏差；
- 将本机和对方状态投影到统一检测时刻后，三个非对称延迟场景均恢复到理论值；
- 批量检测必须在同一原子快照和同一目标时刻上执行。

## 13. 适用范围和限制

当前延迟补偿基于恒速模型，适用于：

- 状态时间戳准确；
- 各节点时钟已经同步；
- 状态仍在最大允许年龄以内；
- 预测窗口内速度变化较小；
- 所有状态使用同一 ENU 坐标系。

当前评估尚未覆盖：

- 无人机加速、转弯和突变机动；
- 节点间时钟偏差；
- 长时间丢包和连续状态缺失；
- DDS QoS 引起的实际抖动和重传延迟；
- GPS 测量噪声；
- Delay-aware ORCA 等避障层补偿。

因此，当前结果证明的是：在受控恒速场景中，来源时间戳投影能够修正网络时延造成的 CPA 输入不同步问题。它不等同于真实飞行环境中的最终性能保证。

## 14. 自动测试

当前检测模块包含以下测试程序：

1. `cpa_conflict_detector_tests`：CPA 基础、交叉、追越和垂直间隔场景；
2. `uav_state_cache_tests`：插入、更新、重复、乱序和状态新鲜度；
3. `conflict_detection_service_tests`：多无人机批量检测、异常状态跳过、
   对齐状态与冲突结果绑定，以及检测报告快照不可变性；
4. `state_time_alignment_tests`：恒速时间投影；
5. `uav_state_cache_concurrency_tests`：并发读写和并发快照一致性；
6. `detection_robustness_tests`：非法配置、NaN、无穷值、相同编号和量纲检查；
7. `uav_state_snapshot_tests`：快照排序、分类、边界和不可变性；
8. `delay_compensation_evaluation_tests`：0—1001 ms 对称延迟和非对称延迟评估。

测试覆盖：

- 正常冲突和非冲突；
- 预测窗口边界；
- 状态过期边界；
- 时间戳未来和乱序；
- 非法浮点数；
- 并发访问；
- 同一周期状态一致性；
- 延迟补偿前后误差对比；
- 对齐状态与冲突结果的一一绑定；
- 检测报告返回后不受缓存后续更新影响。

## 15. DDS 集成要求

通信模块接入时应满足：

1. DDS 回调只负责数据转换、合法性检查和写入 `UavStateCache`；
2. 不在 DDS 接收回调中执行完整 CPA 批量检测；
3. `UAV_STATE` 必须携带来源时间戳；
4. 所有节点时间戳必须采用统一时基并完成时钟同步；
5. DDS 类型与内部 `UavState` 的单位必须一致；
6. 经纬度等外部坐标必须先转换为局部 ENU；
7. 检测线程按固定周期调用 `ConflictDetectionService::detectAll`；
8. `Stale` 和 `FutureTimestamp` 状态不得进入 CPA；
9. 非法状态应记录日志，不得覆盖缓存中的有效状态；
10. `ConflictResult` 由告警层转换为 `COLLISION_ALERT`；
11. `conflict=false` 的结果仍需保留，以便告警层生成解除消息；
12. DDS QoS 的 Deadline、Lifespan 和 Liveliness 不能替代业务层状态新鲜度检查；
13. 避障模块应使用`report.aligned_self_state`作为本机状态；
14. 每个邻机输入必须同时使用同一个`PeerConflictEvaluation`中的
    `aligned_peer_state`和`conflict_result`；
15. 避障模块不得为了补充状态而重新读取`UavStateCache`；
16. 通信状态年龄应根据`evaluation_timestamp_ms`和
    `peer_source_timestamp_ms`计算。

## 16. 当前完成情况与边界

冲突检测侧已经完成：

- CPA 检测算法；
- 多场景自动测试；
- 时间戳感知状态缓存；
- 多无人机批量检测服务；
- 不同来源时间的恒速对齐；
- 状态缓存线程安全；
- 原子状态快照；
- 非法输入和非法配置防护；
- 对称与非对称网络延迟补偿评估；
- `UAV_STATE` 到内部状态的转换与统一摄取；
- `ConflictResult` 到 `COLLISION_ALERT` 的发布、刷新和解除；
- Deadline、Liveliness、`SYSTEM_STATUS` 与状态年龄的联合健康策略；
- Mock、并发、时间边界、原生 ZRDDS 和检测—避障闭环测试。

仍需按部署环境标定的是状态最大年龄、通信抖动上限和实际安全距离。算法默认值、
软件实验值与实机 profile 不得混用；实机组合以 `RealUavSafetyProfile` 和受版本控制的
部署配置为准。检测结论是基于离散状态与模型假设的风险判断，不构成飞行安全认证。
