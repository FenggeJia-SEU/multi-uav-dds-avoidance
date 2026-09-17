# 预测辅助提前避障

本阶段复用 `TrajectoryWorldModel` 的近期历史轨迹，为现有 ORCA 增加一个有界、可回退的
提前决策层。它不是新的飞行安全求解器：预测层只比较左右两个横向偏置候选，最终命令
仍由同一个 ORCA 或 Delay-aware ORCA 依据当前状态和既有安全约束求解。

## 处理链路与责任边界

```text
已通过新鲜度检查的 UAV_STATE
-> TrajectoryWorldModel
-> 未来 0.5--4.0 s 交会筛查
-> 左/右横向偏置候选
-> 原 ORCA / Delay-aware ORCA 重新求解
-> 既有 AVOIDANCE_COMMAND 链路
```

- 每个规划周期先计算一次原算法结果；历史不足、轨迹过期、拟合误差过大或没有预测冲突
  时，原结果保持不变。
- 至少需要 3 个样本和 200 ms 历史；拟合 RMSE 必须不大于 1 m。
- 只评估 500--4000 ms 的预测点。水平距离不大于 4.5 m、垂直距离不大于 1 m 时才进入
  候选比较。
- 候选只改变水平优选速度，不改变高度。只有预测最小间距至少改善 0.05 m 时才采用。
- 模型和所有历史容器继续使用 `TrajectoryWorldModel` 的容量、时间窗口、数值及时间戳边界。
- 类本身不创建 DDS 实体、不发布命令，也不接触摄像头、YOLO、地图或飞控。

## 可复现实验

`algorithm_simulation_node` 新增 `prediction-assisted-orca`，仅用于四个自由空域避障场景；
未评审的编队场景会在启动前拒绝该选项。场景、初始状态、目标、巡航速度、积分步长和
碰撞判据均与普通 ORCA 相同，因此可以按“无避障 -> ORCA -> 预测辅助 ORCA”的顺序做
同条件对照。

终端元数据及前端“本轮数据与对照结果”显示：

- 世界模型就绪规划次数；
- 评估的邻机轨迹数和预测冲突周期数；
- 实际采用提前偏置的次数、首次干预时刻和最大预测提前量。

这些是控制器的决策证据，不是 DDS 送达确认、概率置信度或连续时间安全证明。原生
`algorithm_simulation_native_dds` 会在独立 Domain 85 完成无避障、ORCA、预测辅助 ORCA
和控制器丢失看门狗四轮，并核验预测证据确实来自 C++ 控制器。

## 实机节点的保守接入

`real_uav_avoidance_node` 保持默认 `--trajectory-prediction off`。显式使用
`--trajectory-prediction on` 时，预测层包裹原有 Delay-aware ORCA；节点原先的状态年龄、
DDS Deadline/Liveliness 放大、安全距离下限、感知约束、火警 ABORT 和过期邻机零速度
策略全部保留。预测层不能降低任何现有阈值，也不能绕过最后的 Delay-aware ORCA 求解。

该开关目前只完成软件、Mock 和 Windows 原生 DDS 入口建设，**不代表已经完成模型标定、
外场飞行或飞行安全认证**。连接命令转发器或真实飞控前，仍需单独的系留/隔离场地评审、
参数标定、失联测试和人工接管方案。不得仅因软件验收通过就在真实飞机上开启该开关。

## 自动验证

- `trajectory_world_model_tests`：历史模型数值与边界；
- `prediction_assisted_avoidance_tests`：精确回退、提前干预、预测间距改善、垂直分离和重置；
- `algorithm_simulation_tests`：普通 ORCA 基线、预测辅助可重复性、到达及无碰撞；
- `real_uav_avoidance_node_tests`：默认关闭不变、显式开启后进入预测路径、既有保守停机；
- `visualization_gateway_tests` 与前端 Vitest：能力门控、严格元数据校验、结果展示和 CSV；
- `algorithm_simulation_native_dds`：Windows ZRDDS 多进程端到端证据。

完整合并门禁仍包括 VS2017/v140 Debug 全量构建、全部 CTest、前端全量测试、生产构建
和浏览器人工对照。测试通过只证明当前软件配置下的回归结果。
