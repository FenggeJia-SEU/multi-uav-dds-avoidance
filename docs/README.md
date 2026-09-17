# 项目文档索引

本目录保存系统设计、运行方法和验收边界。第一次接触项目时，建议依次阅读根目录 [`README.md`](../README.md)、通信/检测主线、可视化运行手册，再按需进入实机文档。

## 阅读路线

1. [`communication/CommunicationModule.md`](communication/CommunicationModule.md)：DDS 抽象、八类 Topic、ZRDDS 适配和模块边界。
2. [`detection/DetectionModule.md`](detection/DetectionModule.md)：状态校验、时间对齐、CPA 冲突检测与延迟补偿。
3. [`simulation/SimulationModule.md`](simulation/SimulationModule.md)：确定性运动学、故障注入和命令生命周期。
4. [`visualization/DdsAlgorithmSimulation.md`](visualization/DdsAlgorithmSimulation.md)：C++ 算法经原生 DDS 进入前端的完整实验链路。
5. [`visualization/DefenseRunbook.md`](visualization/DefenseRunbook.md)：答辩演示顺序、证据保存和未完成项口径。

## 通信与检测

| 文档 | 内容 | 类型 |
| --- | --- | --- |
| [CommunicationModule](communication/CommunicationModule.md) | `ICommunication`、Mock/ZRDDS、Topic/IDL/QoS 总览 | 当前设计 |
| [QosValidation](communication/QosValidation.md) | ZRDDS QoS、Deadline、Liveliness 与稳定性实测 | 实验记录 |
| [CollisionAlertContract](communication/CollisionAlertContract.md) | `COLLISION_ALERT` Key、序号和生命周期 | 契约 |
| [DetectionModule](detection/DetectionModule.md) | CPA、缓存、新鲜度、时间对齐和鲁棒性 | 当前设计 |
| [monitoring_progress](detection/monitoring_progress.md) | 监控模块早期重构过程 | 历史记录 |

`monitoring_progress.md` 保留用于说明开发演进，不应作为当前构建、测试数量或前端启动方式的唯一依据。

## 算法、预测与编队

| 文档 | 内容 |
| --- | --- |
| [SimulationModule](simulation/SimulationModule.md) | 仿真分层、调度、故障和测试 |
| [TrajectoryWorldModel](prediction/TrajectoryWorldModel.md) | 有界运动历史模型与预测快照 |
| [PredictionAssistedAvoidance](prediction/PredictionAssistedAvoidance.md) | 预测辅助 ORCA、回退条件与实机边界 |
| [FormationController](formation/FormationController.md) | 测量领机控制、DDS 编队租约与避障融合 |
| [DdsFormationSimulation](visualization/DdsFormationSimulation.md) | 编队切换、穿越避障与恢复实验 |

## 沙盘、视觉与巡检

| 文档 | 内容 |
| --- | --- |
| [EnvironmentMap](environment/EnvironmentMap.md) | `ENVIRONMENT_MAP` 契约与沙盘坐标 |
| [SandTableRoadPatrol](environment/SandTableRoadPatrol.md) | 三机分区巡检与回放 |
| [ObjectDetection](vision/ObjectDetection.md) | `VisionNode`、`OBJECT_DETECTION` 与合成后端 |
| [PerceptionObstacleFusion](vision/PerceptionObstacleFusion.md) | 像素框到 ENU 地面投影、类别语义和 YOLO 接口 |

## 可视化与答辩

| 文档 | 内容 |
| --- | --- |
| [VisualizationGateway](visualization/VisualizationGateway.md) | 只读 HTTP/WebSocket 网关与 schema 1.0 |
| [VisualizationDashboard](visualization/VisualizationDashboard.md) | 3D Dashboard 安装、交互和验证 |
| [DdsObservability](visualization/DdsObservability.md) | DDS Topic、QoS、Deadline/Liveliness 观测 |
| [DdsAlgorithmSimulation](visualization/DdsAlgorithmSimulation.md) | 无避障与多算法原生 DDS 对照 |
| [TrajectoryPrediction](visualization/TrajectoryPrediction.md) | 预测视图、CPA 和误差统计口径 |
| [DefenseExperiments](visualization/DefenseExperiments.md) | 发布故障对照、导出和离线复现 |
| [DefenseRunbook](visualization/DefenseRunbook.md) | 8–12 分钟展示流程和证据清单 |
| [MemberFrontendAdoption](visualization/MemberFrontendAdoption.md) | 场景图层与参考平面等前端成果来源 |

## 实机链路

先阅读 [FanciSwarmThreeUavDeployment](real_uav/FanciSwarmThreeUavDeployment.md)。其余文件按链路分层：

| 阶段 | 文档 |
| --- | --- |
| ROS 2 状态上行 | [Ros2UdpStateUplink](real_uav/Ros2UdpStateUplink.md) |
| Windows UDP → DDS | [RealUavUdpStateBridge](real_uav/RealUavUdpStateBridge.md) |
| Windows 检测与规划 | [RealUavAvoidanceNode](real_uav/RealUavAvoidanceNode.md) |
| DDS 指令校验与转发 | [RealUavUdpCommandEgress](real_uav/RealUavUdpCommandEgress.md)、[RealUavCommandForwarder](real_uav/RealUavCommandForwarder.md) |
| Windows DDS → UDP | [RealUavZrddsUdpCommandSender](real_uav/RealUavZrddsUdpCommandSender.md) |
| Raspberry Pi UDP 接收 | [RealUavUdpCommandReceiverCore](real_uav/RealUavUdpCommandReceiverCore.md)、[RealUavUdpCommandReceiverDryRun](real_uav/RealUavUdpCommandReceiverDryRun.md) |
| UDP → ROS 2 mission | [VendorMissionAdapter](real_uav/VendorMissionAdapter.md) |
| 安全距离 | [RealUavSafetyEnvelope](real_uav/RealUavSafetyEnvelope.md) |

## 证据口径

- **“已实现”**：代码和相应入口已进入仓库。
- **“自动测试通过”**：只对应实际运行过的构建配置与测试集，不能外推到未运行平台。
- **“原生 DDS 验证”**：必须由 Windows + ZRDDS 多进程测试或现场日志支持，Mock 不能替代。
- **“实机验证”**：必须保存设备、配置、时间、提交 SHA、状态/指令链路日志和实际运动证据。
- **“待实机”**：接口或部署脚本已存在，但仓库没有满足对应验收项的物理证据。

文档中的示例值不能覆盖现场配置。实机参数以受版本控制的部署 profile、节点启动输出和当次验收记录为准。
