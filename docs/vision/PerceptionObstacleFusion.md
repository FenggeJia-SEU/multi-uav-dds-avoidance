# 目标识别环境融合与避障

## 数据闭环

本阶段复用已有 `OBJECT_DETECTION`，不新增 DDS Topic，也不把图像归一化坐标直接传给规划器：

1. `VisionNode` 发布一帧完整检测；空结果也有明确空帧。
2. 通信层按 `source_id + frame_id` 原子重组。
3. `PerceptionObstacleFusion` 只接受与 `source_id` 相同、未超前且年龄不超过 600 ms 的 `UAV_STATE`。
4. 向下相机模型把图像上方映射为物理北 `+north`、图像右侧映射为物理东 `+east`；配置航向角后再旋转到 ENU。
5. 检测框按相机视场角和飞行高度换算为短时圆形地面障碍。`range_m` 存在时用于物理尺寸尺度，不改变可靠的地面交点约束。
6. `PerceptionObstacleAvoidance` 在原有多机/编队规划结果之后检查预测水平航段，选取最小的安全转向；无法找到安全航向时水平停车。垂直速度保持原值。
7. 空帧立即清除该来源的障碍；`now == valid_until_ms` 时障碍失效。旧帧、不完整帧、低置信度和无位姿输入都不会生成新障碍。

因此原有 APF、VO、RVO、ORCA、Delay-aware ORCA、编队控制和道路规划都不需要认识相机类型。融合层是可选后置约束，关闭后输出与合并前相同。

## 沙盘演示边界

`sand_table_patrol_simulation --synthetic-perception` 用于无摄像头验收。三架软件无人机按东西、南北、东北—西南方向扫描整个沙盘，分别识别八个独立油罐目标、树木、楼房和一处按运行种子选择的火情。沙盘地物位于飞行高度下方，不进入避障；三机首段航线在中心交会并只规避另外两架无人机。任一节点发现 class 5 火情后广播 `MISSION_COMMAND/ABORT`，三机停止巡检但继续发布在线零速度状态。

`sand_table_patrol_launcher.py` 默认开启该开关。直接运行巡检可执行程序但不带开关时，保持上一版纯道路/同伴避障行为。

前端快照的可选 `perception_obstacles` 数组保持 `schema_version: 1.0`。油罐、树木、楼房和火情使用橙、绿、蓝、红三维识别框；左侧无人机状态卡只显示该 `source_id` 当前帧的类别，检测帧过期后恢复“扫描中”，不会累计历史类别。完整计划航线和观测连线不再绘制，只保留实际巡检轨迹。任务开始时的动态火焰、光晕和烟雾是仿真场景真值；识别框仍只来自 `OBJECT_DETECTION`，两者不能混同。

## 实机 YOLO 接入

本 PR 提供真实推理通路，但没有随仓库捆绑模型权重：

- `real_uav/yolo_object_detection_sender.py` 在相机端加载本地 Ultralytics YOLO `.pt`/`.onnx` 模型，支持摄像头编号、视频和 RTSP，使用流式推理读取归一化 `xywhn`、类别与置信度；
- `real_uav_yolo_zrdds_bridge.exe` 仅接受指定树莓派 IPv4 单播，校验身份、帧序、采集时间和框范围后发布 `OBJECT_DETECTION`；
- `RealUavAvoidanceNode` 消费 `OBJECT_DETECTION`，在 Delay-aware ORCA 前加入障碍约束，并强制真实场景感知净距不低于现有 1.0 m 安全下限；
- 稳定类别协议区分飞行障碍与地物：class 1 才进入上述约束，class 2/3/4 只形成识别记录，class 5 触发广播任务中止和本机零速度；
- 推理链和命令链解耦，YOLO 进程没有飞控写权限。

发送器在取得下一帧并执行推理之前记录时间，使推理耗时计入检测年龄，不会把处理较慢的旧画面伪装成刚采集的数据。三机部署时，每架相机必须使用对应 UAV 的唯一 `source_id`；若三个桥接进程位于同一 Windows 主机，应分别使用不同监听端口，并让三台发送端逐一对应，不能共享身份或端口。

相机端示例（需要先安装 `ultralytics`，并使用自己训练/审核的本地权重）：

```bash
python3 real_uav/yolo_object_detection_sender.py \
  --source-id 3 --model /opt/models/sand_table_best.pt --source 0 \
  --destination-address 192.168.1.20 --destination-port 15011 \
  --confidence 0.55 --classes 0,1,2,3 \
  --class-map 0:2,1:3,2:4,3:5
```

Windows DDS 侧示例：

```powershell
& "$BuildDir\Debug\real_uav_yolo_zrdds_bridge.exe" `
  --source-id 3 --trusted-sender 192.168.1.31 `
  --listen-address 0.0.0.0 --listen-port 15011 --domain-id 80
```

同一 UAV 的实机避障节点显式加载标定参数（下面数值仅为命令格式示例，不能代替本机标定）：

```powershell
& "$BuildDir\Debug\real_uav_avoidance_node.exe" `
  --uav-id 3 --controller-id 9003 `
  --domain-id 80 `
  --camera-horizontal-fov-deg 60 --camera-vertical-fov-deg 45 `
  --camera-yaw-deg 0 --camera-ground-up-m 0 `
  --perception-confidence 0.55 --perception-clearance-m 1.0
```

Domain 80 is the shared real-UAV default. A detection bridge on another domain
is isolated by DDS design and its `OBJECT_DETECTION` samples cannot reach this
avoidance node.

接真实飞行前仍必须：

- 让相机发布节点使用搭载无人机的 `source_id`，并保证时间基准一致；
- 标定水平/垂直视场角、相机相对机头的航向和地面基准高度；
- 若相机不是严格向下，扩展投影适配器使用完整姿态和外参，不能沿用本阶段的向下相机假设；
- 建立类别白名单、真实物体尺寸/高度策略和误检处置；
- 在软件回放、围栏、低速和人工接管条件下重新标定安全余量。

这实现了真实相机到 DDS 再到实机避障节点的软件接口，但本 PR **没有进行真实飞行试验**，不得把软件测试或沙盘仿真描述为实飞数据。可准确写为“YOLO 实机接口已实现，沙盘闭环已验证，真实飞行待安全标定后执行”。

## 验收观察

托管沙盘网关和页面的启动、覆盖航线、分类状态、火情告警和协同停航验收见 `docs/environment/SandTableRoadPatrol.md`。
