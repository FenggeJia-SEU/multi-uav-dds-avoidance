# 基于 DDS 的多无人机协同避障与巡检系统

本项目面向多无人机协同任务，使用 C++14 与 ZRDDS 构建分布式状态共享、冲突检测、避障决策、编队控制、沙盘巡检和可视化链路。系统以 DDS Topic 为模块边界，在同一套通信契约上支持确定性软件仿真、Windows 原生 DDS 实验和带安全门控的 FanciSwarm 实机适配。

> 仓库中的软件仿真、DDS 通信、前端观测和实机接口均已有实现与自动测试；最终三机实飞仍以现场日志和 `verify-evidence` 校验结果为准。Mock、回放或单机测试不能替代三机实飞证据。

## 系统主线

```mermaid
flowchart TD
    A["仿真节点 / ROS 2 里程计"] --> B["DDS UAV_STATE"]
    B --> C["时间对齐 · CPA 检测 · 避障/编队/预测"]
    C --> D["DDS 告警与速度指令"]
    D --> E["仿真执行器 / 安全门控实机适配器"]
    B --> F["DDS 观测 Feed · 网关 · 3D Dashboard"]
    D --> F
```

每架无人机独立发布状态；检测与规划节点只使用通过时间戳、数值和新鲜度校验的数据。通信异常不仅显示在界面上，还会通过 Deadline、Liveliness、状态年龄和指令看门狗改变检测或控制行为。可视化链路只读，不能发布任务或飞控指令。

## 主要能力

- **冲突检测与避障**：CPA/TCPA/DCPA 检测，APF、VO、RVO、ORCA 与 Delay-aware ORCA；状态按来源时间对齐，陈旧或未来时间戳不进入正常规划。
- **通信感知安全策略**：DDS Deadline、Liveliness、Lifespan 与应用层时间戳形成分层保护；指令过期后保守归零。
- **轨迹预测**：有界 C++ 运动历史模型估计速度与加速度趋势，并输出 7 s 预测轨迹；预测辅助模式最终仍由 ORCA/Delay-aware ORCA 求解。这里的“世界模型”是轻量运动学历史模型，不是通用大模型或生成式世界模型。
- **编队与避障融合**：测量领机驱动的三机编队、队形切换、领机失联降级、避障优先及恢复。
- **沙盘巡检与目标识别**：版本化数字地图、三机分区巡检、`OBJECT_DETECTION` 契约、俯视相机地面投影与火情触发任务中止。仓库提供合成检测后端和真实 YOLO 数据接入接口，但不附带模型权重，也不把仿真识别表述为真实飞行识别。
- **三维可视化**：React/Three.js/ECharts Dashboard 展示 ENU 轨迹、告警、预测、编队误差、DDS QoS 事件、回看和受校验 JSON 记录。
- **实机适配**：ROS 2 Odometry → UDP → Windows ZRDDS 状态上行，以及 ZRDDS 指令 → 固定单播 UDP → ROS 2 mission 的下行链路；DryRun、ZeroOutput、Flight 三种模式分别门控。

## DDS Topic

| Topic | 核心语义 | 典型发布者 | 典型订阅者 |
| --- | --- | --- | --- |
| `UAV_STATE` | 无人机 ENU 位置、速度与来源时间 | 仿真节点、实机状态桥 | 检测、规划、监控、可视化 |
| `COLLISION_ALERT` | 机对冲突、TCPA/DCPA 与解除状态 | 冲突检测节点 | 避障、监控、可视化 |
| `AVOIDANCE_COMMAND` | 有效期受限的目标速度 | 避障控制器 | 仿真执行器、实机转发器 |
| `MISSION_COMMAND` | START、PAUSE、ABORT、RETURN_HOME 等任务指令 | 任务监督节点 | 各无人机任务状态机 |
| `SYSTEM_STATUS` | 节点健康、实验状态与周期指标 | 监控/控制节点 | 健康策略、可视化 |
| `FORMATION_COMMAND` | 可续期的领机与编队槽位约束 | 编队监督节点 | 跟随机控制器 |
| `ENVIRONMENT_MAP` | 版本化道路、障碍和巡检区域 | 地图发布器 | 巡检节点、可视化 |
| `OBJECT_DETECTION` | 一帧内的目标类别、置信度与像素框 | 视觉节点、YOLO 桥 | 感知融合、可视化 |

IDL 位于 [`dds/idl`](dds/idl)，ZRDDS 生成代码位于 [`dds/generated`](dds/generated)。上层业务统一依赖 `ICommunication`，不直接创建 ZRDDS Reader/Writer。

## 当前交付边界

| 子系统 | 当前状态 | 证据边界 |
| --- | --- | --- |
| Mock/确定性仿真 | 已实现 | 可在无 ZRDDS 环境构建并运行 CTest |
| Windows 原生 ZRDDS | 已实现 | 需 ZRDDS 2.5.0、有效 licence、VS2017/v140 环境复验 |
| 3D Dashboard 与网关 | 已实现 | 前端测试、生产构建、网关单元测试和人工页面验收分别执行 |
| 世界模型与预测辅助 | 已实现，实机默认关闭 | 软件实验通过不等于实机标定或安全认证 |
| 编队融合 | 软件闭环已实现 | 最终实机编队需独立现场证据 |
| 沙盘巡检与目标识别 | DDS 软件闭环已实现 | YOLO 权重、相机标定和真实飞行验证在仓库外完成 |
| 三机实机任务链 | 配置、启动器与证据校验器已实现 | `flight_claim_status` 保持 `requires_hardware_run`，没有合格日志不得宣称完成三机实飞 |

## 环境要求

### 核心 C++

- C++14
- CMake 3.8 及以上（课程主环境为 VS2017 自带 CMake）
- Windows 原生 DDS：Visual Studio 2017、x64、v140、ZRDDS 2.5.0
- 可移植基线：关闭 `ENABLE_ZRDDS` 后不需要 ZRDDS SDK

### 可视化

- Python 3（网关仅使用标准库）
- Node.js 18 及以上、npm

### 实机侧

- Raspberry Pi 5
- Ubuntu 22.04 / ROS 2 Humble 容器
- `nav_msgs/msg/Odometry` 与 `std_msgs/msg/Float32MultiArray`

## 快速开始

### 1. 无 ZRDDS 的可移植构建

```bash
cmake -S . -B out/build/portable \
  -DENABLE_ZRDDS=OFF -DBUILD_TESTING=ON
cmake --build out/build/portable --parallel
ctest --test-dir out/build/portable --output-on-failure
```

该模式用于算法、业务编排、协议校验和 Mock 通信回归，不产生真实 DDS 证据。

### 2. Windows + ZRDDS 构建

在 VS2017 x64 Native Tools PowerShell 中执行：

```powershell
$env:ZRDDS_HOME = '<ZRDDS_INSTALL_ROOT>'

cmake -S . -B .\out\build\x64-Debug-v140-ZRDDS `
  -G "Visual Studio 15 2017" -A x64 -T v140 `
  -DENABLE_ZRDDS=ON -DBUILD_TESTING=ON
cmake --build .\out\build\x64-Debug-v140-ZRDDS --config Debug
ctest --test-dir .\out\build\x64-Debug-v140-ZRDDS `
  -C Debug --output-on-failure
```

也可直接使用仓库中的 `CMakeSettings.json` 配置。不要提交 ZRDDS licence、DLL、构建目录或本机绝对路径。

### 3. Dashboard

```powershell
Push-Location .\visualization\dashboard
npm ci
npm test
npm run build
npm run dev
Pop-Location
```

浏览器默认地址为 `http://127.0.0.1:4173`，默认 WebSocket 为 `ws://127.0.0.1:8765/ws`。页面不会生成替代无人机；没有匹配来源的数据时保持空场景。

### 4. 可视化网关

先构建 ZRDDS 可执行文件，再按用途选择一种模式：

```powershell
# 只读接入现有 DDS 数据
python .\visualization\gateway.py live `
  --feed-executable '<visualization_dds_feed.exe>' `
  --domain-id 80 --source-kind real

# 由网关管理原生 DDS 算法实验
python .\visualization\gateway.py algorithm `
  --node-executable '<algorithm_simulation_node.exe>' `
  --feed-executable '<visualization_dds_feed.exe>'
```

完整参数使用 `python visualization/gateway.py --help` 以及对应子命令的 `--help` 查看。算法实验固定使用隔离域，不能与实机域混用。

### 5. 实机部署配置预检

```bash
python3 tools/real_uav_deployment.py validate \
  --profile deploy/real_uav/fanciswarm_lab.json
```

现场必须按 **DryRun → ZeroOutput（拆桨）→ Flight** 的顺序推进。配置校验通过只说明静态参数满足约束，不授权起飞。完整步骤见 [三机部署与证据流程](docs/real_uav/FanciSwarmThreeUavDeployment.md)。

## 验证

项目将不同证据分开记录：

1. **无中间件逻辑**：`ENABLE_ZRDDS=OFF` 下的 CTest。
2. **真实 DDS 行为**：Windows + ZRDDS 下的集成测试、QoS 专项和多进程原生实验。
3. **前端**：Vitest、TypeScript 类型检查、Vite 生产构建和浏览器人工验收。
4. **实机**：状态上行、指令下行、看门狗、坐标映射和运动日志；最终证据由 `tools/real_uav_deployment.py verify-evidence` 校验。

不要在文档中写死测试总数；以当前构建目录中的 `ctest -N` 和实际运行输出为准。

## 目录结构

| 路径 | 内容 |
| --- | --- |
| `apps/` | 仿真、观测、巡检和实机组合入口 |
| `include/multi_uav/` | 各模块公共接口与数据结构 |
| `src/` | 检测、避障、通信、编队、预测、感知等实现 |
| `dds/idl/` | 八类 DDS 消息契约 |
| `dds/generated/` | ZRDDS 生成类型代码 |
| `visualization/` | Python 网关、React Dashboard 与测试 |
| `deploy/real_uav/` | 三机部署配置和分阶段启动脚本 |
| `tools/` | ROS 2 状态桥、部署计划与证据校验工具 |
| `tests/` | 单元、闭环、通信和多节点集成测试 |
| `docs/` | 模块设计、运行手册与验收边界 |

## 文档导航

从 [`docs/README.md`](docs/README.md) 进入完整文档索引。常用入口：

- [DDS 通信模块](docs/communication/CommunicationModule.md)
- [QoS 与异常通信验证](docs/communication/QosValidation.md)
- [冲突检测与时间对齐](docs/detection/DetectionModule.md)
- [算法经 DDS 接入前端](docs/visualization/DdsAlgorithmSimulation.md)
- [DDS 通信观测](docs/visualization/DdsObservability.md)
- [3D Dashboard](docs/visualization/VisualizationDashboard.md)
- [轨迹世界模型](docs/prediction/TrajectoryWorldModel.md)
- [编队控制与避障融合](docs/formation/FormationController.md)
- [沙盘巡检](docs/environment/SandTableRoadPatrol.md)
- [目标识别与感知融合](docs/vision/PerceptionObstacleFusion.md)
- [三机实机部署](docs/real_uav/FanciSwarmThreeUavDeployment.md)

## 安全说明

本仓库是课程与研究原型，不是经认证的飞控安全系统。任何实机测试都必须使用批准场地、明确地理/速度边界、人工接管和分阶段门控；不得因软件测试通过而跳过拆桨验证、坐标确认、时间同步或现场风险评审。
