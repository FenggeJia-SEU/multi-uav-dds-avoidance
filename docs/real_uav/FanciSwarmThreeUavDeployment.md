# FanciSwarm 三机实际部署与任务闭环

## 交付结论与证据边界

本部署把已有的状态上行、DDS 避障和安全门控下行组成一条可执行任务链：1 号机执行
相对起点航点，2/3 号机跟随 1 号机的实测 UWB 位置保持固定 ENU 编队槽位；三机期望速度
都必须再经过 Delay-aware ORCA，最后才可进入 UDP、树莓派 ROS 2 mission Topic、串口桥接和飞控。

代码仓库只提交程序、配置、启动器、测试和证据校验器，不提交预造的实飞日志。
`deploy/real_uav/fanciswarm_lab.json` 的 `flight_claim_status` 固定为
`requires_hardware_run`。只有现场生成的日志通过
`tools/real_uav_deployment.py verify-evidence` 后，`verification.json` 才会出现
`"flight_claim_eligible": true`。这使老师能从 main 直接看到完整实飞设计，也能区分软件闭环测试和真实硬件记录。

## 实机链路

```text
UWB /odom_global_00N
  -> Raspberry Pi ros2_udp_state_bridge.py
  -> Windows UDP state ingress
  -> ZRDDS UAV_STATE (Domain 80)
  -> mission gate + relative goal / measured-leader formation
  -> CPA + Delay-aware ORCA
  -> ZRDDS AVOIDANCE_COMMAND
  -> Windows fixed-unicast UDP sender
  -> Raspberry Pi validated receiver/watchdog
  -> ROS 2 /mission_00N (ENU -> vendor NEU)
  -> fcu_core_ros2 -> serial /dev/ttyAMA0 -> Mcontroller V7
```

`real_uav_task_supervisor` 只发布广播 `MISSION_COMMAND/START|ABORT` 和针对 2/3 号机的
`FORMATION_COMMAND` 短租约。它不打开 UDP、ROS 2、串口或飞控接口。
`real_uav_avoidance_node` 在 `--require-mission-start` 下默认 HOLD；任务开始后，1 号机首次
新鲜状态成为任务原点，2/3 号机只在收到新鲜领机状态和有效编队租约时跟踪。任务暂停、
终止、租约过期、领机失联、任一已见邻机状态过期、时钟回退或非法数值都会发布保守零速度。

## 坐标契约

FanciSwarm/UWB 的物理坐标约定为 **X 正向北、Y 正向东、Z 正向上**。项目内部 DDS、规划器和
配置数组统一使用 ENU 字段顺序 `(East, North, Up)`，因此状态上行必须执行
`east=vendor_y, north=vendor_x, up=vendor_z`，即位置和速度均显式传入
`--position-axes +y,+x,+z --velocity-axes +y,+x,+z`。下行则由适配器执行
`vendor_vx=north, vendor_vy=east, vendor_vz=up`。这些值已写入 profile 并由校验器强制检查，
不再依赖脚本默认值；改回 `+x,+y,+z` 会直接导致部署配置测试失败。

## 自适应命令有效期

DDS `AVOIDANCE_COMMAND` 的 300 ms Lifespan 保留为不可突破的传输安全上限。Windows egress
不再给每个 UDP 指令固定加 300 ms，而是以连续成功指令的时间间隔和抖动做 EWMA，并计入
当前实测排队/传输年龄：有效期为 `3 × 周期估计 + 2 × 抖动估计 + 当前命令年龄`，再夹在
profile 的 `minimum_ms..maximum_ms` 内。本实验配置
为初始 300 ms、下限 200 ms、上限 300 ms；20 Hz 稳定运行时会收紧，调度抖动时有限放宽，
任何情况下都不能超过 DDS 上限。树莓派仍逐包校验 `valid_until_ms` 并在过期后输出保守零速度。

## 现场清单与待确认项

| UAV | 角色 | 飞控 IP | 树莓派 IP | ROS_DOMAIN_ID | Odometry / mission | 状态 |
| --- | --- | --- | --- | ---: | --- | --- |
| 1 | 领机 | `192.168.1.126` | `192.168.1.133` | 10 | `/odom_global_001` / `/mission_001` | Topic 按厂商编号规则推导，启动器现场强校验 |
| 2 | 从机 | 待确认（本链路不直接访问） | `192.168.1.143` | 0 | `/odom_global_002` / `/mission_002` | Topic 按厂商编号规则推导，启动器现场强校验 |
| 3 | 从机 | 本链路不直接访问 | `192.168.1.144` | 0 | `/odom_global_003` / `/mission_003` | 已在 UAV3 环境确认 |

每架树莓派预期容器名为 `fanciswarm`。UAV3 已确认 `/fcu_bridge_003`、
`/dev/ttyAMA0`、`BANDRATE=115200`、`set_goal=false`、`simple_target=true`；
串口波特率必须读取现场节点参数复核，不能用厂商默认值替代。
UAV1/2 的 ROS Topic 及桥接编号不得仅凭表格假定：脚本启动前要求 `ros2 topic type` 分别返回
`nav_msgs/msg/Odometry` 和 `std_msgs/msg/Float32MultiArray`，不匹配就退出，绝不退回其他 Topic。

## 审查过的首次任务

| 项目 | 值 |
| --- | --- |
| DDS 域 / 任务号 | 80 / 2026091301 |
| 1 号机相对航点 | `(E,N,U)=(0.0,0.8,0.0) m` |
| 2 号机相对 1 号机槽位 | `(-1.2,+1.2,0.0) m` |
| 3 号机相对 1 号机槽位 | `(-1.2,-1.2,0.0) m` |
| 引导速度上限 | `0.30 m/s` |
| 最终水平速度上限 | `0.35 m/s` |
| 水平告警 / 规划下限 / 垂直告警 | `1.5 / 1.0 / 1.0 m` |
| 编队租约 | 每 500 ms 更新，有效 1500 ms |
| 命令有效期 | 自适应 200–300 ms，初始 300 ms |
| 任务时长 | 15 s，结束广播 ABORT 并发送禁用租约 |

三个名义槽位的最小水平间距约 1.697 m，大于 1.5 m 告警距离。配置校验器会检查 IP、ID、
端口、Topic 形状、速度、安全下限、租约和所有槽位间距；降低安全值或令槽位过近会使构建测试失败。

## 构建

Windows 在 VS2017 x64 Native Tools 命令行执行：

```powershell
$env:ZRDDS_HOME = '<ZRDDS_INSTALL_ROOT>'
cmake -S . -B out\build\windows-real `
  -G "Visual Studio 15 2017" -A x64 -T v140 `
  -DENABLE_ZRDDS=ON -DBUILD_TESTING=ON
cmake --build out\build\windows-real --config Release --target `
  real_uav_udp_zrdds_bridge real_uav_avoidance_node `
  real_uav_zrdds_command_dry_run real_uav_zrdds_udp_command_sender `
  real_uav_task_supervisor real_uav_task_guidance_tests `
  real_uav_task_closed_loop_tests
ctest --test-dir out\build\windows-real -C Release `
  -R "real_uav_(task|deployment|avoidance_node)" --output-on-failure
```

每架树莓派的 ROS 2 Humble 容器内执行：

```bash
source /opt/ros/humble/setup.bash
cmake -S . -B out/build/pi-real \
  -DENABLE_ZRDDS=OFF -DENABLE_ROS2_VENDOR_MISSION_SINK=ON \
  -DBUILD_TESTING=ON
cmake --build out/build/pi-real --target \
  real_uav_ros2_command_adapter \
  ros2_vendor_mission_command_sink_tests \
  ros2_vendor_mission_adapter_integration_tests
ctest --test-dir out/build/pi-real \
  -R '^(ros2_vendor_mission_.*|real_uav_ros2_command_adapter_.*)$' \
  --output-on-failure
```

## 三道门控的现场顺序

以下步骤要求完整阅读厂商指南、电池压差不超过 0.1 V、室内光照和 UWB 通信正常，现场有
安全员、急停/手动接管、足够净空。软件不会解锁、起飞、降落或切换飞行模式；三机应由已批准的
厂商流程起飞并稳定悬停后，才启动本任务。

### 1. DryRun：全链路但不创建 ROS mission publisher

在三个 Pi 终端分别把 `--uav-id` 改为 1、2、3；`<WINDOWS_IP>` 必须是同一实验网卡的固定 IPv4：

```bash
./deploy/real_uav/start_pi_runtime.sh \
  --uav-id 1 --windows-ip <WINDOWS_IP> \
  --repo-root "$PWD" --build-dir "$PWD/out/build/pi-real" \
  --mode dry-run
```

随后在 Windows 运行：

```powershell
.\deploy\real_uav\start_windows_runtime.ps1 `
  -WindowsIp <WINDOWS_IP> -Mode DryRun
```

此阶段 Pi 日志必须看到 `[DRY-RUN] would_publish` 和看门狗回到
`resolution=conservative_stop`，但不会创建 `/mission_00N` publisher。

### 2. ZeroOutput：真实 ROS publisher，但非零速度仍锁死

拆除桨叶并固定机体。三个 Pi 使用 `--mode zero-output`；Windows 使用：

```powershell
.\deploy\real_uav\start_windows_runtime.ps1 `
  -WindowsIp <WINDOWS_IP> -Mode ZeroOutput -EnableRealOutput
```

该模式让真实 UDP 指令到达 Pi，并创建 ROS publisher，但不传
`--allow-nonzero-output`。用 `ros2 topic echo /mission_00N` 和厂商调试手段确认保持位置/零速度、
NEU 轴、`type_mask` 与混合位置/速度语义。没有这一步的现场批准，禁止进入 Flight。

### 3. Flight：两把非零门同时显式打开

三个 Pi 使用：

```bash
./deploy/real_uav/start_pi_runtime.sh \
  --uav-id 1 --windows-ip <WINDOWS_IP> \
  --repo-root "$PWD" --build-dir "$PWD/out/build/pi-real" \
  --mode flight --acknowledge-vendor-mixed-control-risk
```

Windows 使用：

```powershell
.\deploy\real_uav\start_windows_runtime.ps1 `
  -WindowsIp <WINDOWS_IP> -Mode Flight `
  -EnableRealOutput -AllowNonzeroOutput `
  -AcknowledgeVendorMixedControlRisk
```

Flight 模式不是认证开关；它只证明操作员明确完成了前两级检查。任何进程退出、DDS/UDP 丢失、
状态过期或任务 ABORT 都应由 Pi 看门狗和适配器落到持位零速度，最终着陆仍走厂商批准的人工流程。

## 实飞证据归档与验收

Windows 启动器创建 `out/real-uav/session-<time>-flight/`，包含 profile hash、精确命令和每个
Windows 进程日志。Pi 脚本生成 `pi-uavN.log`；运行结束后，把三份 Pi 日志复制进同一 session 目录，
再执行：

```powershell
python tools\real_uav_deployment.py verify-evidence `
  --profile deploy\real_uav\fanciswarm_lab.json `
  --session-dir out\real-uav\session-<time>-flight `
  --mode flight
```

校验器逐机要求：

- Windows 收到真实 Pi 单播状态并发布 `UAV_STATE`；
- 任务进入 `RUNNING`，领机为 `goal_tracking`，从机为 `formation_tracking`；
- 至少两条实测 `[STATE]`，三维位移不少于 0.10 m；
- 避障节点产生 `AVOIDANCE_COMMAND`，固定端点 UDP sender 实际发送；
- Pi 只接受配置的 Windows 源地址，适配器发布 fresh command；
- egress 日志同时记录 `adaptive_validity=true` 与每条指令实际 `validity_window_ms`；
- supervisor 记录 START、ABORT 和禁用租约；Pi 记录 shutdown conservative stop；
- 全链路没有 unexpected source、拒包或发送失败标记。

全部满足时生成 `verification.json`，其 `passed` 和 `flight_claim_eligible` 均为 true。
建议把本次 session 目录作为答辩附件或发布页资产，不把它伪装成仓库自带测试数据。

## 现场确认项

开始实飞前只需把以下实机信息确认给维护者并更新 profile：

1. Windows 实验网卡固定 IPv4；
2. UAV1/2 上 `ros2 topic list -t` 中实际 Odometry 与 mission Topic；
3. 三机允许的 UWB 坐标范围、起飞高度和场地边界；
4. ZeroOutput 拆桨测试对厂商混合位置/速度字段的结论。

这些值会改变现场安全判断，不应由代码或文档猜测。
