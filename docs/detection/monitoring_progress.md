## 监控与可视化模块（Monitoring & Visualization）开发进度记录
文档版本：V0.4
更新时间：2026-08-30
分支名称：feature/system-monitor-refactor

## 1. 模块目的与定位
监控与可视化模块主要负责：
* 数据记录与持久化：实时接收/模拟多无人机运行状态，计算 State Age（数据新鲜度/延迟），并以标准格式落地为 20 字段 CSV 文件，用于事后回放与分析。
* 状态监控节点:提供 `SystemMonitorNode` 监控节点，对接通信层 `ICommunication` 接口拉取无人机状态并完成日志落盘与指标计算。
* Mock 数据生成：在 DDS 通信与真实节点未完全就位前，提供高逼真的多机 3D 螺旋/圆形飞行轨迹模拟数据。
* 系统性能与安全指标评估：对飞行历史数据中的安全距离、数据延迟及通信质量进行统计评估。
* 轨迹 3D 回放与可视化：提供 Python 离线/实时 3D 轨迹绘制工具，直观展示多机飞行形态与目标点分布。

## 2. 核心数据结构与规范
为保证全项目公共字段定义的一致性，监控模块直接复用全项目统一的基础数据类型。

### 数据结构定义 (`include/multi_uav/monitoring/system_monitor.hpp`)
```cpp
struct UAVStatus {
    // 1. 基础飞行状态（直接组合/复用全项目统一的 core::UavState，包含 uav_id, timestamp_ms, position, velocity）
    core::UavState state;

    // 2. 目标点 (ENU 坐标系，复用 core::Position3D)
    core::Position3D target_position;

    // 3. 算法与运行状态字段
    std::string planner = "APF"; // 规划器名称
    uint8_t mode = 0;            // 模式 (0: AUTO, 1: MANUAL, 2: RTL)
    uint8_t conflict = 0;        // 冲突状态 (0: 无冲突, 1: 预警, 2: 紧急规避)

    // 4. 安全与算法评估指标
    double tcpa_s = -1.0;            // 预计碰撞时间 (s)
    double dcpa_m = -1.0;            // 预计最小距离 (m)
    double min_separation_m = 15.0;  // 当前与最近邻机距离 (m)
    int64_t state_age_ms = 0;        // 数据新鲜度/延迟 (ms)
    int32_t drop_count = 0;          // 丢包数/连续丢失帧数
    double compute_time_ms = 0.0;    // 算法单帧计算耗时 (ms)
};

## 标准 CSV 导出 20 字段表头
日志记录器输出表头展平为标准 20 字段，顺序严格对应：
timestamp_ms, uav_id, pos_east_m, pos_north_m, pos_up_m, vel_east_mps, vel_north_mps, vel_up_mps, target_east_m, target_north_m, target_up_m, planner, mode, conflict, tcpa_s, dcpa_m, min_separation_m, state_age_ms, drop, compute_time_ms

## 3. 主要代码与类说明
include/multi_uav/monitoring/system_monitor.hpp: 核心结构体 UAVStatus（复用 core::UavState）及订阅表定义。

include/multi_uav/monitoring/system_monitor_node.hpp & src/monitoring/system_monitor_node.cpp: SystemMonitorNode 监控节点，挂载通信接口，轮询计算 State Age 并驱动 CSV 落盘。

include/multi_uav/monitoring/csv_logger.hpp & src/monitoring/csv_logger.cpp: CsvLogger 线程安全的 CSV 日志写入器，自动初始化 20 字段表头并格式化落盘。

include/multi_uav/monitoring/mock_provider.hpp: MockProvider 模拟数据生成器，可基于三角函数动态生成 3D 圆形/螺旋多机运动轨迹。

include/multi_uav/monitoring/metrics_calculator.hpp: MetricsCalculator 性能评估器，计算包数量、最小安全距离，并显式标注 [MOCK PLACEHOLDER] 占位指标。

visualization/plot_replay.py: 3D 轨迹回放脚本，基于 Python/Matplotlib，采用 UTF-8 无签名编码，支持命令行动态传入 CSV 路径。

tests/test_mock_logger.cpp: 验证 Mock 状态生成、300 条数据生成及 20 字段 CSV 正确落盘。

tests/test_system_monitor_node.cpp: SystemMonitorNode 单元测试，包含 State Age 延迟计算、多机并发处理及倒帧/未来时间戳异常防护。

## 4. 关键修改与重构日志（Change Log）
[2026-08-25] 架构重构与 Review 意见彻底修补

基础数据结构与项目 Core 解耦对齐（修改项）：
  重构 UAVStatus，将独立定义的位置/速度字段改为直接组合复用 multi_uav::core::UavState 和 core::Position3D。
  避免后续真实 DDS 消息接入时重复数据拷贝，消除公共字段不同步的隐患。
  同步修改 MockProvider 生成逻辑与 CsvLogger 20 字段序列化提取逻辑。

CTest 测试注册补全（修改项）：
  在顶层 CMakeLists.txt 中显式添加 add_test(NAME test_mock_logger COMMAND test_mock_logger)。
  执行 ctest -N 可正常检索并运行 test_mock_logger 单元测试。

编码规范与跨平台兼容（修改项）：
  统一 plot_replay.py 为真正的 UTF-8 无签名编码，防止跨平台/跨 Windows 环境打开时产生乱码。

前期 Review 存量修复（历史项）：
  mock_provider.hpp 补全 <cmath> 头文件，解决 sin/cos 编译缺失。
  MetricsCalculator 控制台输出增加 [MOCK PLACEHOLDER] 显式标注，防止与真实 DDS 通信统计混淆。

[2026-08-27] 队长 Review 意见彻底修复与严格断言补全

CSV 落盘与断言严格化（修改项）：
  - 修改 `tests/test_mock_logger.cpp`：对生成的 CSV 日志增加表头 20 字段（`timestamp_ms` 至 `compute_time_ms`）名称与顺序的严格逐字比对断言。
  - 增加冲突落盘准确性校验：按逗号解析每一行，精准提取第 14 列（Index 13，即 `conflict` 字段），严格断言落盘数据中 `conflict == 1` 的记录数恰好只有 1 条。

可视化脚本坐标系安全校验（修改项）：
  - 修改 `visualization/plot_replay.py`：强化输入 CSV 的 Schema 拦截逻辑。明确定义 ENU（`pos_east_m, pos_north_m, pos_up_m`）与 XYZ（`pos_x, pos_y, pos_z`）两套坐标系校验规则，严禁坐标系混搭；若格式非法或混搭直接打印 Error 并异常退出。

编译与全量 CTest 验证（验证项）：
  - 开启 `-DENABLE_ZRDDS=ON` 宏并完成 Debug 增量编译，全量运行 19 项单元与集成测试（包含 `zrdds_communication_integration_tests`），测试通过率 100%。

[2026-08-28] 实现 SystemMonitorNode 监控节点与全量测试集成

核心监控节点实现（新增模块）：
  实现 SystemMonitorNode 架构，对接 ICommunication 接口。
  spinOnce 支持单轮次批量拉取 takeReceivedStates() 状态数据，精准计算数据延迟 state_age_ms（current_time_ms - timestamp_ms），并具备时钟倒帧/异常归零保护机制。
  自动绑定 CsvLogger 进行 20 字段标准 CSV 数据落盘。

单元测试与构建系统集成（修改项）：
  新增 tests/test_system_monitor_node.cpp 单元测试，包含基础延迟计算、多机并发接收、未来时间戳防护 3 个全量测试用例。
  更新 CMakeLists.txt，将 system_monitor_node.cpp 编入 multi_uav_dds 主程序，并添加 test_system_monitor_node 自动化测试 Target 注册至 CTest。

[2026-08-30] ZRDDS 集成测试环境重构与 CMake 自动化构建
CMake 构建逻辑重构与许可证自动化注入（修改项）：
 修改 CMakeLists.txt：在开启 -DENABLE_ZRDDS=ON 时，针对集成测试目标追加 POST_BUILD 自定义指令。
 自动检索 ${ZRDDS_HOME_DIR}/zrddslicence.lic 并拷贝至 CTest 运行输出目录 $Target_FILE_DIR，避免手工拷贝文件。

环境变量与中文字符集路径兼容（规范项）：
 解决本地路径包含中文导致 ZRDDS 底层 C++ 驱动（ZRDDSCpp_VS2015.dll）解析环境乱码并报 validate licence failed(-1) 的问题。
 规范项目环境要求：ZRDDS_HOME 环境变量及物理路径必须位于纯英文路径下（如 D:\ZRDDS\ZRDDS-2.5.0）。

全量测试通过验证（验证项）：
 完成 Debug 与 Release 模式下的全量构建，集成测试顺利自动加载授权并正常通信。

## 5. 当前测试与验证状态
编译与构建：VS2017 + x64 + v140 + C++14 + ENABLE_ZRDDS=ON 构建无 error/warning。
CTest 自动化测试：
 运行命令：
 ctest -C Debug --output-on-failure
 ctest -C Release --output-on-failure
 验证结果：全量 29/29 项测试（包含 test_mock_logger、test_system_monitor_node 以及 zrdds_communication_integration_tests 和 test_avoidance_zrdds_input_integration）全部 Passed，通过率 100%。
 落盘校验：验证包含 20 字段 Schema、300 行轨迹帧数据、精准 1 条 conflict=1 标记落盘以及 state_age_ms 时延正常计算。
3D 轨迹回放验证：
 运行命令：python visualization/plot_replay.py mock_uav_status.csv
 验证结果：支持 ENU/XYZ 规范坐标系校验与异常混搭拦截，成功解析并渲染三维飞行轨迹图。

## 6. 与其他模块对接接口规范
通信/避障/冲突检测模块在与本模块对接时请遵循以下规则：
 DDS 状态转监控状态：从 DDS 收到 UAV_STATE 后直接赋值给 UAVStatus::state (multi_uav::core::UavState)，无需手写字段拆解。
 冲突与算法数据填充：冲突检测模块返回的 tcpa / dcpa 以及避障模块的 planner / compute_time_ms 直接填入 UAVStatus 扩展字段。
 日志落地：监控线程调用 CsvLogger::logStatus(status) 落地，该函数内部具备 std::mutex 线程锁，保证并发调用安全。

## 7. 下一阶段接续计划（TODOs）
[ ] 系统主流程集成：在 apps/main.cpp 中实例化 SystemMonitorNode 并接入主循环进行实时监控。

[ ] 真实 Metrics 统计：将 MetricsCalculator 中的时延与丢包率计算接入真实 DDS 序列号与高精度时间戳统计。

[ ] 冲突高亮渲染：在 Python 3D 轨迹回放脚本中添加逻辑，当检测到 conflict != 0 时自动将轨迹点标记为红色预警点。











##  1. 模块目的与定位
监控与可视化模块主要负责：
* 数据记录与持久化：实时接收/模拟多无人机运行状态，计算 State Age（数据新鲜度/延迟），并以标准格式落地为 20 字段 CSV 文件，用于事后回放与分析。
* 状态监控节点：提供 `SystemMonitorNode` 监控节点，对接通信层 `ICommunication` 接口拉取无人机状态并完成日志落盘与指标计算。
* Mock 数据生成：在 DDS 通信与真实节点未完全就位前，提供高逼真的多机 3D 螺旋/圆形飞行轨迹模拟数据。
* 系统性能与安全指标评估：对飞行历史数据中的安全距离、数据延迟及通信质量进行统计评估。
* 轨迹 3D 回放与可视化：提供 Python 离线/实时 3D 轨迹绘制工具，直观展示多机飞行形态与目标点分布。

## 2. 核心数据结构与规范
为保证全项目公共字段定义的一致性，监控模块直接复用全项目统一的基础数据类型。
数据结构定义 (include/multi_uav/monitoring/system_monitor.hpp)
```cpp
struct UAVStatus {
    // 1. 基础飞行状态（直接组合/复用全项目统一的 core::UavState，包含 uav_id, timestamp_ms, position, velocity）
    core::UavState state;

    // 2. 目标点 (ENU 坐标系，复用 core::Position3D)
    core::Position3D target_position;

    // 3. 算法与运行状态字段
    std::string planner = "APF"; // 规划器名称
    uint8_t mode = 0;            // 模式 (0: AUTO, 1: MANUAL, 2: RTL)
    uint8_t conflict = 0;        // 冲突状态 (0: 无冲突, 1: 预警, 2: 紧急规避)

    // 4. 安全与算法评估指标
    double tcpa_s = -1.0;            // 预计碰撞时间 (s)
    double dcpa_m = -1.0;            // 预计最小距离 (m)
    double min_separation_m = 15.0;  // 当前与最近邻机距离 (m)
    int64_t state_age_ms = 0;        // 数据新鲜度/延迟 (ms)
    int32_t drop_count = 0;          // 丢包数/连续丢失帧数
    double compute_time_ms = 0.0;    // 算法单帧计算耗时 (ms)
};