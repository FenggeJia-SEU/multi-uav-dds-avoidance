## 监控与可视化模块（Monitoring & Visualization）开发进度记录
文档版本：V0.2
更新时间：2026-08-25
分支名称：feature/visualization


##  1. 模块目的与定位
监控与可视化模块主要负责：
数据记录与持久化：实时接收/模拟多无人机运行状态，并以标准格式落地为 20 字段 CSV 文件，用于事后回放与分析。
Mock 数据生成：在 DDS 通信与真实节点未完全就位前，提供高逼真的多机 3D 螺旋/圆形飞行轨迹模拟数据。
系统性能与安全指标评估：对飞行历史数据中的安全距离、数据延迟及通信质量进行统计评估。
轨迹 3D 回放与可视化：提供 Python 离线/实时 3D 轨迹绘制工具，直观展示多机飞行形态与目标点分布。

## 2. 核心数据结构与规范
为保证全项目公共字段定义的一致性，监控模块直接复用全项目统一的基础数据类型。
数据结构定义 (include/multi_uav/monitoring/system_monitor.hpp)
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
日志记录器输出表头展平为标准 20 字段，顺序严格对应：timestamp_ms, uav_id, pos_east_m, pos_north_m, pos_up_m, vel_east_mps, vel_north_mps, vel_up_mps, target_east_m, target_north_m, target_up_m, planner, mode, conflict, tcpa_s, dcpa_m, min_separation_m, state_age_ms, drop, compute_time_ms

## 3. 主要代码与类说明
include/multi_uav/monitoring/system_monitor.hpp                    核心结构体 UAVStatus（复用 core::UavState）及订阅表定义

include/multi_uav/monitoring/csv_logger.hpp
src/monitoring/csv_logger.cpp                                      CsvLogger：线程安全的 CSV 日志写入器，自动初始化 20 字段表头并格式化落盘

include/multi_uav/monitoring/mock_provider.hpp                     MockProvider：Mock 模拟数据生成器，可基于三角函数动态生成 3D 圆形/螺旋多机运动轨迹

include/multi_uav/monitoring/metrics_calculator.hpp                MetricsCalculator：性能评估器，计算包数量、最小安全距离，并显式标注 [MOCK PLACEHOLDER] 占位指标

visualization/plot_replay.py                                       3D 轨迹回放脚本：基于 Python/Matplotlib，采用 UTF-8 无签名编码，支持命令行动态传入 CSV 路径

tests/test_mock_logger.cpp                                         单元测试脚本：验证 Mock 状态生成、300 条数据生成及 20 字段 CSV 正确落盘

## 4. 关键修改与重构日志（Change Log）
[2026-08-25] 监控统计扩展、异常边界防护与冲突可视化增强（本次更新）
  Metrics 评估逻辑增强：
    - 在 PerformanceMetrics 中规范并扩充 total_records、total_conflicts、max_compute_time_ms 及 avg_compute_time_ms 等核心统计指标。
    - 增加 MetricsCalculator 防除以零保护，处理历史数据为空等极端边界情况。
  单元测试断言与健壮性验证：
    - test_mock_logger.cpp 中引入 cassert 断言校验机制，确保自动化测试流程可被检测。
    - 增加 test_robustness() 自动化边界测试函数，覆盖空数据计算防御、未初始化 Logger 写入安全及极限边界值更新逻辑。
  Python 3D 回放与容错能力增强：
    - 冲突高亮渲染：plot_replay.py 新增对 conflict != 0 状态点的红色散点高亮渲染，直观定位冲突发生位置。
    - 异常数据优雅容错：增加 try-except 容错与空文件/缺失文件校验，应对文件不存在或零字节空白文件时优雅提示退出，防止 Python 未捕获异常崩溃。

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

## 5. 当前测试与验证状态
编译与构建：VS2022 (MSVC / CMake Debug v143) 构建无 error/warning。
CTest 与单元断言测试：
  运行命令：cmake --build . --target test_mock_logger 并在 build 目录下执行 .\Debug\test_mock_logger.exe
  验证结果：test_mock_logger 正常运行，[1/3]~[3/3] 验证流程及 [PASS] 边界防御断言全部成功通过。
3D 轨迹回放与冲突渲染验证：
  运行命令：python visualization/plot_replay.py mock_uav_status.csv
  验证结果：成功解析 20 字段 CSV，渲染三维飞行轨迹，并在第 50 帧处精准高亮显示红色冲突预警点。
异常边界容错验证：
  运行命令：分别传入缺失文件 not_found.csv 及零字节空文件 empty.csv
  验证结果：脚本精准捕获异常并输出清晰提示，未发生崩溃。


## 6. 与其他模块对接接口规范
通信/避障/冲突检测模块在与本模块对接时请遵循以下规则：

DDS 状态转监控状态：从 DDS 收到 UAV_STATE 后直接赋值给 UAVStatus::state (multi_uav::core::UavState)，无需手写字段拆解。

冲突与算法数据填充：冲突检测模块返回的 tcpa / dcpa 以及避障模块的 planner / compute_time_ms 直接填入 UAVStatus 扩展字段。

日志落地：监控线程调用 CsvLogger::logStatus(status) 落地，该函数内部具备 std::mutex 线程锁，保证并发调用安全。


## 7. 下一阶段接续计划（TODOs）
[x] 冲突高亮渲染：在 Python 3D 轨迹回放脚本中添加逻辑，当检测到 conflict != 0 时自动将轨迹点标记为红色预警点。（已完成）

[ ] 通信接口替换：合并主分支后，在 main.cpp 或监控节点中将 MockProvider 替换为真实 ZRDDS 订阅回调。

[ ] 真实 Metrics 统计：将 MetricsCalculator 中的时延与丢包率计算接入真实 DDS 序列号与高精度时间戳统计。