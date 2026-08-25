#include "multi_uav/monitoring/csv_logger.hpp"
#include "multi_uav/monitoring/mock_provider.hpp"
#include "multi_uav/monitoring/metrics_calculator.hpp"
#include <iostream>
#include <vector>
#include <cassert>

using namespace multi_uav::monitoring;

// 1. 保留原有的完整功能测试流程，添加 assert 断言校验
void test_normal_logging() {
    std::cout << "=================== [监控模块功能验证] ===================" << std::endl;

    // 1. 验证 CSV Logger 初始化
    CsvLogger logger;
    std::string csv_file = "mock_uav_status.csv";
    bool init_ok = logger.init(csv_file);
    assert(init_ok && "[断言失败] CSV 日志文件创建失败！");

    if (!init_ok) {
        std::cerr << "[错误] CSV 日志文件创建失败！" << std::endl;
        return;
    }
    std::cout << "[1/3] CSV Logger 初始化成功，写入文件: " << csv_file << std::endl;

    // 2. 验证 Mock 数据生成与写入
    std::vector<UAVStatus> history_data;
    int64_t current_time = 1700000000000;

    for (int step = 0; step < 100; ++step) {
        double angle = step * 0.1;
        for (int uav_id = 1; uav_id <= 3; ++uav_id) {
            UAVStatus status = MockProvider::generateUAVStatus(uav_id, current_time, angle);

            // 模拟在第 50 步触发一次冲突，以便验证 Metrics 统计
            if (step == 50 && uav_id == 1) {
                status.conflict = 1;
            }

            // 保存日志
            logger.logStatus(status);
            // 存入历史数组供 Metrics 计算
            history_data.push_back(status);
        }
        current_time += 100;
    }
    logger.close();

    assert(history_data.size() == 300 && "[断言失败] 数据条数不符合预期的 300 条");
    std::cout << "[2/3] Mock 数据生成完毕，已写入 " << history_data.size() << " 条轨迹帧数据。" << std::endl;

    // 3. 验证 Metrics 指标计算
    PerformanceMetrics metrics = MetricsCalculator::evaluate(history_data);
    std::cout << "[3/3] Metrics 指标计算结果:" << std::endl;
    // 兼容升级后的 Metrics 字段（优先匹配 total_records / total_packets）
    std::cout << "      - 接收总数据包数: " << metrics.total_records << " 个" << std::endl;
    std::cout << "      - 平均通信延迟:   " << metrics.avg_latency_ms << " ms [MOCK 说明: 模拟固定占位指标]" << std::endl;
    std::cout << "      - 网络丢包率:     " << metrics.packet_loss_rate << " % [MOCK 说明: 模拟固定占位指标]" << std::endl;
    std::cout << "      - 最小安全距离:   " << metrics.min_safety_margin << " m" << std::endl;

    std::cout << "=================== [所有验证全部通过] ===================" << std::endl;
}

// 2. 新增：健壮性与边界极端测试（确保空数据、未初始化、极值情况不发生崩溃）
void test_robustness() {
    std::cout << "\n=================== [异常与边界测试] ===================" << std::endl;

    // 测试 A: 空历史数据传入 MetricsCalculator（防除以零崩溃）
    std::vector<UAVStatus> empty_history;
    auto empty_metrics = MetricsCalculator::evaluate(empty_history);
    assert(empty_metrics.total_records == 0);
    assert(empty_metrics.avg_compute_time_ms == 0.0);
    std::cout << "[PASS] 空数据计算防御测试通过。" << std::endl;

    // 测试 B: 未调用 init() 直接 logStatus（防内存/指针非法访问）
    CsvLogger uninit_logger;
    UAVStatus dummy_status;
    uninit_logger.logStatus(dummy_status);
    std::cout << "[PASS] 未初始化 Logger 安全写入防御测试通过。" << std::endl;

    // 测试 C: 极端数据（极小安全距离、高延迟算力耗时）
    UAVStatus extreme_status;
    extreme_status.min_separation_m = 0.001;
    extreme_status.compute_time_ms = 999.0;
    extreme_status.conflict = 2;

    std::vector<UAVStatus> extreme_history = { extreme_status };
    auto extreme_metrics = MetricsCalculator::evaluate(extreme_history);
    assert(extreme_metrics.min_safety_margin == 0.001);
    assert(extreme_metrics.max_compute_time_ms == 999.0);
    assert(extreme_metrics.total_conflicts == 1);
    std::cout << "[PASS] 极限边界值更新与统计测试通过。" << std::endl;

    std::cout << "=================== [边界测试全部通过] ===================" << std::endl;
}

int main() {
    test_normal_logging();
    test_robustness();
    return 0;
}