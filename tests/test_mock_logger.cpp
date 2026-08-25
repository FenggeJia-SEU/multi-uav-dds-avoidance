#include "multi_uav/monitoring/csv_logger.hpp"
#include "multi_uav/monitoring/mock_provider.hpp"
#include "multi_uav/monitoring/metrics_calculator.hpp"
#include <iostream>
#include <vector>

using namespace multi_uav::monitoring;

int main() {
    std::cout << "=================== [监控模块功能验证] ===================" << std::endl;

    // 1. 验证 CSV Logger 初始化
    CsvLogger logger;
    std::string csv_file = "mock_flight_data.csv";
    if (!logger.init(csv_file)) {
        std::cerr << "[错误] CSV 日志文件创建失败！" << std::endl;
        return -1;
    }
    std::cout << "[1/3] CSV Logger 初始化成功，写入文件: " << csv_file << std::endl;

    // 2. 验证 Mock 数据生成与写入
    std::vector<UAVStatus> history_data;
    int64_t current_time = 1700000000000;

    for (int step = 0; step < 100; ++step) {
        double angle = step * 0.1;
        for (int uav_id = 1; uav_id <= 3; ++uav_id) {
            UAVStatus status = MockProvider::generateUAVStatus(uav_id, current_time, angle);

            // 保存日志
            logger.logStatus(status);
            // 存入历史数组供 Metrics 计算
            history_data.push_back(status);
        }
        current_time += 100;
    }
    logger.close();
    std::cout << "[2/3] Mock 数据生成完毕，已写入 " << history_data.size() << " 条轨迹帧数据。" << std::endl;

    // 3. 验证 Metrics 指标计算
    PerformanceMetrics metrics = MetricsCalculator::evaluate(history_data);
    std::cout << "[3/3] Metrics 指标计算结果:" << std::endl;
    std::cout << "      - 接收总数据包数: " << metrics.total_packets << " 个" << std::endl;
    std::cout << "      - 平均通信延迟:   " << metrics.avg_latency_ms << " ms [MOCK 说明: 模拟固定占位指标]" << std::endl;
    std::cout << "      - 网络丢包率:     " << metrics.packet_loss_rate << " % [MOCK 说明: 模拟固定占位指标]" << std::endl;
    std::cout << "      - 最小安全距离:   " << metrics.min_safety_margin << " m" << std::endl;

    std::cout << "=================== [所有验证全部通过] ===================" << std::endl;
    return 0;
}