// include/multi_uav/monitoring/metrics_calculator.hpp
#ifndef MULTI_UAV_MONITORING_METRICS_CALCULATOR_HPP
#define MULTI_UAV_MONITORING_METRICS_CALCULATOR_HPP

#include "multi_uav/monitoring/system_monitor.hpp"
#include <vector>
#include <iostream>
#include <algorithm>

namespace multi_uav {
    namespace monitoring {

        struct PerformanceMetrics {
            // 真实根据轨迹计算的指标
            int total_records = 0;             // 总数据条数
            double min_safety_margin = 999.0;  // 最小机间安全距离 (m)
            double max_compute_time_ms = 0.0;  // 算法最大单帧计算耗时 (ms)
            double avg_compute_time_ms = 0.0;  // 算法平均单帧计算耗时 (ms)
            int total_conflicts = 0;           // 触发预警/冲突的总次数

            // Mock 占位指标（真实 DDS 接入前固定占位）
            double packet_loss_rate = 0.0;     // 丢包率 (%) [MOCK]
            double avg_latency_ms = 1.25;      // 通信延时 (ms) [MOCK]
            bool is_mock_indicator = true;     // 是否包含 Mock 占位符标志
        };

        class MetricsCalculator {
        public:
            static PerformanceMetrics evaluate(const std::vector<UAVStatus>& history) {
                PerformanceMetrics metrics;
                metrics.total_records = static_cast<int>(history.size());
                if (history.empty()) return metrics;

                double total_comp_time = 0.0;

                for (const auto& uav : history) {
                    // 1. 安全指标：更新全过程最小安全距离
                    if (uav.min_separation_m < metrics.min_safety_margin) {
                        metrics.min_safety_margin = uav.min_separation_m;
                    }

                    // 2. 算力指标：评估算法计算耗时
                    if (uav.compute_time_ms > metrics.max_compute_time_ms) {
                        metrics.max_compute_time_ms = uav.compute_time_ms;
                    }
                    total_comp_time += uav.compute_time_ms;

                    // 3. 事件指标：统计冲突次数
                    if (uav.conflict != 0) {
                        metrics.total_conflicts++;
                    }
                }

                metrics.avg_compute_time_ms = total_comp_time / history.size();

                // Mock 通信占位指标
                metrics.packet_loss_rate = 0.0;
                metrics.avg_latency_ms = 1.25;
                metrics.is_mock_indicator = true;

                return metrics;
            }

            static void printReport(const PerformanceMetrics& metrics) {
                std::cout << "========== Performance & Health Metrics ==========\n";
                std::cout << " Total Logged Records : " << metrics.total_records << "\n";
                std::cout << " Total Conflicts Detected: " << metrics.total_conflicts << "\n";
                std::cout << " Min Safety Margin    : " << metrics.min_safety_margin << " m\n";
                std::cout << " Max Compute Time     : " << metrics.max_compute_time_ms << " ms\n";
                std::cout << " Avg Compute Time     : " << metrics.avg_compute_time_ms << " ms\n";

                if (metrics.is_mock_indicator) {
                    std::cout << " Avg Comm Latency     : " << metrics.avg_latency_ms << " ms [MOCK PLACEHOLDER]\n";
                    std::cout << " Packet Loss Rate     : " << metrics.packet_loss_rate << " % [MOCK PLACEHOLDER]\n";
                }
                std::cout << "==================================================\n";
            }
        };

    } // namespace monitoring
} // namespace multi_uav

#endif // MULTI_UAV_MONITORING_METRICS_CALCULATOR_HPP