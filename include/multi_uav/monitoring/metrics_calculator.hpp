// include/multi_uav/monitoring/metrics_calculator.hpp
#ifndef MULTI_UAV_MONITORING_METRICS_CALCULATOR_HPP
#define MULTI_UAV_MONITORING_METRICS_CALCULATOR_HPP

#include "multi_uav/monitoring/system_monitor.hpp"
#include <vector>
#include <iostream>

namespace multi_uav {
    namespace monitoring {

        // 系统性能与通信指标结构体
        struct PerformanceMetrics {
            double packet_loss_rate;   // 丢包率 (%)
            double avg_latency_ms;     // 平均通信延迟 (ms)
            double min_safety_margin;  // 最小安全距离 (m)
            int total_packets;         // 接收总包数
            bool is_mock_indicator;    // 标识是否包含 Mock 假数据
        };

        class MetricsCalculator {
        public:
            // 根据无人机状态历史计算核心指标
            static PerformanceMetrics evaluate(const std::vector<UAVStatus>& history) {
                PerformanceMetrics metrics{ 0.0, 0.0, 999.0, static_cast<int>(history.size()), true };
                if (history.empty()) return metrics;

                for (const auto& uav : history) {
                    if (uav.min_separation_m < metrics.min_safety_margin) {
                        metrics.min_safety_margin = uav.min_separation_m;
                    }
                }

                // [Mock Indicator] 明确标注：现阶段为固定占位指标，后续接入真实 DDS 统计
                metrics.avg_latency_ms = 1.25;  // 模拟平均网络延时 1.25ms
                metrics.packet_loss_rate = 0.0; // Mock 数据零丢包

                return metrics;
            }

            // 打印带有 Mock 明确标注的指标报告
            static void printReport(const PerformanceMetrics& metrics) {
                std::cout << "========== Performance Metrics ==========\n";
                std::cout << " Total Packets    : " << metrics.total_packets << "\n";
                if (metrics.is_mock_indicator) {
                    std::cout << " Min Safety Margin: " << metrics.min_safety_margin << " m [MOCK PLACEHOLDER]\n";
                    std::cout << " Avg Latency      : " << metrics.avg_latency_ms << " ms [MOCK PLACEHOLDER]\n";
                    std::cout << " Packet Loss Rate : " << metrics.packet_loss_rate << " % [MOCK PLACEHOLDER]\n";
                }
                else {
                    std::cout << " Min Safety Margin: " << metrics.min_safety_margin << " m\n";
                }
                std::cout << "=========================================\n";
            }
        };

    } // namespace monitoring
} // namespace multi_uav

#endif // MULTI_UAV_MONITORING_METRICS_CALCULATOR_HPP