#ifndef MULTI_UAV_MONITORING_METRICS_CALCULATOR_HPP
#define MULTI_UAV_MONITORING_METRICS_CALCULATOR_HPP

#include "multi_uav/monitoring/system_monitor.hpp"
#include <vector>

namespace multi_uav {
    namespace monitoring {

        // 系统性能与通信指标结构体
        struct PerformanceMetrics {
            double packet_loss_rate;   // 丢包率 (%)
            double avg_latency_ms;     // 平均通信延迟 (ms)
            double min_safety_margin;  // 最小安全距离 (m)
            int total_packets;         // 接收总包数
        };

        class MetricsCalculator {
        public:
            // 根据无人机状态历史计算核心指标
            static PerformanceMetrics evaluate(const std::vector<UAVStatus>& history) {
                PerformanceMetrics metrics{ 0.0, 0.0, 999.0, static_cast<int>(history.size()) };
                if (history.empty()) return metrics;

                for (const auto& uav : history) {
                    if (uav.min_distance < metrics.min_safety_margin) {
                        metrics.min_safety_margin = uav.min_distance;
                    }
                }

                // Mock 模式下的基准指标模拟（后续接 DDS 时自动替换为真实测量值）
                metrics.avg_latency_ms = 1.25;  // 模拟平均网络延时 1.25ms
                metrics.packet_loss_rate = 0.0; // Mock 数据零丢包

                return metrics;
            }
        };

    } // namespace monitoring
} // namespace multi_uav

#endif // MULTI_UAV_MONITORING_METRICS_CALCULATOR_HPP