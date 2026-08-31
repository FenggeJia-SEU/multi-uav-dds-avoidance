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
			// 真实根据轨迹与状态日志计算的指标
			int total_records = 0;             // 总数据条数 (Total Logged Records/Frames)
			double min_safety_margin = 0.0;    // 最小机间安全距离 (m)
			double max_compute_time_ms = 0.0;  // 算法最大单帧计算耗时 (ms)
			double avg_compute_time_ms = 0.0;  // 算法平均单帧计算耗时 (ms)
			int total_conflicts = 0;           // 触发预警/冲突的总记录帧数 (Total Warning/Conflict Frames Logged)

			// 通信与新鲜度统计指标
			int total_drop_count = 0;          // 总丢包数/丢失帧数
			double avg_state_age_ms = 0.0;     // 平均数据新鲜度/通信延时 (ms)

			// Mock 占位指标（真实全网 DDS 拓扑统计接入前的占位标志）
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

				// 使用第一条记录的间隔值初始化，避免硬编码 999.0 导致 >999m 时保持 999.0
				metrics.min_safety_margin = history.front().min_separation_m;

				double total_comp_time = 0.0;
				int valid_comp_time_count = 0;

				double total_state_age = 0.0;
				int valid_state_age_count = 0;

				for (const auto& uav : history) {
					// 1. 安全指标：更新全过程最小安全距离 (过滤无效语义 -1.0)
					if (uav.min_separation_m >= 0.0) {
						if (metrics.min_safety_margin < 0.0 || uav.min_separation_m < metrics.min_safety_margin) {
							metrics.min_safety_margin = uav.min_separation_m;
						}
					}

					// 2. 算力指标：评估算法计算耗时 (过滤未计算状态 -1.0)
					if (uav.compute_time_ms >= 0.0) {
						if (uav.compute_time_ms > metrics.max_compute_time_ms) {
							metrics.max_compute_time_ms = uav.compute_time_ms;
						}
						total_comp_time += uav.compute_time_ms;
						valid_comp_time_count++;
					}

					// 3. 事件指标：统计触发冲突/预警的帧数/记录数 (0: 无冲突, 255: UNKNOWN)
					if (uav.conflict != 0 && uav.conflict != 255) {
						metrics.total_conflicts++;
					}

					// 4. 通信与时延指标：累加有效丢包数与数据新鲜度
					if (uav.drop_count > 0) {
						metrics.total_drop_count += uav.drop_count;
					}
					if (uav.state_age_ms >= 0) {
						total_state_age += static_cast<double>(uav.state_age_ms);
						valid_state_age_count++;
					}
				}

				metrics.avg_compute_time_ms = (valid_comp_time_count > 0) ? (total_comp_time / valid_comp_time_count) : 0.0;
				metrics.avg_state_age_ms = (valid_state_age_count > 0) ? (total_state_age / valid_state_age_count) : 0.0;

				// Mock 通信占位指标
				metrics.packet_loss_rate = 0.0;
				metrics.avg_latency_ms = (valid_state_age_count > 0) ? metrics.avg_state_age_ms : 1.25;
				metrics.is_mock_indicator = true;

				return metrics;
			}

			static void printReport(const PerformanceMetrics& metrics) {
				std::cout << "========== Performance & Health Metrics ==========\n";
				std::cout << " Total Logged Records : " << metrics.total_records << "\n";
				std::cout << " Conflict Frames Logged: " << metrics.total_conflicts << "\n";
				std::cout << " Total Drop Count     : " << metrics.total_drop_count << "\n";
				std::cout << " Min Safety Margin    : " << metrics.min_safety_margin << " m [MOCK PLACEHOLDER]\n";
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