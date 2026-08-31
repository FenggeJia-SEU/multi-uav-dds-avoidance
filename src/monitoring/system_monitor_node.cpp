#include "multi_uav/monitoring/system_monitor_node.hpp"

namespace multi_uav {
	namespace monitoring {

		SystemMonitorNode::SystemMonitorNode(CsvLogger* logger)
			: logger_ptr_(logger) {}

		std::vector<UAVStatus> SystemMonitorNode::processStates(const std::vector<core::UavState>& states, uint64_t current_time_ms) {
			std::vector<UAVStatus> status_list;
			status_list.reserve(states.size());

			for (const auto& state : states) {
				UAVStatus status;
				// 1. 基础飞行状态赋值
				status.state = state;

				// 2. 计算数据延迟/新鲜度 (state_age_ms = 当前系统时间 - 数据时间戳)
				if (current_time_ms >= state.timestamp_ms) {
					status.state_age_ms = static_cast<int64_t>(current_time_ms - state.timestamp_ms);
				}
				else {
					status.state_age_ms = 0; // 防护机制：处理系统时钟不同步或未来的时间戳
				}

				// 3. 其他字段如 target_position({-999,-999,-999}), planner("UNKNOWN"), mode(255), conflict(255), 
				//    tcpa_s(-1.0), dcpa_m(-1.0), min_separation_m(-1.0), 
				//    drop_count(-1), compute_time_ms(-1.0) 均为 UAVStatus 默认值的正确无效语义。

				status_list.push_back(status);

				// 4. 若日志对象已初始化，则调用 logStatus 写入 CSV
				if (logger_ptr_) {
					logger_ptr_->logStatus(status);
				}
			}

			return status_list;
		}

	} // namespace monitoring
} // namespace multi_uav