#include "multi_uav/monitoring/system_monitor_node.hpp"

namespace multi_uav {
	namespace monitoring {

		SystemMonitorNode::SystemMonitorNode(communication::ICommunication* comm, CsvLogger* logger)
			: comm_ptr_(comm), logger_ptr_(logger) {}

		std::vector<UAVStatus> SystemMonitorNode::spinOnce(uint64_t current_time_ms) {
			std::vector<UAVStatus> status_list;

			if (!comm_ptr_) {
				return status_list;
			}

			// 调用真实的 ICommunication 接口拉取接收到的无人机状态
			std::vector<core::UavState> states = comm_ptr_->takeReceivedStates();

			for (const auto& state : states) {
				UAVStatus status;
				status.state = state;

				// 计算数据延迟/新鲜度 (state_age_ms = 当前系统时间 - 数据时间戳)
				if (current_time_ms >= state.timestamp_ms) {
					status.state_age_ms = static_cast<int64_t>(current_time_ms - state.timestamp_ms);
				}
				else {
					status.state_age_ms = 0; // 防护机制：处理时钟不同步
				}

				status_list.push_back(status);

				// 若日志对象已初始化，则调用 logStatus 写入 CSV
				if (logger_ptr_) {
					logger_ptr_->logStatus(status);
				}
			}

			return status_list;
		}

	} // namespace monitoring
} // namespace multi_uav