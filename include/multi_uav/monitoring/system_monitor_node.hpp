#ifndef MULTI_UAV_MONITORING_SYSTEM_MONITOR_NODE_HPP_
#define MULTI_UAV_MONITORING_SYSTEM_MONITOR_NODE_HPP_

#include <vector>
#include <cstdint>

#include "multi_uav/monitoring/csv_logger.hpp"
#include "multi_uav/monitoring/system_monitor.hpp"

namespace multi_uav {
	namespace monitoring {

		class SystemMonitorNode {
		public:
			explicit SystemMonitorNode(CsvLogger* logger = nullptr);
			~SystemMonitorNode() = default;

			// 设置/更换日志记录器
			void setLogger(CsvLogger* logger) { logger_ptr_ = logger; }

			// 接收外部分发的 UavState 批次数据，计算 State Age 并记录 CSV，不强占/消费通信接口
			std::vector<UAVStatus> processStates(const std::vector<core::UavState>& states, uint64_t current_time_ms);

		private:
			CsvLogger* logger_ptr_;
		};

	} // namespace monitoring
} // namespace multi_uav

#endif // MULTI_UAV_MONITORING_SYSTEM_MONITOR_NODE_HPP_