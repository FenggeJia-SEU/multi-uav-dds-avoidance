#ifndef MULTI_UAV_MONITORING_SYSTEM_MONITOR_NODE_HPP_
#define MULTI_UAV_MONITORING_SYSTEM_MONITOR_NODE_HPP_

#include <vector>
#include <cstdint>

#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/monitoring/csv_logger.hpp"
#include "multi_uav/monitoring/system_monitor.hpp"

namespace multi_uav {
	namespace monitoring {

		class SystemMonitorNode {
		public:
			SystemMonitorNode(communication::ICommunication* comm, CsvLogger* logger);
			~SystemMonitorNode() = default;

			// 单次轮询接收状态、计算 State Age 延迟并写入 CSV 日志
			std::vector<UAVStatus> spinOnce(uint64_t current_time_ms);

		private:
			communication::ICommunication* comm_ptr_;
			CsvLogger* logger_ptr_;
		};

	} // namespace monitoring
} // namespace multi_uav

#endif // MULTI_UAV_MONITORING_SYSTEM_MONITOR_NODE_HPP_