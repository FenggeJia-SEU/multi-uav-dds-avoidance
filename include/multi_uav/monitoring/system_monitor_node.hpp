#ifndef MULTI_UAV_MONITORING_SYSTEM_MONITOR_NODE_HPP_
#define MULTI_UAV_MONITORING_SYSTEM_MONITOR_NODE_HPP_

#include <vector>
#include <unordered_map>
#include <cstdint>

#include "multi_uav/monitoring/csv_logger.hpp"
#include "multi_uav/monitoring/system_monitor.hpp"
#include "multi_uav/core/Types.hpp"

namespace multi_uav {
	namespace monitoring {

		class SystemMonitorNode {
		public:
			explicit SystemMonitorNode(CsvLogger* logger = nullptr);
			~SystemMonitorNode() = default;

			// 设置/更换日志记录器
			void setLogger(CsvLogger* logger) { logger_ptr_ = logger; }

			// 接收碰撞告警事件并缓存
			void processAlert(const core::CollisionAlert& alert);

			// 接收避障控制指令及算法元信息并缓存
			void processAvoidanceCommand(const core::AvoidanceCommand& command, const std::string& planner_name, uint8_t mode, double compute_time_ms);

			// 接收外部分发的 UavState 批次数据，计算 State Age，融合告警与避障数据，并记录 CSV
			std::vector<UAVStatus> processStates(const std::vector<core::UavState>& states, uint64_t current_time_ms);

		private:
			CsvLogger* logger_ptr_;

			// 最新告警与指令缓存字典（Key 为 uav_id）
			std::unordered_map<core::UavId, core::CollisionAlert> latest_alerts_;

			struct CommandCache {
				core::AvoidanceCommand command;
				std::string planner = "UNKNOWN";
				uint8_t mode = 255;
				double compute_time_ms = -1.0;
			};
			std::unordered_map<core::UavId, CommandCache> latest_commands_;
		};

	} // namespace monitoring
} // namespace multi_uav

#endif // MULTI_UAV_MONITORING_SYSTEM_MONITOR_NODE_HPP_