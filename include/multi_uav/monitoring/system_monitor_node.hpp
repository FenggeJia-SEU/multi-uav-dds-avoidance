#ifndef MULTI_UAV_MONITORING_SYSTEM_MONITOR_NODE_HPP_
#define MULTI_UAV_MONITORING_SYSTEM_MONITOR_NODE_HPP_

#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <map>
#include <cstdint>
#include <utility>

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
			void processAvoidanceCommand(const core::AvoidanceCommand& command, const std::string& planner_name = "UNKNOWN", uint8_t mode = 255, double compute_time_ms = -1.0);

			// 接收外部分发的 UavState 批次数据，计算 State Age，融合告警与避障数据，并记录 CSV
			std::vector<UAVStatus> processStates(const std::vector<core::UavState>& states, uint64_t current_time_ms);
			/**
 * @brief 返回最近一次状态处理结果。
 *
 * 仅提供只读访问，不触碰内部告警和命令缓存。
 * frontend 或其他展示层可使用该接口获取当前监控视图。
 */
			const std::vector<UAVStatus>& latestStatuses() const;
			std::vector<core::CollisionAlert> activeAlerts() const;

		private:
			CsvLogger* logger_ptr_;
			std::vector<UAVStatus> latest_statuses_;

			// 1. 告警以 (self_id, peer_id) 作为 Key 进行多 Pair 分离管理
			using AlertKey = std::pair<core::UavId, core::UavId>;
			std::map<AlertKey, core::CollisionAlert> active_alerts_;
			std::map<AlertKey, std::uint64_t> last_alert_sequences_;

			// 2. 记录是否为该 UAV 接收过碰撞告警/检测结果
			std::unordered_set<core::UavId> uavs_with_received_alerts_;

			// 3. 指令缓存增加接收时间戳，支持过期失效逻辑
			struct CommandCache {
				core::AvoidanceCommand command;
				std::string planner = "UNKNOWN";
				uint8_t mode = 255;
				double compute_time_ms = -1.0;
				uint64_t received_timestamp_ms = 0;
			};
			std::unordered_map<core::UavId, CommandCache> latest_commands_;

			// 与执行链冻结语义一致：300 ms 有效，301 ms 起失效。
			static constexpr uint64_t COMMAND_TIMEOUT_MS = 300;

			// 显式定义的预测时域 (1.0 秒)
			static constexpr double PREDICTION_HORIZON_S = 1.0;
		};

	} // namespace monitoring
} // namespace multi_uav

#endif // MULTI_UAV_MONITORING_SYSTEM_MONITOR_NODE_HPP_
