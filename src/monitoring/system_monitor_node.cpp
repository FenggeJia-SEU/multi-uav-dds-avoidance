#include "multi_uav/monitoring/system_monitor_node.hpp"

namespace multi_uav {
	namespace monitoring {

		SystemMonitorNode::SystemMonitorNode(CsvLogger* logger)
			: logger_ptr_(logger) {}

		void SystemMonitorNode::processAlert(const core::CollisionAlert& alert) {
			// 保存当前无人机最新的碰撞告警
			latest_alerts_[alert.self_id] = alert;
		}

		void SystemMonitorNode::processAvoidanceCommand(const core::AvoidanceCommand& command, const std::string& planner_name, uint8_t mode, double compute_time_ms) {
			CommandCache cache;
			cache.command = command;
			cache.planner = planner_name;
			cache.mode = mode;
			cache.compute_time_ms = compute_time_ms;
			latest_commands_[command.uav_id] = cache;
		}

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

				// 3. 融合最新的碰撞告警数据 (CollisionAlert)
				auto alert_it = latest_alerts_.find(state.uav_id);
				if (alert_it != latest_alerts_.end() && alert_it->second.active) {
					const auto& alert = alert_it->second;
					status.conflict = static_cast<uint8_t>(alert.risk_level);
					status.tcpa_s = alert.tcpa_s;
					status.dcpa_m = alert.dcpa_3d_m;
				}

				// 4. 融合最新的避障指令数据 (AvoidanceCommand)
				auto cmd_it = latest_commands_.find(state.uav_id);
				if (cmd_it != latest_commands_.end()) {
					const auto& cmd_cache = cmd_it->second;
					status.planner = cmd_cache.planner;
					status.mode = cmd_cache.mode;
					status.compute_time_ms = cmd_cache.compute_time_ms;

					if (cmd_cache.command.active) {
						// 预测一秒后的目标点位置
						status.target_position.east_m = state.position.east_m + cmd_cache.command.desired_velocity.east_mps;
						status.target_position.north_m = state.position.north_m + cmd_cache.command.desired_velocity.north_mps;
						status.target_position.up_m = state.position.up_m + cmd_cache.command.desired_velocity.up_mps;
					}
				}

				status_list.push_back(status);

				// 5. 若日志对象已初始化，则调用 logStatus 写入 CSV
				if (logger_ptr_) {
					logger_ptr_->logStatus(status);
				}
			}

			return status_list;
		}

	} // namespace monitoring
} // namespace multi_uav