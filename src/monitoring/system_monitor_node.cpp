#include "multi_uav/monitoring/system_monitor_node.hpp"
#include <algorithm>

namespace multi_uav {
	namespace monitoring {

		SystemMonitorNode::SystemMonitorNode(CsvLogger* logger)
			: logger_ptr_(logger) {}

		void SystemMonitorNode::processAlert(const core::CollisionAlert& alert) {
			AlertKey key = { alert.self_id, alert.peer_id };
			const bool valid_risk_level =
				alert.risk_level == core::CollisionRiskLevel::NONE ||
				alert.risk_level == core::CollisionRiskLevel::WARNING ||
				alert.risk_level == core::CollisionRiskLevel::CRITICAL;

			if (alert.self_id == 0 || alert.peer_id == 0 ||
				alert.self_id == alert.peer_id || !valid_risk_level ||
				(alert.active &&
					alert.risk_level == core::CollisionRiskLevel::NONE) ||
				(!alert.active &&
					alert.risk_level != core::CollisionRiskLevel::NONE)) {
				return;
			}

			auto last_sequence = last_alert_sequences_.find(key);
			if (last_sequence != last_alert_sequences_.end() &&
				alert.sequence_number <= last_sequence->second) {
				return;
			}
			last_alert_sequences_[key] = alert.sequence_number;

			// 标记该 self_id 已经明确收到过检测/告警推送
			uavs_with_received_alerts_.insert(alert.self_id);

			// 仅在告警 active 且风险等级不为 NONE (0) 时保留在活跃表中；clear 时从中移除
			if (alert.active && static_cast<uint8_t>(alert.risk_level) != 0) {
				active_alerts_[key] = alert;
			}
			else {
				active_alerts_.erase(key);
			}
		}

		void SystemMonitorNode::processAvoidanceCommand(const core::AvoidanceCommand& command, const std::string& planner_name, uint8_t mode, double compute_time_ms) {
			if (command.uav_id == 0) {
				return;
			}

			auto existing = latest_commands_.find(command.uav_id);
			if (existing != latest_commands_.end() &&
				command.timestamp_ms <= existing->second.command.timestamp_ms) {
				return;
			}

			CommandCache cache;
			cache.command = command;
			cache.planner = planner_name;
			cache.mode = mode;
			cache.compute_time_ms = compute_time_ms;
			cache.received_timestamp_ms = command.timestamp_ms;
			latest_commands_[command.uav_id] = cache;
		}

		std::vector<UAVStatus> SystemMonitorNode::processStates(const std::vector<core::UavState>& states, uint64_t current_time_ms) {
			std::vector<UAVStatus> status_list;
			status_list.reserve(states.size());

			for (const auto& state : states) {
				UAVStatus status;
				// 1. 基础飞行状态赋值
				status.state = state;

				// 2. 计算数据延迟/新鲜度
				if (current_time_ms >= state.timestamp_ms) {
					status.state_age_ms = static_cast<int64_t>(current_time_ms - state.timestamp_ms);
				}
				else {
					status.state_age_ms = 0;
				}

				// 3. 多 Peer 告警聚合与状态转换逻辑
				core::CollisionAlert best_alert;
				bool has_active_alert = false;

				for (const auto& kv : active_alerts_) {
					if (kv.first.first == state.uav_id) {
						const auto& alert = kv.second;
						if (!has_active_alert) {
							best_alert = alert;
							has_active_alert = true;
						}
						else {
							// 比较并保留最高风险等级 (CRITICAL > WARNING > NONE)
							if (static_cast<uint8_t>(alert.risk_level) > static_cast<uint8_t>(best_alert.risk_level)) {
								best_alert = alert;
							}
						}
					}
				}

				if (has_active_alert) {
					status.conflict = static_cast<uint8_t>(best_alert.risk_level);
					status.risk_level = static_cast<uint8_t>(best_alert.risk_level);
					status.tcpa_s = best_alert.tcpa_s;
					status.dcpa_m = best_alert.dcpa_3d_m;
				}
				else {
					// 判断是否曾经收到过关于此 UAV 的检测/告警事件
					if (uavs_with_received_alerts_.find(state.uav_id) != uavs_with_received_alerts_.end()) {
						// 已经收到过检测/告警，且当前所有 active pair 均已清除 -> 输出 0 (NONE)
						status.conflict = 0;
						status.risk_level = 0;
					}
					else {
						// 从未收到过任何检测结果 -> 保持 255 (UNKNOWN)
						status.conflict = 255;
						status.risk_level = 0;
					}
				}

				// 4. 融合最新的避障指令数据并校验时效
				auto cmd_it = latest_commands_.find(state.uav_id);
				if (cmd_it != latest_commands_.end()) {
					const auto& cmd_cache = cmd_it->second;
					// 判定指令是否依然新鲜（未超时）
					if (current_time_ms >= cmd_cache.received_timestamp_ms &&
						(current_time_ms - cmd_cache.received_timestamp_ms) <= COMMAND_TIMEOUT_MS) {

						status.planner = cmd_cache.planner;
						status.mode = cmd_cache.mode;
						status.avoidance_active = cmd_cache.command.active;
						status.compute_time_ms = cmd_cache.compute_time_ms;
						status.command_timestamp_ms = cmd_cache.command.timestamp_ms;

						if (cmd_cache.command.active) {
							// 基于显式定义的预测时域 (PREDICTION_HORIZON_S) 推算目标点
							status.target_position.east_m = state.position.east_m + cmd_cache.command.desired_velocity.east_mps * PREDICTION_HORIZON_S;
							status.target_position.north_m = state.position.north_m + cmd_cache.command.desired_velocity.north_mps * PREDICTION_HORIZON_S;
							status.target_position.up_m = state.position.up_m + cmd_cache.command.desired_velocity.up_mps * PREDICTION_HORIZON_S;
						}
					}
				}

				status_list.push_back(status);

				// 5. 若日志对象已初始化，写入 CSV
				if (logger_ptr_) {
					logger_ptr_->logStatus(status);
				}
			}

			latest_statuses_ = status_list;
			return latest_statuses_;
		}
		const std::vector<UAVStatus>&
			SystemMonitorNode::latestStatuses() const
		{
			return latest_statuses_;
		}

		std::vector<core::CollisionAlert>
			SystemMonitorNode::activeAlerts() const
		{
			std::vector<core::CollisionAlert> alerts;
			alerts.reserve(active_alerts_.size());

			for (const auto& entry : active_alerts_) {
				alerts.push_back(entry.second);
			}

			return alerts;
		}

	} // namespace monitoring
} // namespace multi_uav
