#include "multi_uav/communication/MockCommunication.hpp"

#include <algorithm>
#include <utility>
#include <cmath>
#include <limits>

namespace multi_uav
{
	namespace communication
	{
		namespace
		{
			void incrementSaturated(std::uint64_t& value)
			{
				if (value < std::numeric_limits<std::uint64_t>::max())
				{
					++value;
				}
			}
		}

		// 定义进程内所有 Mock 节点共同使用的模拟通信总线。
		std::mutex MockCommunication::bus_mutex_;
		std::vector<MockCommunication*> MockCommunication::nodes_;

		MockCommunication::MockCommunication()
			: local_uav_id_(0),
			running_(false),
			has_pending_mission_command_(false),
			last_mission_command_sequence_(0),
			has_mission_command_sequence_(false),
			has_pending_avoidance_command_(false),
			last_avoidance_command_timestamp_(0),
			has_avoidance_command_timestamp_(false)
		{
		}

		MockCommunication::~MockCommunication()
		{
			stop();
		}

        bool MockCommunication::publishObjectDetection(
            const core::ObjectDetection& detection)
        {
            std::lock_guard<std::mutex> lock(bus_mutex_);
            if (!running_ || detection.source_id != local_uav_id_ ||
                !core::validObjectDetection(detection))
            {
                return false;
            }
            for (MockCommunication* node : nodes_)
            {
                if (node != nullptr && node->running_)
                {
                    node->object_detection_inbox_.enqueue(detection);
                }
            }
            return true;
        }

        std::vector<core::ObjectDetection>
            MockCommunication::takeObjectDetections()
        {
            std::lock_guard<std::mutex> lock(bus_mutex_);
            if (!running_)
            {
                return {};
            }
            return object_detection_inbox_.take();
        }

        bool MockCommunication::publishEnvironmentMapFeature(
            const core::EnvironmentMapFeature& feature)
        {
            std::lock_guard<std::mutex> lock(bus_mutex_);
            if (!running_ || feature.source_id != local_uav_id_ ||
                !core::validEnvironmentMapFeature(feature))
            {
                return false;
            }
            for (MockCommunication* node : nodes_)
            {
                if (node != nullptr && node->running_)
                {
                    node->environment_map_inbox_.enqueue(feature);
                }
            }
            return true;
        }

        std::vector<core::EnvironmentMapFeature>
            MockCommunication::takeEnvironmentMapFeatures()
        {
            std::lock_guard<std::mutex> lock(bus_mutex_);
            if (!running_)
            {
                return {};
            }
            return environment_map_inbox_.take();
        }

        bool MockCommunication::publishFormationCommand(const core::FormationCommand& c) {
            std::lock_guard<std::mutex> lock(bus_mutex_);
            if (!running_ || c.leader_uav_id != local_uav_id_ || !core::validFormationCommand(c)) return false;
            for (auto* node : nodes_) if (node && node->running_)
                node->formation_inbox_.enqueue(c);
            return true;
        }
        bool MockCommunication::takeLatestFormationCommand(core::UavId leader, core::TimestampMs now,
                                                           core::FormationCommand& output) {
            std::lock_guard<std::mutex> lock(bus_mutex_);
            return running_ && formation_inbox_.takeFor(
                local_uav_id_,leader,now,output);
        }
        bool MockCommunication::takeLatestFormationCommandFor(
                core::UavId target, core::UavId leader,
                core::TimestampMs now, core::FormationCommand& output) {
            std::lock_guard<std::mutex> lock(bus_mutex_);
            return running_ && formation_inbox_.takeFor(
                target,leader,now,output);
        }

		bool MockCommunication::start(core::UavId local_uav_id)
		{
			// 0 作为无效编号，不允许用于正式无人机节点。
			if (local_uav_id == 0)
			{
				return false;
			}

			std::lock_guard<std::mutex> lock(bus_mutex_);

			// 同一个对象不能重复启动。
			if (running_)
			{
				return false;
			}

			// 同一个模拟通信总线中不能出现重复的无人机编号。
			for (MockCommunication* node : nodes_)
			{
				if (node != nullptr &&
					node->running_ &&
					node->local_uav_id_ == local_uav_id)
				{
					return false;
				}
			}

			// A newly started communication session must not inherit health
			// events or liveliness state from a previous/inactive session.
			{
				std::lock_guard<std::mutex> health_lock(health_mutex_);
				pending_health_snapshot_ = CommunicationHealthSnapshot();
			}

			local_uav_id_ = local_uav_id;
			running_ = true;
			nodes_.push_back(this);

			return true;
		}

		void MockCommunication::stop()
		{
			std::lock_guard<std::mutex> bus_lock(bus_mutex_);

			if (!running_)
			{
				return;
			}

			nodes_.erase(
				std::remove(nodes_.begin(), nodes_.end(), this),
				nodes_.end()
			);

			running_ = false;
            object_detection_inbox_.reset();
            environment_map_inbox_.reset();
            formation_inbox_.reset();
			local_uav_id_ = 0;

			// 停止后清空尚未处理的接收数据。
			std::lock_guard<std::mutex> queue_lock(queue_mutex_);
			received_states_.clear();
			pending_state_receive_statistics_ = StateReceiveStatistics();

			std::lock_guard<std::mutex> alert_lock(
				collision_alert_mutex_);

			latest_collision_alerts_.clear();
			last_collision_alert_sequences_.clear();
			latest_observed_collision_alerts_.clear();
			last_observed_collision_alert_sequences_.clear();

			std::lock_guard<std::mutex> mission_lock(
				mission_command_mutex_);

			latest_mission_command_ = core::MissionCommand();
			has_pending_mission_command_ = false;
			last_mission_command_sequence_ = 0;
			has_mission_command_sequence_ = false;

			// 清空 SYSTEM_STATUS 接收缓存和序列号基线。
			{
				std::lock_guard<std::mutex> status_lock(
					system_status_mutex_);

				latest_system_statuses_.clear();
				last_system_status_sequences_.clear();
			}

			// Communication health belongs to the current transport session.
			// Do not leak stale Deadline/Liveliness state across stop/start.
			{
				std::lock_guard<std::mutex> health_lock(health_mutex_);
				pending_health_snapshot_ = CommunicationHealthSnapshot();
			}

			std::lock_guard<std::mutex> command_lock(command_mutex_);

			latest_avoidance_command_ = core::AvoidanceCommand();
			has_pending_avoidance_command_ = false;
			last_avoidance_command_timestamp_ = 0;
			has_avoidance_command_timestamp_ = false;
			latest_observed_avoidance_commands_.clear();
			last_observed_avoidance_command_timestamps_.clear();
		}

		bool MockCommunication::publishState(
			const core::UavState& state
		)
		{
			std::lock_guard<std::mutex> lock(bus_mutex_);

			// 只有已经启动的节点才能发布自己的状态。
			if (!running_ || state.uav_id != local_uav_id_)
			{
				return false;
			}

			// 将状态发送给除发布者之外的所有已启动节点。
			for (MockCommunication* node : nodes_)
			{
				if (node != nullptr &&
					node != this &&
					node->running_)
				{
					node->enqueueState(state);
				}
			}

			return true;
		}

		std::vector<core::UavState>
			MockCommunication::takeReceivedStates()
		{
			std::vector<core::UavState> result;

			std::lock_guard<std::mutex> lock(queue_mutex_);

			// swap 可以取出全部消息，并同时清空内部接收队列。
			result.swap(received_states_);

			return result;
		}

		StateReceiveStatistics
			MockCommunication::takeStateReceiveStatistics()
		{
			std::lock_guard<std::mutex> lock(queue_mutex_);

			const StateReceiveStatistics result =
				pending_state_receive_statistics_;
			pending_state_receive_statistics_ =
				StateReceiveStatistics();

			return result;
		}


		CommunicationHealthSnapshot
			MockCommunication::takeCommunicationHealth()
		{
			std::lock_guard<std::mutex> lock(
				health_mutex_);

			const CommunicationHealthSnapshot result =
				pending_health_snapshot_;

			// Deadline misses are incremental events and are consumed by take.
			pending_health_snapshot_.deadline_status.clear();

			// Liveliness is both an event stream and a current-state baseline.
			// Consume only the incremental change count while preserving the
			// latest alive state and its transition timestamp for later cycles.
			for (auto& status :
				pending_health_snapshot_.liveliness_status)
			{
				status.change_count = 0;
			}

			return result;
		}

void MockCommunication::reportDeadlineMiss(
        CommunicationTopic topic,
        core::TimestampMs timestamp_ms)
{
        std::lock_guard<std::mutex> lock(
                health_mutex_);

        for (auto& status :
                pending_health_snapshot_.deadline_status)
        {
                if (status.topic == topic)
                {
                        incrementSaturated(
                                status.missed_count);

                        status.last_missed_timestamp =
                                timestamp_ms;
                        return;
                }
        }

        DeadlineStatus status;

        status.topic = topic;
        status.missed_count = 1;
        status.last_missed_timestamp = timestamp_ms;

        pending_health_snapshot_.deadline_status.push_back(
                status);
}
void MockCommunication::reportLivelinessChange(
        CommunicationTopic topic,
        bool alive,
        core::TimestampMs timestamp_ms)
{
        std::lock_guard<std::mutex> lock(
                health_mutex_);

        for (auto& status :
                pending_health_snapshot_.liveliness_status)
        {
                if (status.topic == topic)
                {
                        status.alive = alive;

                        incrementSaturated(
                                status.change_count);

                        status.last_change_timestamp =
                                timestamp_ms;

                        return;
                }
        }

        LivelinessStatus status;

        status.topic = topic;
        status.alive = alive;
        status.change_count = 1;
        status.last_change_timestamp = timestamp_ms;

        pending_health_snapshot_.liveliness_status.push_back(
                status);
}

		bool MockCommunication::publishCollisionAlert(
			const core::CollisionAlert& alert)
		{
			std::lock_guard<std::mutex> lock(bus_mutex_);

			if (!running_ ||
				alert.self_id == 0 ||
				alert.peer_id == 0 ||
				alert.self_id != local_uav_id_ ||
				alert.self_id == alert.peer_id)
			{
				return false;
			}

			if (alert.risk_level != core::CollisionRiskLevel::NONE &&
				alert.risk_level != core::CollisionRiskLevel::WARNING &&
				alert.risk_level != core::CollisionRiskLevel::CRITICAL)
			{
				return false;
			}

			// 活动告警必须具有风险等级，解除告警必须为 NONE。
			if ((!alert.active &&
				alert.risk_level != core::CollisionRiskLevel::NONE) ||
				(alert.active &&
					alert.risk_level == core::CollisionRiskLevel::NONE))
			{
				return false;
			}

			for (MockCommunication* node : nodes_)
			{
				if (node == nullptr || !node->running_)
				{
					continue;
				}

				node->observeCollisionAlert(alert);

				if (node->local_uav_id_ == alert.self_id)
				{
					node->enqueueCollisionAlert(alert);
				}
			}

			// 与 DDS Writer 保持一致：写入成功不要求提前存在业务消费者。
			return true;
		}

		std::vector<core::CollisionAlert>
			MockCommunication::takeReceivedCollisionAlerts()
		{
			std::vector<core::CollisionAlert> result;

			std::lock_guard<std::mutex> lock(
				collision_alert_mutex_);

			result.reserve(latest_collision_alerts_.size());

			for (const auto& entry : latest_collision_alerts_)
			{
				result.push_back(entry.second);
			}

			// 清空待处理告警，但保留序号基准以拒绝延迟旧消息。
			latest_collision_alerts_.clear();

			return result;
		}

		std::vector<core::CollisionAlert>
			MockCommunication::takeObservedCollisionAlerts()
		{
			std::vector<core::CollisionAlert> result;

			std::lock_guard<std::mutex> lock(
				collision_alert_mutex_);

			result.reserve(
				latest_observed_collision_alerts_.size());

			for (const auto& entry :
				latest_observed_collision_alerts_)
			{
				result.push_back(entry.second);
			}

			latest_observed_collision_alerts_.clear();
			return result;
		}

		bool MockCommunication::publishMissionCommand(
			const core::MissionCommand& command)
		{
			std::lock_guard<std::mutex> lock(bus_mutex_);

			if (!running_ ||
				command.mission_id == 0 ||
				command.sequence_number == 0 ||
				command.valid_until_ms <= command.timestamp_ms)
			{
				return false;
			}

			// NONE 以及越界枚举值都不能作为可执行任务指令。
			switch (command.command_type)
			{
			case core::MissionCommandType::START:
			case core::MissionCommandType::PAUSE:
			case core::MissionCommandType::RESUME:
			case core::MissionCommandType::ABORT:
			case core::MissionCommandType::RETURN_HOME:
				break;

			default:
				return false;
			}

			for (MockCommunication* node : nodes_)
			{
				if (node != nullptr &&
					node->running_ &&
					(command.target_uav_id == 0 ||
						node->local_uav_id_ ==
						command.target_uav_id))
				{
					node->enqueueMissionCommand(command);
				}
			}

			// 与 DDS Writer 保持一致：没有匹配节点时写入仍可成功。
			return true;
		}

		bool MockCommunication::takeLatestMissionCommand(
			core::TimestampMs now_ms,
			core::MissionCommand& output_command)
		{
			std::lock_guard<std::mutex> lock(
				mission_command_mutex_);

			if (!has_pending_mission_command_)
			{
				return false;
			}

			// 无论有效与否，本次取出都会消费待处理缓存。
			has_pending_mission_command_ = false;

			if (latest_mission_command_.timestamp_ms > now_ms ||
				now_ms > latest_mission_command_.valid_until_ms)
			{
				return false;
			}

			output_command = latest_mission_command_;
			return true;
		}

		bool MockCommunication::publishSystemStatus(
			const core::SystemStatus& status)
		{
			std::lock_guard<std::mutex> lock(bus_mutex_);

			if (!running_ ||
				status.reporter_id == 0 ||
				status.reporter_id != local_uav_id_)
			{
				return false;
			}

			switch (status.health_level)
			{
			case core::SystemHealthLevel::UNKNOWN:
			case core::SystemHealthLevel::HEALTHY:
			case core::SystemHealthLevel::DEGRADED:
			case core::SystemHealthLevel::CRITICAL:
				break;

			default:
				return false;
			}

			if (!std::isfinite(status.max_compute_time_ms) ||
				status.max_compute_time_ms < 0.0)
			{
				return false;
			}

			// SYSTEM_STATUS 是广播消息，所有运行中的节点都可以接收，
			// 包括发布节点自身。
			for (MockCommunication* node : nodes_)
			{
				if (node != nullptr && node->running_)
				{
					node->enqueueSystemStatus(status);
				}
			}

			// 与 DDS Writer 语义一致：没有远端订阅者时写入仍可成功。
			return true;
		}

		std::vector<core::SystemStatus>
			MockCommunication::takeReceivedSystemStatuses()
		{
			std::vector<core::SystemStatus> result;

			std::lock_guard<std::mutex> lock(
				system_status_mutex_);

			result.reserve(latest_system_statuses_.size());

			for (const auto& entry : latest_system_statuses_)
			{
				result.push_back(entry.second);
			}

			// 清空待处理状态，但保留序列号基线，
			// 防止已经取走的旧消息被重新接收。
			latest_system_statuses_.clear();

			return result;
		}

		bool MockCommunication::publishAvoidanceCommand(
			const core::AvoidanceCommand& command)
		{
			std::lock_guard<std::mutex> lock(bus_mutex_);

			if (!running_ || command.uav_id == 0)
			{
				return false;
			}

			for (MockCommunication* node : nodes_)
			{
				if (node == nullptr || !node->running_)
				{
					continue;
				}

				node->observeAvoidanceCommand(command);

				if (node->local_uav_id_ == command.uav_id)
				{
					node->enqueueAvoidanceCommand(command);
				}
			}

			// DDS write may succeed even when no matching reader exists.
			return true;
		}

		bool MockCommunication::takeLatestAvoidanceCommand(
			core::AvoidanceCommand& output_command)
		{
			std::lock_guard<std::mutex> lock(command_mutex_);

			if (!has_pending_avoidance_command_)
			{
				return false;
			}

			output_command = latest_avoidance_command_;
			has_pending_avoidance_command_ = false;

			return true;
		}

		std::vector<core::AvoidanceCommand>
			MockCommunication::takeObservedAvoidanceCommands()
		{
			std::vector<core::AvoidanceCommand> result;

			std::lock_guard<std::mutex> lock(command_mutex_);
			result.reserve(
				latest_observed_avoidance_commands_.size());

			for (const auto& entry :
				latest_observed_avoidance_commands_)
			{
				result.push_back(entry.second);
			}

			latest_observed_avoidance_commands_.clear();
			return result;
		}

		void MockCommunication::enqueueState(
			const core::UavState& state
		)
		{
			std::lock_guard<std::mutex> lock(queue_mutex_);
			received_states_.push_back(state);
			incrementSaturated(
				pending_state_receive_statistics_.accepted_state_count);
		}

		void MockCommunication::enqueueCollisionAlert(
			const core::CollisionAlert& alert)
		{
			std::lock_guard<std::mutex> lock(
				collision_alert_mutex_);

			auto last_sequence =
				last_collision_alert_sequences_.find(alert.peer_id);

			if (last_sequence ==
				last_collision_alert_sequences_.end() ||
				alert.sequence_number > last_sequence->second)
			{
				last_collision_alert_sequences_[alert.peer_id] =
					alert.sequence_number;

				latest_collision_alerts_[alert.peer_id] =
					alert;
			}
		}

		void MockCommunication::observeCollisionAlert(
			const core::CollisionAlert& alert)
		{
			std::lock_guard<std::mutex> lock(
				collision_alert_mutex_);

			const AlertKey key(alert.self_id, alert.peer_id);
			auto last_sequence =
				last_observed_collision_alert_sequences_.find(key);

			if (last_sequence ==
				last_observed_collision_alert_sequences_.end() ||
				alert.sequence_number > last_sequence->second)
			{
				last_observed_collision_alert_sequences_[key] =
					alert.sequence_number;
				latest_observed_collision_alerts_[key] = alert;
			}
		}

		void MockCommunication::enqueueMissionCommand(
			const core::MissionCommand& command)
		{
			std::lock_guard<std::mutex> lock(
				mission_command_mutex_);

			if (!has_mission_command_sequence_ ||
				command.sequence_number >
				last_mission_command_sequence_)
			{
				latest_mission_command_ = command;
				last_mission_command_sequence_ =
					command.sequence_number;
				has_mission_command_sequence_ = true;
				has_pending_mission_command_ = true;
			}
		}

		void MockCommunication::enqueueSystemStatus(
			const core::SystemStatus& status)
		{
			std::lock_guard<std::mutex> lock(
				system_status_mutex_);

			auto last_sequence =
				last_system_status_sequences_.find(
					status.reporter_id);

			if (last_sequence ==
				last_system_status_sequences_.end() ||
				status.sequence_number > last_sequence->second)
			{
				last_system_status_sequences_[
					status.reporter_id] =
					status.sequence_number;

					latest_system_statuses_[
						status.reporter_id] = status;
			}
		}

		void MockCommunication::enqueueAvoidanceCommand(
			const core::AvoidanceCommand& command)
		{
			std::lock_guard<std::mutex> lock(command_mutex_);

			if (!has_avoidance_command_timestamp_ ||
				command.timestamp_ms > last_avoidance_command_timestamp_)
			{
				latest_avoidance_command_ = command;
				last_avoidance_command_timestamp_ = command.timestamp_ms;
				has_avoidance_command_timestamp_ = true;
				has_pending_avoidance_command_ = true;
			}
		}

		void MockCommunication::observeAvoidanceCommand(
			const core::AvoidanceCommand& command)
		{
			std::lock_guard<std::mutex> lock(command_mutex_);

			auto last_timestamp =
				last_observed_avoidance_command_timestamps_.find(
					command.uav_id);

			if (last_timestamp ==
				last_observed_avoidance_command_timestamps_.end() ||
				command.timestamp_ms > last_timestamp->second)
			{
				last_observed_avoidance_command_timestamps_[
					command.uav_id] = command.timestamp_ms;
				latest_observed_avoidance_commands_[
					command.uav_id] = command;
			}
		}

	} // namespace communication
} // namespace multi_uav
