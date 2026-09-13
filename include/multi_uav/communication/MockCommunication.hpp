#pragma once

#include <mutex>
#include <vector>
#include "multi_uav/communication/EnvironmentMapInbox.hpp"
#include "multi_uav/communication/FormationCommandInbox.hpp"
#include "multi_uav/communication/ObjectDetectionInbox.hpp"
#include <cstdint>
#include <map>
#include <utility>

#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/communication/IStateReceiveStatisticsSource.hpp"
#include "multi_uav/communication/ICommunicationHealthSource.hpp"
#include "multi_uav/communication/IMonitoringEventSource.hpp"

namespace multi_uav
{
	namespace communication
	{

		/**
		 * @brief 不依赖 ZRDDS 的本地模拟通信实现。
		 *
		 * 同一个进程中可以创建多个 MockCommunication 对象，
		 * 每个对象表示一个无人机通信节点。
		 *
		 * 某个节点发布状态后，状态会通过内存模拟总线发送给
		 * 其他已经启动的节点，用于前期算法开发和联调。
		 */
		class MockCommunication final :
			public ICommunication,
			public IStateReceiveStatisticsSource,
			public ICommunicationHealthSource,
			public IMonitoringEventSource
		{
		public:
            bool publishObjectDetection(
                const core::ObjectDetection& detection) override;
            std::vector<core::ObjectDetection>
                takeObjectDetections() override;
            bool publishEnvironmentMapFeature(
                const core::EnvironmentMapFeature& feature) override;
            std::vector<core::EnvironmentMapFeature>
                takeEnvironmentMapFeatures() override;
            bool publishFormationCommand(const core::FormationCommand& command) override;
            bool takeLatestFormationCommand(core::UavId expected_leader_id, core::TimestampMs now_ms,
                                            core::FormationCommand& output) override;
            bool takeLatestFormationCommandFor(core::UavId target_uav_id,
                core::UavId expected_leader_id, core::TimestampMs now_ms,
                core::FormationCommand& output) override;
			MockCommunication();

			~MockCommunication() override;

			// 通信对象包含互斥锁和节点注册状态，因此禁止复制。
			MockCommunication(const MockCommunication&) = delete;
			MockCommunication& operator=(const MockCommunication&) = delete;

			bool start(core::UavId local_uav_id) override;

			void stop() override;

			bool publishState(
				const core::UavState& state
			) override;

			std::vector<core::UavState> takeReceivedStates() override;

			StateReceiveStatistics
				takeStateReceiveStatistics() override;

			CommunicationHealthSnapshot
				takeCommunicationHealth() override;

			// Test helper: inject communication health events.
			void reportDeadlineMiss(
				CommunicationTopic topic,
				core::TimestampMs timestamp_ms
			);

			void reportLivelinessChange(
				CommunicationTopic topic,
				bool alive,
				core::TimestampMs timestamp_ms
			);

			bool publishCollisionAlert(
				const core::CollisionAlert& alert
			) override;

			std::vector<core::CollisionAlert>
				takeReceivedCollisionAlerts() override;

			bool publishMissionCommand(
				const core::MissionCommand& command
			) override;

			bool takeLatestMissionCommand(
				core::TimestampMs now_ms,
				core::MissionCommand& output_command
			) override;

			bool publishSystemStatus(
				const core::SystemStatus& status
			) override;

			std::vector<core::SystemStatus>
				takeReceivedSystemStatuses() override;

			bool publishAvoidanceCommand(
				const core::AvoidanceCommand& command
			) override;

			bool takeLatestAvoidanceCommand(
				core::AvoidanceCommand& output_command
			) override;

			std::vector<core::CollisionAlert>
				takeObservedCollisionAlerts() override;

			std::vector<core::AvoidanceCommand>
				takeObservedAvoidanceCommands() override;

		private:
            ObjectDetectionInbox object_detection_inbox_; // Protected by bus_mutex_.
            EnvironmentMapInbox environment_map_inbox_; // Protected by bus_mutex_.
            FormationCommandInbox formation_inbox_; // Protected by bus_mutex_.
			/**
			 * @brief 将其他节点发布的状态放入本节点接收队列。
			 */
			void enqueueState(const core::UavState& state);

			/**
             * @brief 将碰撞告警写入本节点的最新告警缓存。
             */
			void enqueueCollisionAlert(
				const core::CollisionAlert& alert);

			void enqueueMissionCommand(
				const core::MissionCommand& command);

			void enqueueSystemStatus(
				const core::SystemStatus& status);

			void enqueueAvoidanceCommand(
				const core::AvoidanceCommand& command);

			void observeCollisionAlert(
				const core::CollisionAlert& alert);

			void observeAvoidanceCommand(
				const core::AvoidanceCommand& command);

			// 当前节点对应的无人机编号。
			core::UavId local_uav_id_;

			// 当前通信节点是否已经启动。
			bool running_;

			// 保护本节点的状态接收队列。
			std::mutex queue_mutex_;

			// 等待上层处理的其他无人机状态。
			std::vector<core::UavState> received_states_;

			// 等待监控采集的增量接收统计。
			StateReceiveStatistics pending_state_receive_statistics_;

			// 保护碰撞告警缓存和乱序判断基准。
			std::mutex collision_alert_mutex_;

			// 每个对方无人机对应的一条最新待处理告警。
			std::map<core::UavId, core::CollisionAlert>
				latest_collision_alerts_;

			// 每个告警实例最后接受的序号；take 后仍然保留。
			std::map<core::UavId, std::uint64_t>
				last_collision_alert_sequences_;

			using AlertKey = std::pair<core::UavId, core::UavId>;

			std::map<AlertKey, core::CollisionAlert>
				latest_observed_collision_alerts_;

			std::map<AlertKey, std::uint64_t>
				last_observed_collision_alert_sequences_;

			// 任务指令接收缓存。
			std::mutex mission_command_mutex_;

			core::MissionCommand latest_mission_command_;

			bool has_pending_mission_command_;

			// 发布会话内已经接收的最大任务指令序号。
			std::uint64_t last_mission_command_sequence_;

			bool has_mission_command_sequence_;

			// SYSTEM_STATUS 接收缓存及序列号去重基线。
			std::mutex system_status_mutex_;

			// 每个发布节点尚未被上层取走的一条最新系统状态。
			std::map<std::uint32_t, core::SystemStatus>
				latest_system_statuses_;

			// 每个发布节点已经接收的最大状态序列号。
			std::map<std::uint32_t, std::uint64_t>
				last_system_status_sequences_;

			// 通信健康事件统计
			std::mutex health_mutex_;

			CommunicationHealthSnapshot pending_health_snapshot_;

			std::mutex command_mutex_;

			core::AvoidanceCommand latest_avoidance_command_;

			bool has_pending_avoidance_command_;

			core::TimestampMs last_avoidance_command_timestamp_;

			bool has_avoidance_command_timestamp_;

			std::map<core::UavId, core::AvoidanceCommand>
				latest_observed_avoidance_commands_;

			std::map<core::UavId, core::TimestampMs>
				last_observed_avoidance_command_timestamps_;

			// 保护进程内模拟通信总线。
			static std::mutex bus_mutex_;

			// 当前已经启动的所有 Mock 通信节点。
			static std::vector<MockCommunication*> nodes_;
		};

	} // namespace communication
} // namespace multi_uav
