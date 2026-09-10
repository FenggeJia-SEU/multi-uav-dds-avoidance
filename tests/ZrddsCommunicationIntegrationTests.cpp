#include <chrono>
#include <cstring>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <atomic>
#include <limits>
#include <string>
#include <thread>
#include <vector>

#define NOMINMAX
#include <windows.h>

#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/communication/ICommunicationHealthSource.hpp"
#include "multi_uav/communication/IMonitoringEventSource.hpp"
#include "multi_uav/core/Types.hpp"

namespace
{

	using multi_uav::communication::ZrddsCommunication;
	using multi_uav::communication::StateReceiveStatistics;
	using multi_uav::communication::CommunicationHealthSnapshot;
	using multi_uav::communication::CommunicationTopic;
	using multi_uav::communication::ICommunicationHealthSource;
	using multi_uav::communication::IMonitoringEventSource;
	using multi_uav::core::UavState;
	using multi_uav::core::AvoidanceCommand;
	using multi_uav::core::CollisionAlert;
	using multi_uav::core::CollisionRiskLevel;
	using multi_uav::core::MissionCommand;
	using multi_uav::core::MissionCommandType;
	using multi_uav::core::SystemStatus;
	using multi_uav::core::SystemHealthLevel;

	bool sameState(
		const UavState& lhs,
		const UavState& rhs)
	{
		return
			lhs.uav_id == rhs.uav_id &&
			lhs.timestamp_ms == rhs.timestamp_ms &&
			lhs.position.east_m == rhs.position.east_m &&
			lhs.position.north_m == rhs.position.north_m &&
			lhs.position.up_m == rhs.position.up_m &&
			lhs.velocity.east_mps == rhs.velocity.east_mps &&
			lhs.velocity.north_mps == rhs.velocity.north_mps &&
			lhs.velocity.up_mps == rhs.velocity.up_mps;
	}

	bool containsState(
		const std::vector<UavState>& states,
		const UavState& expected)
	{
		for (const UavState& state : states)
		{
			if (sameState(state, expected))
			{
				return true;
			}
		}

		return false;
	}

	bool containsUavId(
		const std::vector<UavState>& states,
		multi_uav::core::UavId uav_id)
	{
		for (const UavState& state : states)
		{
			if (state.uav_id == uav_id)
			{
				return true;
			}
		}

		return false;
	}

	bool hasAliveLiveliness(
		const CommunicationHealthSnapshot& snapshot,
		CommunicationTopic topic)
	{
		for (const auto& status : snapshot.liveliness_status)
		{
			if (status.topic == topic && status.alive)
			{
				return true;
			}
		}

		return false;
	}

	bool waitForInitialLiveliness(
		ICommunicationHealthSource& source)
	{
		const int max_attempts = 30;

		for (int attempt = 0; attempt < max_attempts; ++attempt)
		{
			const CommunicationHealthSnapshot snapshot =
				source.takeCommunicationHealth();

			if (hasAliveLiveliness(snapshot, CommunicationTopic::UAV_STATE) &&
				hasAliveLiveliness(snapshot, CommunicationTopic::SYSTEM_STATUS))
			{
				return true;
			}

			std::this_thread::sleep_for(std::chrono::milliseconds(100));
		}

		return false;
	}

	bool hasDeadlineMiss(
		const CommunicationHealthSnapshot& snapshot,
		CommunicationTopic topic)
	{
		for (const auto& status : snapshot.deadline_status)
		{
			if (status.topic == topic && status.missed_count > 0)
			{
				return true;
			}
		}

		return false;
	}

	bool waitForDeadlineMisses(
		ICommunicationHealthSource& source)
	{
		bool saw_uav_state = false;
		bool saw_system_status = false;
		const int max_attempts = 45;

		for (int attempt = 0; attempt < max_attempts; ++attempt)
		{
			const CommunicationHealthSnapshot snapshot =
				source.takeCommunicationHealth();

			saw_uav_state = saw_uav_state ||
				hasDeadlineMiss(snapshot, CommunicationTopic::UAV_STATE);
			saw_system_status = saw_system_status ||
				hasDeadlineMiss(snapshot, CommunicationTopic::SYSTEM_STATUS);

			if (saw_uav_state && saw_system_status)
			{
				return true;
			}

			std::this_thread::sleep_for(std::chrono::milliseconds(100));
		}

		return false;
	}

	bool healthSnapshotEmpty(
		const CommunicationHealthSnapshot& snapshot)
	{
		return snapshot.deadline_status.empty() &&
			snapshot.liveliness_status.empty();
	}

	bool healthDeltasDrainedAndBaselineRetained(
		const CommunicationHealthSnapshot& snapshot)
	{
		if (!snapshot.deadline_status.empty())
		{
			return false;
		}

		bool saw_uav_state = false;
		bool saw_system_status = false;

		for (const auto& status : snapshot.liveliness_status)
		{
			if (!status.alive || status.change_count != 0)
			{
				continue;
			}

			saw_uav_state = saw_uav_state ||
				status.topic == CommunicationTopic::UAV_STATE;
			saw_system_status = saw_system_status ||
				status.topic == CommunicationTopic::SYSTEM_STATUS;
		}

		return saw_uav_state && saw_system_status;
	}

	bool waitForState(
		ZrddsCommunication& sender,
		ZrddsCommunication& receiver,
		const UavState& expected)
	{
		const int max_attempts = 50;

		for (int attempt = 0; attempt < max_attempts; ++attempt)
		{
			if (!sender.publishState(expected))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			const std::vector<UavState> received =
				receiver.takeReceivedStates();

			if (containsState(received, expected))
			{
				return true;
			}
		}

		return false;
	}

	UavState makeState1()
	{
		UavState state;

		state.uav_id = 1001;
		state.timestamp_ms = 123456789;

		state.position.east_m = 10.5;
		state.position.north_m = -20.25;
		state.position.up_m = 30.75;

		state.velocity.east_mps = 4.5;
		state.velocity.north_mps = -5.25;
		state.velocity.up_mps = 6.75;

		return state;
	}

	UavState makeState2()
	{
		UavState state;

		state.uav_id = 1002;
		state.timestamp_ms = 987654321;

		state.position.east_m = -100.5;
		state.position.north_m = 200.25;
		state.position.up_m = 50.0;

		state.velocity.east_mps = -7.5;
		state.velocity.north_mps = 8.25;
		state.velocity.up_mps = -1.5;

		return state;
	}

	/**
     * @brief 构造用于真实 ZRDDS Writer 测试的避障指令。
     */
	AvoidanceCommand makeAvoidanceCommand(
		multi_uav::core::UavId target_uav_id)
	{
		AvoidanceCommand command;

		command.uav_id = target_uav_id;
		command.timestamp_ms = 246813579;
		command.active = true;

		command.desired_velocity.east_mps = 3.5;
		command.desired_velocity.north_mps = -1.25;
		command.desired_velocity.up_mps = 0.5;

		return command;
	}

	/**
 * @brief 比较两条避障指令的全部业务字段。
 */
	bool sameAvoidanceCommand(
		const AvoidanceCommand& lhs,
		const AvoidanceCommand& rhs)
	{
		return
			lhs.uav_id == rhs.uav_id &&
			lhs.timestamp_ms == rhs.timestamp_ms &&
			lhs.active == rhs.active &&
			lhs.desired_velocity.east_mps ==
			rhs.desired_velocity.east_mps &&
			lhs.desired_velocity.north_mps ==
			rhs.desired_velocity.north_mps &&
			lhs.desired_velocity.up_mps ==
			rhs.desired_velocity.up_mps;
	}

	/**
	 * @brief 重试发布，直到目标节点收到完整避障指令。
	 */
	bool waitForAvoidanceCommand(
		ZrddsCommunication& sender,
		ZrddsCommunication& receiver,
		const AvoidanceCommand& expected)
	{
		const int max_attempts = 50;

		for (int attempt = 0;
			attempt < max_attempts;
			++attempt)
		{
			if (!sender.publishAvoidanceCommand(expected))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			AvoidanceCommand received;

			if (receiver.takeLatestAvoidanceCommand(received) &&
				sameAvoidanceCommand(received, expected))
			{
				return true;
			}
		}

		return false;
	}

	/**
	 * @brief 构造用于真实 ZRDDS 收发测试的碰撞告警。
	 */
	CollisionAlert makeCollisionAlert(
		multi_uav::core::UavId self_id,
		multi_uav::core::UavId peer_id,
		std::uint64_t sequence_number)
	{
		CollisionAlert alert;

		alert.self_id = self_id;
		alert.peer_id = peer_id;
		alert.sequence_number = sequence_number;
		alert.alert_timestamp_ms = 135792468;
		alert.self_state_timestamp_ms = 135792400;
		alert.peer_state_timestamp_ms = 135792420;
		alert.active = true;
		alert.risk_level = CollisionRiskLevel::WARNING;
		alert.tcpa_s = 4.25;
		alert.dcpa_3d_m = 7.5;
		alert.horizontal_separation_m = 6.75;
		alert.vertical_separation_m = 3.25;

		return alert;
	}

	/**
	 * @brief 比较两条碰撞告警的全部业务字段。
	 */
	bool sameCollisionAlert(
		const CollisionAlert& lhs,
		const CollisionAlert& rhs)
	{
		return
			lhs.self_id == rhs.self_id &&
			lhs.peer_id == rhs.peer_id &&
			lhs.sequence_number == rhs.sequence_number &&
			lhs.alert_timestamp_ms == rhs.alert_timestamp_ms &&
			lhs.self_state_timestamp_ms ==
				rhs.self_state_timestamp_ms &&
			lhs.peer_state_timestamp_ms ==
				rhs.peer_state_timestamp_ms &&
			lhs.active == rhs.active &&
			lhs.risk_level == rhs.risk_level &&
			lhs.tcpa_s == rhs.tcpa_s &&
			lhs.dcpa_3d_m == rhs.dcpa_3d_m &&
			lhs.horizontal_separation_m ==
				rhs.horizontal_separation_m &&
			lhs.vertical_separation_m ==
				rhs.vertical_separation_m;
	}

	bool containsCollisionAlert(
		const std::vector<CollisionAlert>& alerts,
		const CollisionAlert& expected)
	{
		for (const CollisionAlert& alert : alerts)
		{
			if (sameCollisionAlert(alert, expected))
			{
				return true;
			}
		}

		return false;
	}

	/**
	 * @brief 重试发布，直到本节点收到完整碰撞告警。
	 */
	bool waitForCollisionAlert(
		ZrddsCommunication& communication,
		const CollisionAlert& expected)
	{
		const int max_attempts = 50;

		for (int attempt = 0;
			attempt < max_attempts;
			++attempt)
		{
			if (!communication.publishCollisionAlert(expected))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			const std::vector<CollisionAlert> received =
				communication.takeReceivedCollisionAlerts();

			if (containsCollisionAlert(received, expected))
			{
				return true;
			}
		}

		return false;
	}

	bool waitForObservedCollisionAlert(
		IMonitoringEventSource& source,
		const CollisionAlert& expected)
	{
		for (int attempt = 0; attempt < 50; ++attempt)
		{
			const std::vector<CollisionAlert> observed =
				source.takeObservedCollisionAlerts();

			if (containsCollisionAlert(observed, expected))
			{
				return true;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));
		}

		return false;
	}

	bool waitForObservedAvoidanceCommand(
		IMonitoringEventSource& source,
		const AvoidanceCommand& expected)
	{
		for (int attempt = 0; attempt < 50; ++attempt)
		{
			const std::vector<AvoidanceCommand> observed =
				source.takeObservedAvoidanceCommands();

			for (const AvoidanceCommand& command : observed)
			{
				if (sameAvoidanceCommand(command, expected))
				{
					return true;
				}
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));
		}

		return false;
	}

	/**
	 * @brief 验证每个 peer_id 只保留序列号最新的告警。
	 */
	bool latestCollisionAlertCacheKeepsNewest(
		ZrddsCommunication& communication)
	{
		communication.takeReceivedCollisionAlerts();

		CollisionAlert oldest =
			makeCollisionAlert(1001, 1002, 1000);

		oldest.alert_timestamp_ms += 100;
		oldest.tcpa_s = 6.0;

		CollisionAlert delayed =
			makeCollisionAlert(1001, 1002, 2000);

		delayed.alert_timestamp_ms += 200;
		delayed.tcpa_s = 5.0;

		CollisionAlert newest =
			makeCollisionAlert(1001, 1002, 3000);

		newest.alert_timestamp_ms += 300;
		newest.tcpa_s = 4.0;

		bool newest_received = false;

		for (int attempt = 0;
			attempt < 20;
			++attempt)
		{
			// 按“旧、新、延迟旧”的顺序发布，并等待 Listener
			// 依次处理样本，避免 KEEP_LAST(1) 在传输层合并连续写入。
			if (!communication.publishCollisionAlert(oldest))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			if (!communication.publishCollisionAlert(newest))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			if (!communication.publishCollisionAlert(delayed))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			const std::vector<CollisionAlert> received =
				communication.takeReceivedCollisionAlerts();

			if (containsCollisionAlert(received, newest))
			{
				if (received.size() != 1)
				{
					return false;
				}

				newest_received = true;
				break;
			}
		}

		if (!newest_received)
		{
			return false;
		}

		// 即使最新告警已经被 take，延迟旧告警也不能重新生效。
		for (int attempt = 0; attempt < 5; ++attempt)
		{
			if (!communication.publishCollisionAlert(delayed))
			{
				return false;
			}
		}

		std::this_thread::sleep_for(
			std::chrono::milliseconds(200));

		return communication.takeReceivedCollisionAlerts().empty();
	}

	/**
     * @brief 构造用于真实 ZRDDS 收发测试的任务指令。
     */
	MissionCommand makeMissionCommand(
		multi_uav::core::UavId target_uav_id,
		std::uint64_t sequence_number)
	{
		MissionCommand command;

		command.target_uav_id = target_uav_id;
		command.mission_id = 7001;
		command.sequence_number = sequence_number;
		command.timestamp_ms = 1000000;
		command.valid_until_ms = 1005000;
		command.command_type = MissionCommandType::START;

		return command;
	}

	/**
	 * @brief 比较两条任务指令的全部业务字段。
	 */
	bool sameMissionCommand(
		const MissionCommand& lhs,
		const MissionCommand& rhs)
	{
		return
			lhs.target_uav_id == rhs.target_uav_id &&
			lhs.mission_id == rhs.mission_id &&
			lhs.sequence_number == rhs.sequence_number &&
			lhs.timestamp_ms == rhs.timestamp_ms &&
			lhs.valid_until_ms == rhs.valid_until_ms &&
			lhs.command_type == rhs.command_type;
	}

	/**
	 * @brief 重试发布，直到目标节点收到完整且有效的任务指令。
	 */
	bool waitForMissionCommand(
		ZrddsCommunication& sender,
		ZrddsCommunication& receiver,
		const MissionCommand& expected,
		multi_uav::core::TimestampMs now_ms)
	{
		const int max_attempts = 50;

		for (int attempt = 0;
			attempt < max_attempts;
			++attempt)
		{
			if (!sender.publishMissionCommand(expected))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			MissionCommand received;

			if (receiver.takeLatestMissionCommand(
				now_ms,
				received) &&
				sameMissionCommand(received, expected))
			{
				return true;
			}
		}

		return false;
	}

	/**
     * @brief 重试广播，直到两个节点都收到同一条任务指令。
     */
	bool waitForBroadcastMissionCommand(
		ZrddsCommunication& sender,
		ZrddsCommunication& receiver1,
		ZrddsCommunication& receiver2,
		const MissionCommand& expected,
		multi_uav::core::TimestampMs now_ms)
	{
		const int max_attempts = 50;
		bool receiver1_received = false;
		bool receiver2_received = false;

		for (int attempt = 0;
			attempt < max_attempts;
			++attempt)
		{
			if (!sender.publishMissionCommand(expected))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			if (!receiver1_received)
			{
				MissionCommand received;

				if (receiver1.takeLatestMissionCommand(
					now_ms,
					received))
				{
					if (!sameMissionCommand(
						received,
						expected))
					{
						return false;
					}

					receiver1_received = true;
				}
			}

			if (!receiver2_received)
			{
				MissionCommand received;

				if (receiver2.takeLatestMissionCommand(
					now_ms,
					received))
				{
					if (!sameMissionCommand(
						received,
						expected))
					{
						return false;
					}

					receiver2_received = true;
				}
			}

			if (receiver1_received &&
				receiver2_received)
			{
				return true;
			}
		}

		return false;
	}

	/**
     * @brief 验证任务指令只保留全局序列号最新的样本。
     */
	bool latestMissionCommandCacheKeepsNewest(
		ZrddsCommunication& sender,
		ZrddsCommunication& receiver)
	{
		// 清除前面测试可能留下的待处理指令。
		MissionCommand received;
		receiver.takeLatestMissionCommand(
			1001000,
			received);

		MissionCommand oldest =
			makeMissionCommand(1002, 1000);
		oldest.command_type =
			MissionCommandType::PAUSE;

		MissionCommand delayed =
			makeMissionCommand(1002, 2000);
		delayed.command_type =
			MissionCommandType::RESUME;

		MissionCommand newest =
			makeMissionCommand(1002, 3000);
		newest.command_type =
			MissionCommandType::ABORT;

		bool newest_received = false;

		for (int attempt = 0;
			attempt < 20;
			++attempt)
		{
			// 按“旧、新、延迟旧”的顺序发布，并等待 Listener
			// 分别处理，避免 KEEP_LAST(1) 在传输层合并连续写入。
			if (!sender.publishMissionCommand(oldest))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			if (!sender.publishMissionCommand(newest))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			if (!sender.publishMissionCommand(delayed))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			if (receiver.takeLatestMissionCommand(
				1001000,
				received) &&
				sameMissionCommand(received, newest))
			{
				newest_received = true;
				break;
			}
		}

		if (!newest_received)
		{
			return false;
		}

		// 即使最新指令已经被 take，
		// 延迟到达的旧序列号也不能重新生效。
		for (int attempt = 0;
			attempt < 5;
			++attempt)
		{
			if (!sender.publishMissionCommand(delayed))
			{
				return false;
			}
		}

		std::this_thread::sleep_for(
			std::chrono::milliseconds(200));

		return !receiver.takeLatestMissionCommand(
			1001000,
			received);
	}

	/**
     * @brief 构造真实 ZRDDS 测试使用的系统状态。
     */
	SystemStatus makeSystemStatus(
		std::uint32_t reporter_id,
		std::uint64_t sequence_number,
		SystemHealthLevel health_level)
	{
		SystemStatus status;

		status.reporter_id = reporter_id;
		status.sequence_number = sequence_number;
		status.timestamp_ms = 2000000 + sequence_number;
		status.health_level = health_level;
		status.experiment_running = true;
		status.communication_healthy = true;
		status.active_uav_count = 4;
		status.stale_uav_count = 1;
		status.dropped_state_count = 6;
		status.max_state_age_ms = 250;
		status.max_compute_time_ms = 2.75;

		return status;
	}

	bool sameSystemStatus(
		const SystemStatus& lhs,
		const SystemStatus& rhs)
	{
		return
			lhs.reporter_id == rhs.reporter_id &&
			lhs.sequence_number == rhs.sequence_number &&
			lhs.timestamp_ms == rhs.timestamp_ms &&
			lhs.health_level == rhs.health_level &&
			lhs.experiment_running == rhs.experiment_running &&
			lhs.communication_healthy == rhs.communication_healthy &&
			lhs.active_uav_count == rhs.active_uav_count &&
			lhs.stale_uav_count == rhs.stale_uav_count &&
			lhs.dropped_state_count == rhs.dropped_state_count &&
			lhs.max_state_age_ms == rhs.max_state_age_ms &&
			lhs.max_compute_time_ms == rhs.max_compute_time_ms;
	}

	bool containsSystemStatus(
		const std::vector<SystemStatus>& statuses,
		const SystemStatus& expected)
	{
		for (const SystemStatus& status : statuses)
		{
			if (sameSystemStatus(status, expected))
			{
				return true;
			}
		}

		return false;
	}

	bool waitForSystemStatus(
		ZrddsCommunication& sender,
		ZrddsCommunication& receiver,
		const SystemStatus& expected)
	{
		const int max_attempts = 50;

		for (int attempt = 0;
			attempt < max_attempts;
			++attempt)
		{
			if (!sender.publishSystemStatus(expected))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(50));

			const std::vector<SystemStatus> received =
				receiver.takeReceivedSystemStatuses();

			if (containsSystemStatus(received, expected))
			{
				return true;
			}
		}

		return false;
	}

	/**
	 * @brief 验证每个 reporter_id 只缓存最大序列号对应的状态。
	 */
	bool latestSystemStatusCacheKeepsNewest(
		ZrddsCommunication& sender,
		ZrddsCommunication& receiver,
		std::uint32_t reporter_id)
	{
		receiver.takeReceivedSystemStatuses();

		const SystemStatus oldest =
			makeSystemStatus(
				reporter_id,
				1000,
				SystemHealthLevel::HEALTHY);

		const SystemStatus delayed =
			makeSystemStatus(
				reporter_id,
				2000,
				SystemHealthLevel::DEGRADED);

		const SystemStatus newest =
			makeSystemStatus(
				reporter_id,
				3000,
				SystemHealthLevel::CRITICAL);

		bool newest_received = false;

		for (int attempt = 0;
			attempt < 20;
			++attempt)
		{
			if (!sender.publishSystemStatus(oldest))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(20));

			if (!sender.publishSystemStatus(newest))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(20));

			if (!sender.publishSystemStatus(delayed))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			const std::vector<SystemStatus> received =
				receiver.takeReceivedSystemStatuses();

			if (containsSystemStatus(received, newest))
			{
				newest_received = true;
				break;
			}
		}

		if (!newest_received)
		{
			return false;
		}

		// take 后仍保留最大序列号基线。
		if (!sender.publishSystemStatus(delayed))
		{
			return false;
		}

		std::this_thread::sleep_for(
			std::chrono::milliseconds(200));

		return receiver.takeReceivedSystemStatuses().empty();
	}

	bool concurrentPublishAndStopIsSafe()
	{
		ZrddsCommunication communication;

		if (!communication.start(2001))
		{
			return false;
		}

		UavState state = makeState1();
		state.uav_id = 2001;

		std::atomic<bool> begin(false);
		std::atomic<int> publish_attempts(0);

		std::thread publisher(
			[&communication, &state, &begin, &publish_attempts]()
		{
			while (!begin.load())
			{
				std::this_thread::yield();
			}

			for (int attempt = 0; attempt < 200; ++attempt)
			{
				++state.timestamp_ms;
				++publish_attempts;

				// stop() may make this return false. That is expected.
				if (!communication.publishState(state))
				{
					break;
				}
			}
		});

		begin.store(true);

		// Ensure the publishing thread has entered its test loop.
		while (publish_attempts.load() == 0)
		{
			std::this_thread::yield();
		}

		// This intentionally races with publishState().
		communication.stop();
		publisher.join();

		// Repeated stop must remain safe.
		communication.stop();

		// No publication may succeed after stop() has completed.
		return !communication.publishState(state);
	}

	bool latestStateCacheKeepsNewest(
		ZrddsCommunication& sender,
		ZrddsCommunication& receiver)
	{
		receiver.takeReceivedStates();

		UavState oldest = makeState1();
		oldest.timestamp_ms += 1000;
		oldest.position.east_m = 11.0;

		UavState delayed = makeState1();
		delayed.timestamp_ms += 2000;
		delayed.position.east_m = 12.0;

		UavState newest = makeState1();
		newest.timestamp_ms += 3000;
		newest.position.east_m = 13.0;

		bool received_newest = false;

		for (int attempt = 0; attempt < 20; ++attempt)
		{
			if (!sender.publishState(oldest) ||
				!sender.publishState(newest) ||
				!sender.publishState(delayed))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			const std::vector<UavState> received =
				receiver.takeReceivedStates();

			if (containsState(received, newest))
			{
				if (received.size() != 1)
				{
					return false;
				}

				received_newest = true;
				break;
			}
		}

		if (!received_newest)
		{
			return false;
		}

		// Even after takeReceivedStates(), an older delayed sample
		// must not become valid again.
		for (int attempt = 0; attempt < 5; ++attempt)
		{
			if (!sender.publishState(delayed))
			{
				return false;
			}
		}

		std::this_thread::sleep_for(
			std::chrono::milliseconds(200));

		return receiver.takeReceivedStates().empty();
	}

	bool stateReceiveStatisticsClassifyRejectedSamples(
		ZrddsCommunication& sender,
		ZrddsCommunication& receiver)
	{
		receiver.takeReceivedStates();
		receiver.takeStateReceiveStatistics();

		UavState accepted = makeState1();
		accepted.timestamp_ms += 1000000;
		accepted.position.east_m = 21.0;

		if (!waitForState(sender, receiver, accepted))
		{
			return false;
		}

		receiver.takeStateReceiveStatistics();

		UavState duplicate = accepted;
		UavState older = accepted;
		older.timestamp_ms -= 1;
		UavState invalid = accepted;
		invalid.timestamp_ms += 1;
		invalid.position.east_m =
			std::numeric_limits<double>::quiet_NaN();

		StateReceiveStatistics total;
		auto collectStatistics = [&receiver, &total]()
		{
			const StateReceiveStatistics part =
				receiver.takeStateReceiveStatistics();
			total.accepted_state_count += part.accepted_state_count;
			total.duplicate_state_count += part.duplicate_state_count;
			total.out_of_order_state_count +=
				part.out_of_order_state_count;
			total.invalid_state_count += part.invalid_state_count;
		};

		for (int attempt = 0; attempt < 30; ++attempt)
		{
			if (!sender.publishState(duplicate))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));
			collectStatistics();

			if (total.duplicate_state_count >= 1)
			{
				break;
			}
		}

		if (total.duplicate_state_count == 0)
		{
			return false;
		}

		for (int attempt = 0; attempt < 30; ++attempt)
		{
			if (!sender.publishState(older))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));
			collectStatistics();

			if (total.out_of_order_state_count >= 1)
			{
				break;
			}
		}

		if (total.out_of_order_state_count == 0)
		{
			return false;
		}

		for (int attempt = 0; attempt < 30; ++attempt)
		{
			if (!sender.publishState(invalid))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));
			collectStatistics();

			if (total.invalid_state_count >= 1)
			{
				break;
			}
		}

		return total.accepted_state_count == 0 &&
			total.invalid_state_count >= 1 &&
			receiver.takeReceivedStates().empty();
	}

	/**
     * @brief 验证乱序到达时只保留时间戳最新的指令。
     */
	bool latestAvoidanceCommandCacheKeepsNewest(
		ZrddsCommunication& sender,
		ZrddsCommunication& receiver)
	{
		// 清除前面测试可能留下的待处理指令。
		AvoidanceCommand received;
		receiver.takeLatestAvoidanceCommand(received);

		AvoidanceCommand oldest =
			makeAvoidanceCommand(1002);

		oldest.timestamp_ms += 100;
		oldest.desired_velocity.east_mps = 1.0;

		AvoidanceCommand delayed =
			makeAvoidanceCommand(1002);

		delayed.timestamp_ms += 200;
		delayed.desired_velocity.east_mps = 2.0;

		AvoidanceCommand newest =
			makeAvoidanceCommand(1002);

		newest.timestamp_ms += 300;
		newest.desired_velocity.east_mps = 3.0;

		bool newest_received = false;

		for (int attempt = 0;
			attempt < 20;
			++attempt)
		{
			// 按“旧、新、延迟旧”的顺序发布。
			if (!sender.publishAvoidanceCommand(oldest) ||
				!sender.publishAvoidanceCommand(newest) ||
				!sender.publishAvoidanceCommand(delayed))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));

			if (receiver.takeLatestAvoidanceCommand(received) &&
				sameAvoidanceCommand(received, newest))
			{
				newest_received = true;
				break;
			}
		}

		if (!newest_received)
		{
			return false;
		}

		// 即使最新指令已经被 take，延迟旧指令也不能重新生效。
		for (int attempt = 0; attempt < 5; ++attempt)
		{
			if (!sender.publishAvoidanceCommand(delayed))
			{
				return false;
			}
		}

		std::this_thread::sleep_for(
			std::chrono::milliseconds(200));

		return !receiver.takeLatestAvoidanceCommand(received);
	}

	const multi_uav::core::UavId kHealthObserverId = 1091;
	const multi_uav::core::UavId kHealthPublisherId = 1092;

	class ForcedPublisherProcess
	{
	public:
		ForcedPublisherProcess() = default;

		~ForcedPublisherProcess()
		{
			forceStop();
		}

		ForcedPublisherProcess(const ForcedPublisherProcess&) = delete;
		ForcedPublisherProcess& operator=(
			const ForcedPublisherProcess&) = delete;

		bool start()
		{
			if (process_ != nullptr)
			{
				std::cerr << "[ABN] publisher process is already running"
					<< std::endl;
				return false;
			}

			char executable[MAX_PATH] = {};
			const DWORD length = GetModuleFileNameA(
				nullptr, executable, MAX_PATH);

			if (length == 0 || length >= MAX_PATH)
			{
				std::cerr << "[ABN] GetModuleFileNameA failed: "
					<< GetLastError() << std::endl;
				return false;
			}

			std::string command_line = "\"";
			command_line += executable;
			command_line += "\" --health-publisher";

			std::vector<char> mutable_command(
				command_line.begin(), command_line.end());
			mutable_command.push_back('\0');

			STARTUPINFOA startup_info = {};
			startup_info.cb = sizeof(startup_info);
			PROCESS_INFORMATION process_info = {};

			if (!CreateProcessA(
				executable,
				mutable_command.data(),
				nullptr,
				nullptr,
				FALSE,
				CREATE_NO_WINDOW,
				nullptr,
				nullptr,
				&startup_info,
				&process_info))
			{
				std::cerr << "[ABN] CreateProcessA failed: "
					<< GetLastError() << std::endl;
				return false;
			}

			process_ = process_info.hProcess;
			thread_ = process_info.hThread;
			return true;
		}

		bool isRunning(DWORD& exit_code) const
		{
			exit_code = 0;
			return process_ != nullptr &&
				GetExitCodeProcess(process_, &exit_code) != FALSE &&
				exit_code == STILL_ACTIVE;
		}

		bool forceStop()
		{
			if (process_ == nullptr)
			{
				return true;
			}

			DWORD exit_code = 0;
			const bool queried =
				GetExitCodeProcess(process_, &exit_code) != FALSE;
			bool stopped = false;

			if (queried && exit_code == STILL_ACTIVE)
			{
				stopped = TerminateProcess(process_, 86) != FALSE &&
					WaitForSingleObject(process_, 10000) == WAIT_OBJECT_0;
			}

			if (!stopped)
			{
				std::cerr << "[ABN] publisher force-stop failed; exit_code="
					<< exit_code << ", win32_error=" << GetLastError()
					<< std::endl;
			}

			CloseHandle(thread_);
			CloseHandle(process_);
			thread_ = nullptr;
			process_ = nullptr;
			return stopped;
		}

	private:
		HANDLE process_ = nullptr;
		HANDLE thread_ = nullptr;
	};

	multi_uav::core::TimestampMs currentWallClockMs()
	{
		return static_cast<multi_uav::core::TimestampMs>(
			std::chrono::duration_cast<std::chrono::milliseconds>(
				std::chrono::system_clock::now().time_since_epoch()).count());
	}

	int runHealthPublisher()
	{
		ZrddsCommunication publisher;

		if (!publisher.start(kHealthPublisherId))
		{
			return EXIT_FAILURE;
		}

		std::uint64_t sequence_number = 1;

		for (;;)
		{
			const multi_uav::core::TimestampMs now_ms =
				currentWallClockMs();

			UavState state;
			state.uav_id = kHealthPublisherId;
			state.timestamp_ms = now_ms;
			state.position.east_m =
				static_cast<double>(sequence_number);

			SystemStatus status = makeSystemStatus(
				kHealthPublisherId,
				sequence_number,
				SystemHealthLevel::HEALTHY);
			status.timestamp_ms = now_ms;

			if (!publisher.publishState(state) ||
				!publisher.publishSystemStatus(status))
			{
				publisher.stop();
				return EXIT_FAILURE;
			}

			++sequence_number;
			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));
		}
	}

	bool waitForHealthPublisherSamples(
		ZrddsCommunication& observer,
		const ForcedPublisherProcess& publisher,
		const char* phase)
	{
		bool received_state = false;
		bool received_status = false;

		for (int attempt = 0; attempt < 100; ++attempt)
		{
			DWORD exit_code = 0;
			if (!publisher.isRunning(exit_code))
			{
				std::cerr << "[ABN] " << phase
					<< " publisher exited before samples; exit_code="
					<< exit_code << std::endl;
				return false;
			}

			const std::vector<UavState> states =
				observer.takeReceivedStates();
			const std::vector<SystemStatus> statuses =
				observer.takeReceivedSystemStatuses();

			received_state = received_state ||
				containsUavId(states, kHealthPublisherId);

			for (const SystemStatus& status : statuses)
			{
				if (status.reporter_id == kHealthPublisherId)
				{
					received_status = true;
				}
			}

			if (received_state && received_status)
			{
				return true;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));
		}

		std::cerr << "[ABN] " << phase
			<< " sample timeout; UAV_STATE=" << received_state
			<< ", SYSTEM_STATUS=" << received_status << std::endl;
		return false;
	}

	bool waitForLivelinessTransition(
		ICommunicationHealthSource& source,
		bool expected_alive,
		const char* phase)
	{
		bool saw_uav_state = false;
		bool saw_system_status = false;
		bool saw_uav_state_change = false;
		bool saw_system_status_change = false;

		for (int attempt = 0; attempt < 100; ++attempt)
		{
			const CommunicationHealthSnapshot snapshot =
				source.takeCommunicationHealth();

			for (const auto& status : snapshot.liveliness_status)
			{
				if (status.change_count == 0)
				{
					continue;
				}

				if (status.topic == CommunicationTopic::UAV_STATE)
				{
					saw_uav_state_change = true;
					saw_uav_state = saw_uav_state ||
						status.alive == expected_alive;
				}
				else if (status.topic ==
					CommunicationTopic::SYSTEM_STATUS)
				{
					saw_system_status_change = true;
					saw_system_status = saw_system_status ||
						status.alive == expected_alive;
				}
			}

			if (saw_uav_state && saw_system_status)
			{
				return true;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));
		}

		std::cerr << "[ABN] " << phase
			<< " liveliness timeout; expected_alive=" << expected_alive
			<< ", UAV_STATE=" << saw_uav_state
			<< " (change=" << saw_uav_state_change << ")"
			<< ", SYSTEM_STATUS=" << saw_system_status
			<< " (change=" << saw_system_status_change << ")"
			<< std::endl;
		return false;
	}

	bool waitForLivelinessCallbacksToSettle(
		ICommunicationHealthSource& source,
		const char* phase)
	{
		const int required_quiet_polls = 10;
		const int max_attempts = 50;
		int quiet_polls = 0;

		for (int attempt = 0; attempt < max_attempts; ++attempt)
		{
			const CommunicationHealthSnapshot snapshot =
				source.takeCommunicationHealth();
			bool liveliness_changed = false;

			for (const auto& status : snapshot.liveliness_status)
			{
				liveliness_changed = liveliness_changed ||
					status.change_count != 0;
			}

			quiet_polls = liveliness_changed ? 0 : quiet_polls + 1;
			if (quiet_polls >= required_quiet_polls)
			{
				return true;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));
		}

		std::cerr << "[ABN] " << phase
			<< " liveliness callbacks did not settle" << std::endl;
		return false;
	}

	bool forcedPublisherLossAndRecoveryIsReported()
	{
		ZrddsCommunication observer;
		ICommunicationHealthSource& health_source = observer;

		if (!observer.start(kHealthObserverId))
		{
			std::cerr << "[ABN] fresh observer failed to start"
				<< std::endl;
			return false;
		}

		ForcedPublisherProcess publisher;

		if (!publisher.start() ||
			!waitForHealthPublisherSamples(
				observer, publisher, "initial") ||
			!waitForLivelinessTransition(
				health_source, true, "initial-liveliness") ||
			!waitForLivelinessCallbacksToSettle(
				health_source, "initial-liveliness"))
		{
			observer.stop();
			return false;
		}

		// The sample and initial-alive callbacks are asynchronous.  Requiring a
		// quiet interval above ensures that a late initial-alive delta cannot be
		// mistaken for the transition caused by the forced stop.

		if (!publisher.forceStop() ||
			!waitForLivelinessTransition(
				health_source, false, "publisher-loss"))
		{
			observer.stop();
			return false;
		}

		if (!publisher.start() ||
			!waitForHealthPublisherSamples(
				observer, publisher, "publisher-restart") ||
			!waitForLivelinessTransition(
				health_source, true, "publisher-recovery"))
		{
			observer.stop();
			return false;
		}

		const bool child_stopped = publisher.forceStop();
		observer.stop();
		return child_stopped;
	}

	int fail(const char* message)
	{
		std::cerr << "[FAIL] " << message << std::endl;
		return EXIT_FAILURE;
	}

} // namespace

int main(int argc, char** argv)
{
	if (argc == 2 &&
		std::strcmp(argv[1], "--health-publisher") == 0)
	{
		return runHealthPublisher();
	}

	ZrddsCommunication uav1;
	ZrddsCommunication uav2;

	// Invalid UAV IDs must be rejected.
	if (uav1.start(0))
	{
		return fail("start(0) should fail");
	}

	if (!uav1.start(1001))
	{
		return fail("UAV 1001 failed to start");
	}

	if (!uav2.start(1002))
	{
		uav1.stop();
		return fail("UAV 1002 failed to start");
	}

	// The same communication object must not be started twice.
	if (uav1.start(1001))
	{
		uav1.stop();
		uav2.stop();
		return fail("starting an already-running node should fail");
	}

	// 使用不存在的目标编号验证：即使当前没有匹配的 Reader，
	// DDS DataWriter 仍应能够成功写入合法样本。
	const AvoidanceCommand writer_smoke_command =
		makeAvoidanceCommand(9999);

	if (!uav1.publishAvoidanceCommand(writer_smoke_command))
	{
		uav1.stop();
		uav2.stop();
		return fail("failed to publish AVOIDANCE_COMMAND");
	}

	// 目标 UAV 编号 0 无效，通信层必须拒绝发布。
	AvoidanceCommand invalid_command = writer_smoke_command;
	invalid_command.uav_id = 0;

	if (uav1.publishAvoidanceCommand(invalid_command))
	{
		uav1.stop();
		uav2.stop();
		return fail("AVOIDANCE_COMMAND with target 0 was accepted");
	}

	const UavState state1 = makeState1();
	const UavState state2 = makeState2();

	// A node may only publish the state belonging to itself.
	if (uav1.publishState(state2))
	{
		uav1.stop();
		uav2.stop();
		return fail("UAV 1001 published UAV 1002 state");
	}

	// Allow DDS discovery to begin before the first transfer.
	std::this_thread::sleep_for(
		std::chrono::milliseconds(500));

	ICommunicationHealthSource& uav1_health = uav1;

	if (!waitForInitialLiveliness(uav1_health))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"UAV_STATE/SYSTEM_STATUS liveliness callbacks were not observed");
	}

	// UAV 1001 向 UAV 1002 发布定向任务指令。
	const MissionCommand mission_to_uav2 =
		makeMissionCommand(1002, 100);

	if (!waitForMissionCommand(
		uav1,
		uav2,
		mission_to_uav2,
		1001000))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"UAV 1002 did not receive MISSION_COMMAND");
	}

	// UAV 1001 不是目标节点，不应缓存发给 UAV 1002 的指令。
	MissionCommand unexpected_mission;

	if (uav1.takeLatestMissionCommand(
		1001000,
		unexpected_mission))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"UAV 1001 received MISSION_COMMAND for UAV 1002");
	}

	// waitForMissionCommand 已经消费指令，同一指令不能重复返回。
	if (uav2.takeLatestMissionCommand(
		1001000,
		unexpected_mission))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"MISSION_COMMAND was returned more than once");
	}

	// mission_id 为 0 的任务指令无效。
	MissionCommand invalid_mission = mission_to_uav2;
	invalid_mission.mission_id = 0;

	if (uav1.publishMissionCommand(invalid_mission))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"MISSION_COMMAND with mission_id 0 was accepted");
	}

	// sequence_number 为 0 的任务指令无效。
	invalid_mission = mission_to_uav2;
	invalid_mission.sequence_number = 0;

	if (uav1.publishMissionCommand(invalid_mission))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"MISSION_COMMAND with sequence 0 was accepted");
	}

	// 指令有效期必须晚于生成时间。
	invalid_mission = mission_to_uav2;
	invalid_mission.valid_until_ms =
		invalid_mission.timestamp_ms;

	if (uav1.publishMissionCommand(invalid_mission))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"MISSION_COMMAND with invalid validity window was accepted");
	}

	// target_uav_id 为 0 时，任务指令应广播给所有节点。
	MissionCommand broadcast_mission =
		makeMissionCommand(0, 200);

	broadcast_mission.command_type =
		MissionCommandType::PAUSE;

	if (!waitForBroadcastMissionCommand(
		uav1,
		uav1,
		uav2,
		broadcast_mission,
		1001000))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"broadcast MISSION_COMMAND was not received by both UAVs");
	}

	// 广播指令也必须遵循一次性消费语义。
	MissionCommand consumed_mission;

	if (uav1.takeLatestMissionCommand(
		1001000,
		consumed_mission))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"UAV 1001 received broadcast MISSION_COMMAND twice");
	}

	if (uav2.takeLatestMissionCommand(
		1001000,
		consumed_mission))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"UAV 1002 received broadcast MISSION_COMMAND twice");
	}

	// 验证真实 DDS 环境下的最新任务指令缓存和乱序过滤。
	if (!latestMissionCommandCacheKeepsNewest(
		uav1,
		uav2))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"latest MISSION_COMMAND cache test failed");
	}

	// 已超过 valid_until_ms 的任务指令必须被消费并拒绝。
	MissionCommand expired_mission =
		makeMissionCommand(1002, 4000);

	expired_mission.valid_until_ms = 1000500;

	if (!uav1.publishMissionCommand(expired_mission))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"failed to publish expired MISSION_COMMAND");
	}

	std::this_thread::sleep_for(
		std::chrono::milliseconds(200));

	MissionCommand rejected_output =
		makeMissionCommand(9999, 9999);

	const MissionCommand expired_output_before =
		rejected_output;

	if (uav2.takeLatestMissionCommand(
		1000501,
		rejected_output))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"expired MISSION_COMMAND was accepted");
	}

	if (!sameMissionCommand(
		rejected_output,
		expired_output_before))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"expired MISSION_COMMAND modified output");
	}

	// now_ms 与 valid_until_ms 相等时，指令仍然有效。
	MissionCommand boundary_mission =
		makeMissionCommand(1002, 5000);

	boundary_mission.command_type =
		MissionCommandType::RETURN_HOME;

	if (!waitForMissionCommand(
		uav1,
		uav2,
		boundary_mission,
		boundary_mission.valid_until_ms))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"MISSION_COMMAND validity boundary was rejected");
	}

	// timestamp_ms 晚于当前时间时，指令来自未来，必须拒绝。
	MissionCommand future_mission =
		makeMissionCommand(1002, 6000);

	future_mission.command_type =
		MissionCommandType::RESUME;

	if (!uav1.publishMissionCommand(future_mission))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"failed to publish future MISSION_COMMAND");
	}

	std::this_thread::sleep_for(
		std::chrono::milliseconds(200));

	rejected_output =
		makeMissionCommand(9999, 9999);

	const MissionCommand future_output_before =
		rejected_output;

	if (uav2.takeLatestMissionCommand(
		future_mission.timestamp_ms - 1,
		rejected_output))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"future MISSION_COMMAND was accepted");
	}

	if (!sameMissionCommand(
		rejected_output,
		future_output_before))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"future MISSION_COMMAND modified output");
	}

	// NONE 不是可执行的任务生命周期指令。
	invalid_mission = mission_to_uav2;
	invalid_mission.command_type =
		MissionCommandType::NONE;

	if (uav1.publishMissionCommand(invalid_mission))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"MISSION_COMMAND with NONE type was accepted");
	}

	// 非法枚举值必须由发布端拒绝。
	invalid_mission = mission_to_uav2;
	invalid_mission.command_type =
		static_cast<MissionCommandType>(99);

	if (uav1.publishMissionCommand(invalid_mission))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"MISSION_COMMAND with invalid type was accepted");
	}

	// UAV 1001 广播真实 SYSTEM_STATUS。
	const SystemStatus system_status =
		makeSystemStatus(
			1001,
			100,
			SystemHealthLevel::DEGRADED);

	if (!waitForSystemStatus(
		uav1,
		uav2,
		system_status))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"UAV 1002 did not receive SYSTEM_STATUS");
	}

	// SYSTEM_STATUS 是广播 Topic，发布节点自身也允许接收。
	if (!waitForSystemStatus(
		uav1,
		uav1,
		system_status))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"UAV 1001 did not receive its own SYSTEM_STATUS");
	}

	// take 只能返回一次，但序列号去重基线继续保留。
	if (!uav1.takeReceivedSystemStatuses().empty() ||
		!uav2.takeReceivedSystemStatuses().empty())
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"SYSTEM_STATUS was returned more than once");
	}

	// reporter_id 必须与发布节点编号一致。
	SystemStatus invalid_system_status = system_status;
	invalid_system_status.reporter_id = 1002;

	if (uav1.publishSystemStatus(invalid_system_status))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"SYSTEM_STATUS with mismatched reporter_id was accepted");
	}

	// 非法健康等级必须由发布端拒绝。
	invalid_system_status = system_status;
	invalid_system_status.health_level =
		static_cast<SystemHealthLevel>(99);

	if (uav1.publishSystemStatus(invalid_system_status))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"SYSTEM_STATUS with invalid health level was accepted");
	}

	// 非有限计算耗时必须被拒绝。
	invalid_system_status = system_status;
	invalid_system_status.max_compute_time_ms =
		std::numeric_limits<double>::quiet_NaN();

	if (uav1.publishSystemStatus(invalid_system_status))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"SYSTEM_STATUS with NaN compute time was accepted");
	}

	// 负数计算耗时必须被拒绝。
	invalid_system_status = system_status;
	invalid_system_status.max_compute_time_ms = -1.0;

	if (uav1.publishSystemStatus(invalid_system_status))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"SYSTEM_STATUS with negative compute time was accepted");
	}

	// 验证 KEEP_LAST(1)、最新缓存和乱序序列拒绝。
	if (!latestSystemStatusCacheKeepsNewest(
		uav1,
		uav2,
		1001))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"latest SYSTEM_STATUS cache test failed");
	}

	// 验证相反方向的发布节点也能独立广播自己的状态。
	const SystemStatus reverse_system_status =
		makeSystemStatus(
			1002,
			50,
			SystemHealthLevel::HEALTHY);

	if (!waitForSystemStatus(
		uav2,
		uav1,
		reverse_system_status))
	{
		uav2.stop();
		uav1.stop();
		return fail(
			"UAV 1001 did not receive SYSTEM_STATUS from UAV 1002");
	}

	// UAV 1001 发布并接收以本机为 self_id 的真实 COLLISION_ALERT。
	const CollisionAlert collision_alert =
		makeCollisionAlert(1001, 1002, 10);

	if (!waitForCollisionAlert(uav1, collision_alert))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"UAV 1001 did not receive COLLISION_ALERT");
	}

	if (!waitForObservedCollisionAlert(uav2, collision_alert))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"monitoring path did not observe COLLISION_ALERT for UAV 1001");
	}

	// UAV 1002 不是该告警的 self_id，不应将其加入本地缓存。
	if (!uav2.takeReceivedCollisionAlerts().empty())
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"UAV 1002 received COLLISION_ALERT for UAV 1001");
	}

	// waitForCollisionAlert 已经取走告警，同一条告警不能重复返回。
	if (!uav1.takeReceivedCollisionAlerts().empty())
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"COLLISION_ALERT was returned more than once");
	}

	// 发布节点必须与告警 self_id 一致。
	if (uav2.publishCollisionAlert(collision_alert))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"COLLISION_ALERT with mismatched self_id was accepted");
	}

	CollisionAlert invalid_collision_alert = collision_alert;
	invalid_collision_alert.sequence_number += 1;
	invalid_collision_alert.active = false;

	// 非活动告警不能携带 WARNING 风险等级。
	if (uav1.publishCollisionAlert(invalid_collision_alert))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"inactive WARNING COLLISION_ALERT was accepted");
	}

	invalid_collision_alert.active = true;
	invalid_collision_alert.risk_level =
		CollisionRiskLevel::NONE;

	// 活动告警不能使用 NONE 风险等级。
	if (uav1.publishCollisionAlert(invalid_collision_alert))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"active NONE COLLISION_ALERT was accepted");
	}

	invalid_collision_alert.risk_level =
		static_cast<CollisionRiskLevel>(99);

	if (uav1.publishCollisionAlert(invalid_collision_alert))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"COLLISION_ALERT with invalid risk level was accepted");
	}

	invalid_collision_alert = collision_alert;
	invalid_collision_alert.sequence_number += 2;
	invalid_collision_alert.peer_id = 0;

	if (uav1.publishCollisionAlert(invalid_collision_alert))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"COLLISION_ALERT with peer_id 0 was accepted");
	}

	// 验证真实 DDS 环境下的最新告警缓存和乱序过滤。
	if (!latestCollisionAlertCacheKeepsNewest(uav1))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"latest COLLISION_ALERT cache test failed");
	}

	// UAV 1001 向 UAV 1002 发布真实 AVOIDANCE_COMMAND。
	const AvoidanceCommand command_to_uav2 =
		makeAvoidanceCommand(1002);

	if (!waitForAvoidanceCommand(
		uav1,
		uav2,
		command_to_uav2))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"UAV 1002 did not receive AVOIDANCE_COMMAND");
	}

	if (!waitForObservedAvoidanceCommand(uav1, command_to_uav2))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"monitoring path did not observe AVOIDANCE_COMMAND for UAV 1002");
	}

	// UAV 1001 不是目标节点，不应接收到发给 UAV 1002 的指令。
	AvoidanceCommand unexpected_command;

	if (uav1.takeLatestAvoidanceCommand(
		unexpected_command))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"UAV 1001 received command for UAV 1002");
	}

	// take 操作只能消费一次。
	if (uav2.takeLatestAvoidanceCommand(
		unexpected_command))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"AVOIDANCE_COMMAND was returned more than once");
	}

	// 验证真实 DDS 环境下的最新指令缓存和乱序过滤。
	if (!latestAvoidanceCommandCacheKeepsNewest(
		uav1,
		uav2))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"latest AVOIDANCE_COMMAND cache test failed");
	}

	// UAV 1001 -> UAV 1002.
	if (!waitForState(uav1, uav2, state1))
	{
		uav1.stop();
		uav2.stop();
		return fail("UAV 1002 did not receive UAV 1001 state");
	}

	// The sender must not enqueue its own state.
	const std::vector<UavState> uav1_after_send =
		uav1.takeReceivedStates();

	if (containsUavId(uav1_after_send, 1001))
	{
		uav1.stop();
		uav2.stop();
		return fail("UAV 1001 received its own state");
	}

	if (!latestStateCacheKeepsNewest(uav1, uav2))
	{
		uav1.stop();
		uav2.stop();
		return fail("latest UAV state cache test failed");
	}

	if (!stateReceiveStatisticsClassifyRejectedSamples(uav1, uav2))
	{
		uav1.stop();
		uav2.stop();
		return fail("UAV state receive statistics test failed");
	}

	// Drain old UAV 1001 samples before the reverse direction.
	uav2.takeReceivedStates();

	// UAV 1002 -> UAV 1001.
	if (!waitForState(uav2, uav1, state2))
	{
		uav1.stop();
		uav2.stop();
		return fail("UAV 1001 did not receive UAV 1002 state");
	}

	// UAV 1002 must also ignore its own publications.
	const std::vector<UavState> uav2_after_send =
		uav2.takeReceivedStates();

	if (containsUavId(uav2_after_send, 1002))
	{
		uav1.stop();
		uav2.stop();
		return fail("UAV 1002 received its own state");
	}

	// Both keyed topics have published at least one sample. Stop publishing and
	// verify that their configured Reader deadlines reach the health source.
	if (!waitForDeadlineMisses(uav1_health))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"UAV_STATE/SYSTEM_STATUS deadline callbacks were not observed");
	}

	if (!healthDeltasDrainedAndBaselineRetained(
		uav1_health.takeCommunicationHealth()))
	{
		uav1.stop();
		uav2.stop();
		return fail(
			"health take semantics did not retain a clean liveliness baseline");
	}

	uav1.stop();
	uav2.stop();

	if (!healthSnapshotEmpty(uav1_health.takeCommunicationHealth()))
	{
		return fail("communication health survived stop()");
	}

	// Publishing after stop must fail.
	if (uav1.publishState(state1))
	{
		return fail("publishState succeeded after stop");
	}

	if (uav2.publishState(state2))
	{
		return fail("publishState succeeded after stop");
	}

	// 通信停止后不允许继续访问 DDS Writer。
	if (uav1.publishAvoidanceCommand(writer_smoke_command))
	{
		return fail("AVOIDANCE_COMMAND was published after stop");
	}

	if (uav1.publishCollisionAlert(collision_alert))
	{
		return fail("COLLISION_ALERT was published after stop");
	}

	if (uav1.publishMissionCommand(mission_to_uav2))
	{
		return fail("MISSION_COMMAND was published after stop");
	}

	if (uav1.publishSystemStatus(system_status))
	{
		return fail(
			"SYSTEM_STATUS was published after stop");
	}

	if (!forcedPublisherLossAndRecoveryIsReported())
	{
		return fail(
			"forced publisher loss/recovery was not reported");
	}

	if (!concurrentPublishAndStopIsSafe())
	{
		return fail("concurrent publishState and stop test failed");
	}

	std::cout
		<< "[PASS] ZRDDS UAV_STATE, COLLISION_ALERT, "
		<< "MISSION_COMMAND, SYSTEM_STATUS and "
		<< "AVOIDANCE_COMMAND integration test"
		<< std::endl;

	return EXIT_SUCCESS;
}
