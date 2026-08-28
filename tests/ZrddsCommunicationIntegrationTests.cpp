#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <thread>
#include <vector>
#include <atomic>

#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/core/Types.hpp"

namespace
{

	using multi_uav::communication::ZrddsCommunication;
	using multi_uav::core::UavState;
	using multi_uav::core::AvoidanceCommand;
	using multi_uav::core::CollisionAlert;
	using multi_uav::core::CollisionRiskLevel;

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

	int fail(const char* message)
	{
		std::cerr << "[FAIL] " << message << std::endl;
		return EXIT_FAILURE;
	}

} // namespace

int main()
{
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

	uav1.stop();
	uav2.stop();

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

	if (!concurrentPublishAndStopIsSafe())
	{
		return fail("concurrent publishState and stop test failed");
	}

	std::cout
		<< "[PASS] ZRDDS UAV_STATE, COLLISION_ALERT and "
		<< "AVOIDANCE_COMMAND integration test"
		<< std::endl;

	return EXIT_SUCCESS;
}
