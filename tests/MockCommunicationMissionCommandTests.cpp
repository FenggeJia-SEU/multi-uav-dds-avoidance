#include "multi_uav/communication/MockCommunication.hpp"

#include <cstdlib>
#include <iostream>

namespace
{
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;

	core::MissionCommand makeCommand(
		core::UavId target_uav_id,
		std::uint64_t sequence_number,
		core::TimestampMs timestamp_ms,
		core::TimestampMs valid_until_ms,
		core::MissionCommandType command_type)
	{
		core::MissionCommand command;
		command.target_uav_id = target_uav_id;
		command.mission_id = 7001;
		command.sequence_number = sequence_number;
		command.timestamp_ms = timestamp_ms;
		command.valid_until_ms = valid_until_ms;
		command.command_type = command_type;
		return command;
	}

	bool sameCommand(
		const core::MissionCommand& lhs,
		const core::MissionCommand& rhs)
	{
		return lhs.target_uav_id == rhs.target_uav_id &&
			lhs.mission_id == rhs.mission_id &&
			lhs.sequence_number == rhs.sequence_number &&
			lhs.timestamp_ms == rhs.timestamp_ms &&
			lhs.valid_until_ms == rhs.valid_until_ms &&
			lhs.command_type == rhs.command_type;
	}

	int fail(const char* message)
	{
		std::cerr << "[FAIL] " << message << std::endl;
		return EXIT_FAILURE;
	}

} // namespace

int main()
{
	communication::MockCommunication leader;
	communication::MockCommunication uav1;
	communication::MockCommunication uav2;

	if (!leader.start(900) ||
		!uav1.start(101) ||
		!uav2.start(102))
	{
		return fail("failed to start mock communication nodes");
	}

	const core::MissionCommand targeted =
		makeCommand(
			101,
			1,
			1000,
			2000,
			core::MissionCommandType::START);

	// 指定单机的任务指令只能被目标节点接收。
	if (!leader.publishMissionCommand(targeted))
	{
		return fail("failed to publish targeted mission command");
	}

	core::MissionCommand received;

	if (!uav1.takeLatestMissionCommand(1000, received) ||
		!sameCommand(received, targeted))
	{
		return fail("target UAV did not receive mission command");
	}

	if (uav2.takeLatestMissionCommand(1000, received))
	{
		return fail("non-target UAV received targeted mission command");
	}

	if (uav1.takeLatestMissionCommand(1000, received))
	{
		return fail("mission command was returned more than once");
	}

	// target_uav_id 为 0 时广播给所有运行节点。
	const core::MissionCommand broadcast =
		makeCommand(
			0,
			2,
			2000,
			3000,
			core::MissionCommandType::PAUSE);

	if (!leader.publishMissionCommand(broadcast) ||
		!uav1.takeLatestMissionCommand(2000, received) ||
		!sameCommand(received, broadcast) ||
		!uav2.takeLatestMissionCommand(2000, received) ||
		!sameCommand(received, broadcast))
	{
		return fail("broadcast mission command routing failed");
	}

	// 较大序号覆盖缓存，随后到达的较小序号不能回退缓存。
	const core::MissionCommand sequence3 =
		makeCommand(
			101,
			3,
			3000,
			4000,
			core::MissionCommandType::RESUME);

	const core::MissionCommand sequence4 =
		makeCommand(
			101,
			4,
			3100,
			4100,
			core::MissionCommandType::ABORT);

	if (!leader.publishMissionCommand(sequence3) ||
		!leader.publishMissionCommand(sequence4) ||
		!leader.publishMissionCommand(sequence3) ||
		!uav1.takeLatestMissionCommand(3200, received) ||
		!sameCommand(received, sequence4))
	{
		return fail("mission command sequence filtering failed");
	}

	// 未来指令不能交给业务层，并且本次读取后不再重复返回。
	const core::MissionCommand future =
		makeCommand(
			101,
			5,
			5000,
			6000,
			core::MissionCommandType::RESUME);

	if (!leader.publishMissionCommand(future) ||
		uav1.takeLatestMissionCommand(4999, received) ||
		uav1.takeLatestMissionCommand(5000, received))
	{
		return fail("future mission command filtering failed");
	}

	// 超过 valid_until_ms 的指令必须被拒绝。
	const core::MissionCommand expired =
		makeCommand(
			101,
			6,
			6000,
			7000,
			core::MissionCommandType::RETURN_HOME);

	if (!leader.publishMissionCommand(expired) ||
		uav1.takeLatestMissionCommand(7001, received))
	{
		return fail("expired mission command was accepted");
	}

	// 恰好位于有效期边界的指令仍然有效。
	const core::MissionCommand boundary =
		makeCommand(
			101,
			7,
			7000,
			8000,
			core::MissionCommandType::RETURN_HOME);

	if (!leader.publishMissionCommand(boundary) ||
		!uav1.takeLatestMissionCommand(8000, received) ||
		!sameCommand(received, boundary))
	{
		return fail("mission command validity boundary failed");
	}

	// 非法合同字段必须在发布阶段被拒绝。
	core::MissionCommand invalid = targeted;
	invalid.mission_id = 0;

	if (leader.publishMissionCommand(invalid))
	{
		return fail("mission command with mission_id 0 was accepted");
	}

	invalid = targeted;
	invalid.sequence_number = 0;

	if (leader.publishMissionCommand(invalid))
	{
		return fail("mission command with sequence 0 was accepted");
	}

	invalid = targeted;
	invalid.valid_until_ms = invalid.timestamp_ms;

	if (leader.publishMissionCommand(invalid))
	{
		return fail("mission command with empty validity window was accepted");
	}

	invalid = targeted;
	invalid.command_type = core::MissionCommandType::NONE;

	if (leader.publishMissionCommand(invalid))
	{
		return fail("NONE mission command was accepted");
	}

	invalid = targeted;
	invalid.command_type =
		static_cast<core::MissionCommandType>(99);

	if (leader.publishMissionCommand(invalid))
	{
		return fail("invalid mission command enum was accepted");
	}

	// 停止的目标节点不接收新任务，但 DDS 风格的发布仍可成功。
	uav1.stop();

	const core::MissionCommand stopped_target =
		makeCommand(
			101,
			8,
			8000,
			9000,
			core::MissionCommandType::ABORT);

	if (!leader.publishMissionCommand(stopped_target) ||
		uav1.takeLatestMissionCommand(8000, received))
	{
		return fail("stopped target handling failed");
	}

	leader.stop();

	if (leader.publishMissionCommand(stopped_target))
	{
		return fail("mission command was published after stop");
	}

	uav2.stop();

	std::cout
		<< "[PASS] Mock mission command channel test"
		<< std::endl;

	return EXIT_SUCCESS;
}