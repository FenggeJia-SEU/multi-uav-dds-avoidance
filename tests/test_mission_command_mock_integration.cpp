#include "multi_uav/application/CommunicationMissionCommandSink.hpp"
#include "multi_uav/application/CommunicationMissionCommandSource.hpp"
#include "multi_uav/application/MissionCommandApplication.hpp"
#include "multi_uav/communication/MockCommunication.hpp"

#include <cstdint>
#include <iostream>

namespace
{
	namespace application = multi_uav::application;
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;

	core::MissionCommand makeCommand(
		core::UavId target_uav_id,
		std::uint64_t mission_id,
		std::uint64_t sequence_number,
		core::TimestampMs timestamp_ms,
		core::TimestampMs valid_until_ms,
		core::MissionCommandType command_type)
	{
		core::MissionCommand command;

		command.target_uav_id = target_uav_id;
		command.mission_id = mission_id;
		command.sequence_number = sequence_number;
		command.timestamp_ms = timestamp_ms;
		command.valid_until_ms = valid_until_ms;
		command.command_type = command_type;

		return command;
	}

	int fail(
		const char* message,
		communication::MockCommunication& leader,
		communication::MockCommunication& uav1,
		communication::MockCommunication& uav2)
	{
		// 接收节点先停止，最后停止任务指令发布节点。
		uav2.stop();
		uav1.stop();
		leader.stop();

		std::cerr
			<< "[FAIL] "
			<< message
			<< std::endl;

		return 1;
	}

} // namespace

/**
 * @brief 验证 Mission 应用层组件通过 MockCommunication 组成完整闭环。
 */
int main()
{
	communication::MockCommunication leader;
	communication::MockCommunication uav1;
	communication::MockCommunication uav2;

	if (!leader.start(9000) ||
		!uav1.start(10) ||
		!uav2.start(20))
	{
		return fail(
			"failed to start Mock communication nodes",
			leader,
			uav1,
			uav2);
	}

	application::CommunicationMissionCommandSink sink(
		leader);

	application::CommunicationMissionCommandSource uav1_source(
		uav1);

	application::CommunicationMissionCommandSource uav2_source(
		uav2);

	application::MissionCommandApplication uav1_mission(
		uav1_source);

	application::MissionCommandApplication uav2_mission(
		uav2_source);

	// 广播 START 后，两个成员节点都应进入 Running。
	const core::MissionCommand start_mission =
		makeCommand(
			0,
			100,
			1,
			1000,
			5000,
			core::MissionCommandType::START);

	if (!sink.publish(start_mission))
	{
		return fail(
			"failed to publish broadcast START",
			leader,
			uav1,
			uav2);
	}

	if (uav1_mission.step(2000) !=
		application::MissionCommandStepStatus::Applied ||
		uav2_mission.step(2000) !=
		application::MissionCommandStepStatus::Applied ||
		uav1_mission.state() !=
		application::MissionExecutionState::Running ||
		uav2_mission.state() !=
		application::MissionExecutionState::Running ||
		uav1_mission.missionId() != 100 ||
		uav2_mission.missionId() != 100)
	{
		return fail(
			"broadcast START did not start both UAVs",
			leader,
			uav1,
			uav2);
	}

	// 已处理的指令不能被状态机重复消费。
	if (uav1_mission.step(2100) !=
		application::MissionCommandStepStatus::NoCommand)
	{
		return fail(
			"START command was consumed more than once",
			leader,
			uav1,
			uav2);
	}

	// 定向 PAUSE 只影响 UAV 10。
	const core::MissionCommand pause_uav1 =
		makeCommand(
			10,
			100,
			2,
			2200,
			5000,
			core::MissionCommandType::PAUSE);

	if (!sink.publish(pause_uav1) ||
		uav1_mission.step(2300) !=
		application::MissionCommandStepStatus::Applied ||
		uav1_mission.state() !=
		application::MissionExecutionState::Paused)
	{
		return fail(
			"targeted PAUSE did not pause UAV 10",
			leader,
			uav1,
			uav2);
	}

	if (uav2_mission.step(2300) !=
		application::MissionCommandStepStatus::NoCommand ||
		uav2_mission.state() !=
		application::MissionExecutionState::Running)
	{
		return fail(
			"targeted PAUSE affected UAV 20",
			leader,
			uav1,
			uav2);
	}

	// 定向 RESUME 恢复 UAV 10。
	const core::MissionCommand resume_uav1 =
		makeCommand(
			10,
			100,
			3,
			2400,
			5000,
			core::MissionCommandType::RESUME);

	if (!sink.publish(resume_uav1) ||
		uav1_mission.step(2500) !=
		application::MissionCommandStepStatus::Applied ||
		uav1_mission.state() !=
		application::MissionExecutionState::Running)
	{
		return fail(
			"targeted RESUME did not resume UAV 10",
			leader,
			uav1,
			uav2);
	}

	// 广播 RETURN_HOME 后，两个节点都进入返航状态。
	const core::MissionCommand return_home =
		makeCommand(
			0,
			100,
			4,
			2600,
			5000,
			core::MissionCommandType::RETURN_HOME);

	if (!sink.publish(return_home) ||
		uav1_mission.step(2700) !=
		application::MissionCommandStepStatus::Applied ||
		uav2_mission.step(2700) !=
		application::MissionCommandStepStatus::Applied ||
		uav1_mission.state() !=
		application::MissionExecutionState::ReturningHome ||
		uav2_mission.state() !=
		application::MissionExecutionState::ReturningHome)
	{
		return fail(
			"broadcast RETURN_HOME was not applied",
			leader,
			uav1,
			uav2);
	}

	// 返航期间仍可通过广播 ABORT 终止任务。
	const core::MissionCommand abort_mission =
		makeCommand(
			0,
			100,
			5,
			2800,
			5000,
			core::MissionCommandType::ABORT);

	if (!sink.publish(abort_mission) ||
		uav1_mission.step(2900) !=
		application::MissionCommandStepStatus::Applied ||
		uav2_mission.step(2900) !=
		application::MissionCommandStepStatus::Applied ||
		uav1_mission.state() !=
		application::MissionExecutionState::Aborted ||
		uav2_mission.state() !=
		application::MissionExecutionState::Aborted)
	{
		return fail(
			"broadcast ABORT was not applied",
			leader,
			uav1,
			uav2);
	}

	// 过期的新任务由通信层过滤，不能改变应用层状态。
	const core::MissionCommand expired_start =
		makeCommand(
			0,
			200,
			6,
			6000,
			7000,
			core::MissionCommandType::START);

	if (!sink.publish(expired_start) ||
		uav1_mission.step(7001) !=
		application::MissionCommandStepStatus::NoCommand ||
		uav2_mission.step(7001) !=
		application::MissionCommandStepStatus::NoCommand ||
		uav1_mission.state() !=
		application::MissionExecutionState::Aborted ||
		uav2_mission.state() !=
		application::MissionExecutionState::Aborted ||
		uav1_mission.missionId() != 100 ||
		uav2_mission.missionId() != 100)
	{
		return fail(
			"expired START changed mission state",
			leader,
			uav1,
			uav2);
	}

	// 更高序列号的有效 START 可以在 Aborted 后启动新任务。
	const core::MissionCommand new_start =
		makeCommand(
			0,
			200,
			7,
			7100,
			9000,
			core::MissionCommandType::START);

	if (!sink.publish(new_start) ||
		uav1_mission.step(7200) !=
		application::MissionCommandStepStatus::Applied ||
		uav2_mission.step(7200) !=
		application::MissionCommandStepStatus::Applied ||
		uav1_mission.state() !=
		application::MissionExecutionState::Running ||
		uav2_mission.state() !=
		application::MissionExecutionState::Running ||
		uav1_mission.missionId() != 200 ||
		uav2_mission.missionId() != 200)
	{
		return fail(
			"valid new mission did not start after abort",
			leader,
			uav1,
			uav2);
	}

	uav2.stop();
	uav1.stop();
	leader.stop();

	std::cout
		<< "[PASS] Mission command Mock application integration test"
		<< std::endl;

	return 0;
}