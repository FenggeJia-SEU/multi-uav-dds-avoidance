#include "multi_uav/application/MissionCommandApplication.hpp"

#include <iostream>
#include <string>

namespace
{
	namespace application = multi_uav::application;
	namespace core = multi_uav::core;

	bool check(bool condition, const std::string& name)
	{
		if (!condition)
		{
			std::cerr
				<< "[FAIL] "
				<< name
				<< std::endl;

			return false;
		}

		return true;
	}

	core::MissionCommand makeCommand(
		std::uint64_t mission_id,
		std::uint64_t sequence_number,
		core::MissionCommandType command_type)
	{
		core::MissionCommand command;

		command.target_uav_id = 10;
		command.mission_id = mission_id;
		command.sequence_number = sequence_number;
		command.timestamp_ms = 1000;
		command.valid_until_ms = 5000;
		command.command_type = command_type;

		return command;
	}

	/**
	 * @brief 为状态机测试提供一条可一次性消费的任务指令。
	 */
	class StubMissionCommandSource final :
		public application::IMissionCommandSource
	{
	public:
		void enqueue(
			const core::MissionCommand& command)
		{
			pending_command_ = command;
			has_pending_command_ = true;
		}

		bool takeLatest(
			core::TimestampMs now_ms,
			core::MissionCommand& output_command) override
		{
			++take_calls;
			last_now_ms = now_ms;

			if (!has_pending_command_)
			{
				return false;
			}

			output_command = pending_command_;
			has_pending_command_ = false;
			return true;
		}

		int take_calls = 0;
		core::TimestampMs last_now_ms = 0;

	private:
		core::MissionCommand pending_command_;
		bool has_pending_command_ = false;
	};

	bool testInitialStateAndNoCommand()
	{
		StubMissionCommandSource source;
		application::MissionCommandApplication mission(source);

		const application::MissionCommandStepStatus result =
			mission.step(1234);

		return
			check(
				result ==
				application::MissionCommandStepStatus::NoCommand,
				"empty source returns NoCommand") &&
			check(
				mission.state() ==
				application::MissionExecutionState::Idle,
				"initial state remains Idle") &&
			check(
				mission.missionId() == 0,
				"initial mission ID is zero") &&
			check(
				source.take_calls == 1,
				"step checks the source exactly once") &&
			check(
				source.last_now_ms == 1234,
				"step forwards now_ms to the source");
	}

	bool testCompleteMissionLifecycle()
	{
		StubMissionCommandSource source;
		application::MissionCommandApplication mission(source);
		const std::uint64_t mission_id = 42;

		source.enqueue(makeCommand(
			mission_id,
			1,
			core::MissionCommandType::START));

		if (!check(
			mission.step(1500) ==
			application::MissionCommandStepStatus::Applied,
			"START is applied from Idle") ||
			!check(
				mission.state() ==
				application::MissionExecutionState::Running,
				"START enters Running") ||
			!check(
				mission.missionId() == mission_id,
				"START stores mission ID"))
		{
			return false;
		}

		source.enqueue(makeCommand(
			mission_id,
			2,
			core::MissionCommandType::PAUSE));

		if (!check(
			mission.step(1600) ==
			application::MissionCommandStepStatus::Applied,
			"PAUSE is applied from Running") ||
			!check(
				mission.state() ==
				application::MissionExecutionState::Paused,
				"PAUSE enters Paused"))
		{
			return false;
		}

		source.enqueue(makeCommand(
			mission_id,
			3,
			core::MissionCommandType::RESUME));

		if (!check(
			mission.step(1700) ==
			application::MissionCommandStepStatus::Applied,
			"RESUME is applied from Paused") ||
			!check(
				mission.state() ==
				application::MissionExecutionState::Running,
				"RESUME returns to Running"))
		{
			return false;
		}

		source.enqueue(makeCommand(
			mission_id,
			4,
			core::MissionCommandType::RETURN_HOME));

		if (!check(
			mission.step(1800) ==
			application::MissionCommandStepStatus::Applied,
			"RETURN_HOME is applied from Running") ||
			!check(
				mission.state() ==
				application::MissionExecutionState::ReturningHome,
				"RETURN_HOME enters ReturningHome"))
		{
			return false;
		}

		source.enqueue(makeCommand(
			mission_id,
			5,
			core::MissionCommandType::ABORT));

		return
			check(
				mission.step(1900) ==
				application::MissionCommandStepStatus::Applied,
				"ABORT is applied from ReturningHome") &&
			check(
				mission.state() ==
				application::MissionExecutionState::Aborted,
				"ABORT enters Aborted") &&
			check(
				mission.missionId() == mission_id,
				"ABORT preserves mission ID");
	}

	bool testRejectedCommandsDoNotChangeState()
	{
		StubMissionCommandSource source;
		application::MissionCommandApplication mission(source);

		// Idle 状态不能直接暂停任务。
		source.enqueue(makeCommand(
			42,
			1,
			core::MissionCommandType::PAUSE));

		if (!check(
			mission.step(1500) ==
			application::MissionCommandStepStatus::Rejected,
			"PAUSE is rejected from Idle") ||
			!check(
				mission.state() ==
				application::MissionExecutionState::Idle,
				"rejected PAUSE preserves Idle") ||
			!check(
				mission.missionId() == 0,
				"rejected PAUSE preserves mission ID"))
		{
			return false;
		}

		// mission_id 为 0 的 START 必须由应用层再次拒绝。
		source.enqueue(makeCommand(
			0,
			2,
			core::MissionCommandType::START));

		if (!check(
			mission.step(1600) ==
			application::MissionCommandStepStatus::Rejected,
			"START with mission ID zero is rejected"))
		{
			return false;
		}

		source.enqueue(makeCommand(
			42,
			3,
			core::MissionCommandType::START));

		if (!check(
			mission.step(1700) ==
			application::MissionCommandStepStatus::Applied,
			"valid START is applied"))
		{
			return false;
		}

		// Running 状态不能再次执行 START。
		source.enqueue(makeCommand(
			99,
			4,
			core::MissionCommandType::START));

		if (!check(
			mission.step(1800) ==
			application::MissionCommandStepStatus::Rejected,
			"START is rejected from Running") ||
			!check(
				mission.state() ==
				application::MissionExecutionState::Running,
				"rejected START preserves Running") ||
			!check(
				mission.missionId() == 42,
				"rejected START preserves active mission ID"))
		{
			return false;
		}

		// 非当前任务的控制指令必须拒绝。
		source.enqueue(makeCommand(
			99,
			5,
			core::MissionCommandType::PAUSE));

		if (!check(
			mission.step(1900) ==
			application::MissionCommandStepStatus::Rejected,
			"mismatched mission ID is rejected") ||
			!check(
				mission.state() ==
				application::MissionExecutionState::Running,
				"mismatched mission preserves state") ||
			!check(
				mission.missionId() == 42,
				"mismatched mission preserves mission ID"))
		{
			return false;
		}

		// NONE 不是可执行的任务指令。
		source.enqueue(makeCommand(
			42,
			6,
			core::MissionCommandType::NONE));

		return
			check(
				mission.step(2000) ==
				application::MissionCommandStepStatus::Rejected,
				"NONE command is rejected") &&
			check(
				mission.state() ==
				application::MissionExecutionState::Running,
				"rejected NONE preserves state");
	}

	bool testNewMissionMayStartAfterAbort()
	{
		StubMissionCommandSource source;
		application::MissionCommandApplication mission(source);

		source.enqueue(makeCommand(
			42,
			1,
			core::MissionCommandType::START));

		if (mission.step(1500) !=
			application::MissionCommandStepStatus::Applied)
		{
			return false;
		}

		source.enqueue(makeCommand(
			42,
			2,
			core::MissionCommandType::ABORT));

		if (mission.step(1600) !=
			application::MissionCommandStepStatus::Applied)
		{
			return false;
		}

		source.enqueue(makeCommand(
			99,
			3,
			core::MissionCommandType::START));

		return
			check(
				mission.step(1700) ==
				application::MissionCommandStepStatus::Applied,
				"new mission starts after abort") &&
			check(
				mission.state() ==
				application::MissionExecutionState::Running,
				"new mission enters Running") &&
			check(
				mission.missionId() == 99,
				"new mission replaces mission ID");
	}

	bool testCommandIsConsumedOnce()
	{
		StubMissionCommandSource source;
		application::MissionCommandApplication mission(source);

		source.enqueue(makeCommand(
			42,
			1,
			core::MissionCommandType::START));

		if (mission.step(1500) !=
			application::MissionCommandStepStatus::Applied)
		{
			return false;
		}

		return
			check(
				mission.step(1600) ==
				application::MissionCommandStepStatus::NoCommand,
				"processed command is consumed once") &&
			check(
				mission.state() ==
				application::MissionExecutionState::Running,
				"empty step preserves current state");
	}

} // namespace

/**
 * @brief 运行任务生命周期应用层状态机测试。
 */
int main()
{
	bool ok = true;

	ok = testInitialStateAndNoCommand() && ok;
	ok = testCompleteMissionLifecycle() && ok;
	ok = testRejectedCommandsDoNotChangeState() && ok;
	ok = testNewMissionMayStartAfterAbort() && ok;
	ok = testCommandIsConsumedOnce() && ok;

	if (!ok)
	{
		return 1;
	}

	std::cout
		<< "[PASS] Mission command application tests"
		<< std::endl;

	return 0;
}