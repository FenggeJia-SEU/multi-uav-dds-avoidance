#include "multi_uav/application/MissionCommandApplication.hpp"

namespace multi_uav
{
	namespace application
	{

		MissionCommandApplication::MissionCommandApplication(
			IMissionCommandSource& source)
			: source_(source),
			state_(MissionExecutionState::Idle),
			mission_id_(0)
		{
		}

		MissionCommandStepStatus
			MissionCommandApplication::step(
				core::TimestampMs now_ms)
		{
			core::MissionCommand command;

			// 有效期、未来时间、目标路由和一次性消费
			// 均由注入的任务指令源负责。
			if (!source_.takeLatest(now_ms, command))
			{
				return MissionCommandStepStatus::NoCommand;
			}

			if (!apply(command))
			{
				return MissionCommandStepStatus::Rejected;
			}

			return MissionCommandStepStatus::Applied;
		}

		MissionExecutionState
			MissionCommandApplication::state() const
		{
			return state_;
		}

		std::uint64_t
			MissionCommandApplication::missionId() const
		{
			return mission_id_;
		}

		bool MissionCommandApplication::apply(
			const core::MissionCommand& command)
		{
			// 即使替换为其他任务指令源，应用层也不能接受
			// mission_id 为 0 的无效任务。
			if (command.mission_id == 0)
			{
				return false;
			}

			switch (command.command_type)
			{
			case core::MissionCommandType::START:
				// 只有空闲节点或已经终止的节点可以开始任务。
				if (state_ != MissionExecutionState::Idle &&
					state_ != MissionExecutionState::Aborted)
				{
					return false;
				}

				mission_id_ = command.mission_id;
				state_ = MissionExecutionState::Running;
				return true;

			case core::MissionCommandType::PAUSE:
				if (command.mission_id != mission_id_ ||
					state_ != MissionExecutionState::Running)
				{
					return false;
				}

				state_ = MissionExecutionState::Paused;
				return true;

			case core::MissionCommandType::RESUME:
				if (command.mission_id != mission_id_ ||
					state_ != MissionExecutionState::Paused)
				{
					return false;
				}

				state_ = MissionExecutionState::Running;
				return true;

			case core::MissionCommandType::RETURN_HOME:
				if (command.mission_id != mission_id_ ||
					(state_ != MissionExecutionState::Running &&
						state_ != MissionExecutionState::Paused))
				{
					return false;
				}

				state_ = MissionExecutionState::ReturningHome;
				return true;

			case core::MissionCommandType::ABORT:
				if (command.mission_id != mission_id_ ||
					(state_ != MissionExecutionState::Running &&
						state_ != MissionExecutionState::Paused &&
						state_ !=
						MissionExecutionState::ReturningHome))
				{
					return false;
				}

				state_ = MissionExecutionState::Aborted;
				return true;

			case core::MissionCommandType::NONE:
			default:
				return false;
			}
		}

	} // namespace application
} // namespace multi_uav
