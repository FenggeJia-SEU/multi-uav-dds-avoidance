#include "multi_uav/simulation/SimulationUavNode.hpp"

#include <cmath>

namespace multi_uav
{
	namespace simulation
	{
		SimulationUavNode::SimulationUavNode(
			communication::ICommunication& communication,
			const core::UavState& initial_state,
			const SimulationUavNodeConfig& config)
			: communication_(communication), config_(config),
			  simulator_(initial_state, {stepPeriodMs(), config.max_speed_mps}),
			  adapter_(simulator_)
		{
		}

		core::TimestampMs SimulationUavNode::stepPeriodMs()
		{
			return 100;
		}

		core::UavState SimulationUavNode::state() const
		{
			return simulator_.state();
		}

		bool SimulationUavNode::publishState()
		{
			return communication_.publishState(simulator_.state());
		}

		bool SimulationUavNode::isUsable(const core::AvoidanceCommand& command) const
		{
			const core::UavState& current = simulator_.state();
			if (command.uav_id != current.uav_id ||
				command.timestamp_ms > current.timestamp_ms ||
				!std::isfinite(command.desired_velocity.east_mps) ||
				!std::isfinite(command.desired_velocity.north_mps) ||
				!std::isfinite(command.desired_velocity.up_mps))
			{
				return false;
			}
			// 先拒绝未来时间戳，再做无符号减法，避免下溢。
			return current.timestamp_ms - command.timestamp_ms <=
				config_.max_command_age_ms;
		}

		bool SimulationUavNode::applyStop()
		{
			core::AvoidanceCommand stop;
			stop.uav_id = simulator_.state().uav_id;
			stop.timestamp_ms = simulator_.state().timestamp_ms;
			stop.active = false;
			stop.desired_velocity = core::Velocity3D();
			// 合成停车命令不进入外部命令缓存，也不改变已接收时间戳基线。
			return adapter_.applyCommand(stop);
		}

		SimulationUavNodeStepResult SimulationUavNode::step()
		{
			SimulationUavNodeStepResult result;
			core::AvoidanceCommand received;
			result.command_received = communication_.takeLatestAvoidanceCommand(received);
			if (result.command_received && isUsable(received) &&
				(!has_accepted_timestamp_ || received.timestamp_ms > last_accepted_timestamp_ms_) &&
				adapter_.applyCommand(received))
			{
				latest_command_ = received;
				has_command_ = true;
				has_accepted_timestamp_ = true;
				last_accepted_timestamp_ms_ = received.timestamp_ms;
				result.command_accepted = true;
			}

			// 每步重检缓存且保留原始生成时间，不通过重打时间戳延长命令寿命。
			// 对缓存重新 apply，保留 Adapter 当前 300 ms 限制，Node 只能更严格。
			const bool executing_command = result.command_accepted ||
				(has_command_ && isUsable(latest_command_) && adapter_.applyCommand(latest_command_));
			if (!executing_command)
			{
				has_command_ = false;
				result.conservative_stop = true;
				if (!applyStop())
				{
					result.status = SimulationUavNodeStepStatus::CommandApplyFailed;
					return result;
				}
			}

			if (!adapter_.step())
			{
				result.status = SimulationUavNodeStepStatus::SimulationStepFailed;
				return result;
			}
			result.state_advanced = true;
			result.state_published = publishState();
			if (!result.state_published)
			{
				// 时间已经推进，不能回滚；下一步不得继续沿用通信失败前的缓存。
				has_command_ = false;
				result.status = SimulationUavNodeStepStatus::StatePublishFailed;
			}
			return result;
		}
	} // namespace simulation
} // namespace multi_uav
