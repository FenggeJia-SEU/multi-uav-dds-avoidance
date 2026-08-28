#include "multi_uav/simulation/SimulationUavAdapter.hpp"

#include <cmath>
#include <exception>

namespace multi_uav
{
	namespace simulation
	{

		namespace
		{
			// 必须与 AVOIDANCE_COMMAND 的 DDS Lifespan 保持一致。
			const core::TimestampMs kMaxAvoidanceCommandAgeMs = 300;

			bool isFiniteVelocity(const core::Velocity3D& velocity)
			{
				return std::isfinite(velocity.east_mps) &&
					std::isfinite(velocity.north_mps) &&
					std::isfinite(velocity.up_mps);
			}

			core::AvoidanceCommand commandFromState(
				const core::UavState& state)
			{
				core::AvoidanceCommand command;
				command.uav_id = state.uav_id;
				command.timestamp_ms = state.timestamp_ms;
				command.active = false;
				command.desired_velocity = state.velocity;
				return command;
			}

		} // namespace

		SimulationUavAdapter::SimulationUavAdapter(
			KinematicSimulator& simulator)
			: simulator_(simulator),
			latest_command_(commandFromState(simulator.state()))
		{
		}

		bool SimulationUavAdapter::readState(core::UavState& state)
		{
			state = simulator_.state();
			return true;
		}

		bool SimulationUavAdapter::applyCommand(
			const core::AvoidanceCommand& command)
		{
			const core::UavState& current_state = simulator_.state();

			if (command.uav_id != current_state.uav_id ||
				!isFiniteVelocity(command.desired_velocity))
			{
				return false;
			}

			// 仿真节点使用统一的仿真时钟，不接受来自未来的指令。
			if (command.timestamp_ms > current_state.timestamp_ms)
			{
				return false;
			}

			// DDS Lifespan 是运输层保护，平台执行前再次拒绝过期指令。
			const core::TimestampMs command_age_ms =
				current_state.timestamp_ms - command.timestamp_ms;

			if (command_age_ms > kMaxAvoidanceCommandAgeMs)
			{
				return false;
			}

			latest_command_ = command;
			return true;
		}

		bool SimulationUavAdapter::reset(const core::UavState& state)
		{
			try
			{
				simulator_.reset(state);
				latest_command_ = commandFromState(state);
				return true;
			}
			catch (const std::exception&)
			{
				return false;
			}
		}

		bool SimulationUavAdapter::step()
		{
			try
			{
				simulator_.step(latest_command_.desired_velocity);
				return true;
			}
			catch (const std::exception&)
			{
				return false;
			}
		}

	} // namespace simulation
} // namespace multi_uav
