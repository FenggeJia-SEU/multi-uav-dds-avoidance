#include "multi_uav/simulation/SimulationUavAdapter.hpp"

#include <cmath>
#include <exception>

namespace multi_uav
{
	namespace simulation
	{

		namespace
		{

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
			if (command.uav_id != simulator_.state().uav_id ||
				!isFiniteVelocity(command.desired_velocity))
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
