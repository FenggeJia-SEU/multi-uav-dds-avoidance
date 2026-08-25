#include "multi_uav/simulation/KinematicSimulator.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace multi_uav
{
	namespace simulation
	{

		namespace
		{

			bool isFinitePosition(const core::Position3D& position)
			{
				return std::isfinite(position.east_m) &&
					std::isfinite(position.north_m) &&
					std::isfinite(position.up_m);
			}

			bool isFiniteVelocity(const core::Velocity3D& velocity)
			{
				return std::isfinite(velocity.east_mps) &&
					std::isfinite(velocity.north_mps) &&
					std::isfinite(velocity.up_mps);
			}

		} // namespace

		KinematicSimulator::KinematicSimulator(
			const core::UavState& initial_state,
			const KinematicSimulatorConfig& config
		)
			: config_(config),
			state_(initial_state)
		{
			if (config_.step_period_ms == 0)
			{
				throw std::invalid_argument(
					"step_period_ms must be greater than zero"
				);
			}

			if (!std::isfinite(config_.max_speed_mps) ||
				config_.max_speed_mps < 0.0)
			{
				throw std::invalid_argument(
					"max_speed_mps must be finite and non-negative"
				);
			}

			validateState(state_);
		}

		void KinematicSimulator::reset(const core::UavState& state)
		{
			validateState(state);
			state_ = state;
		}

		void KinematicSimulator::step(
			const core::Velocity3D& velocity_command
		)
		{
			const core::Velocity3D applied_velocity =
				limitVelocity(velocity_command);

			if (state_.timestamp_ms >
				std::numeric_limits<core::TimestampMs>::max() -
				config_.step_period_ms)
			{
				throw std::overflow_error("simulation timestamp overflow");
			}

			const double dt_s =
				static_cast<double>(config_.step_period_ms) / 1000.0;

			core::Position3D next_position;
			next_position.east_m =
				state_.position.east_m + applied_velocity.east_mps * dt_s;
			next_position.north_m =
				state_.position.north_m + applied_velocity.north_mps * dt_s;
			next_position.up_m =
				state_.position.up_m + applied_velocity.up_mps * dt_s;

			if (!isFinitePosition(next_position))
			{
				throw std::overflow_error("simulation position overflow");
			}

			// Commit only after all validation succeeds so a failed step is atomic.
			state_.position = next_position;
			state_.velocity = applied_velocity;
			state_.timestamp_ms += config_.step_period_ms;
		}

		const core::UavState& KinematicSimulator::state() const
		{
			return state_;
		}

		void KinematicSimulator::validateState(
			const core::UavState& state
		)
		{
			if (state.uav_id == 0)
			{
				throw std::invalid_argument("uav_id must be non-zero");
			}

			if (!isFinitePosition(state.position) ||
				!isFiniteVelocity(state.velocity))
			{
				throw std::invalid_argument(
					"UAV state position and velocity must be finite"
				);
			}
		}

		core::Velocity3D KinematicSimulator::limitVelocity(
			const core::Velocity3D& velocity_command
		) const
		{
			if (!isFiniteVelocity(velocity_command))
			{
				throw std::invalid_argument(
					"velocity command must be finite"
				);
			}

			const double horizontal_speed = std::hypot(
				velocity_command.east_mps,
				velocity_command.north_mps
			);
			const double speed_mps = std::hypot(
				horizontal_speed,
				velocity_command.up_mps
			);

			if (speed_mps <= config_.max_speed_mps || speed_mps == 0.0)
			{
				return velocity_command;
			}

			const double scale = config_.max_speed_mps / speed_mps;

			core::Velocity3D limited;
			limited.east_mps = velocity_command.east_mps * scale;
			limited.north_mps = velocity_command.north_mps * scale;
			limited.up_mps = velocity_command.up_mps * scale;

			return limited;
		}

	} // namespace simulation
} // namespace multi_uav