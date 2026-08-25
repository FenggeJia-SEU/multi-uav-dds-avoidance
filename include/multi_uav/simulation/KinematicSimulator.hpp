#pragma once

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace simulation
	{

		/**
		 * @brief Fixed-step settings for one simulated UAV.
		 */
		struct KinematicSimulatorConfig
		{
			KinematicSimulatorConfig(
				core::TimestampMs step_period_ms_value,
				double max_speed_mps_value
			)
				: step_period_ms(step_period_ms_value),
				max_speed_mps(max_speed_mps_value)
			{
			}

			// A 100 ms step corresponds to the required 10 Hz state update rate.
			core::TimestampMs step_period_ms;

			// Maximum magnitude of the applied three-dimensional velocity.
			double max_speed_mps;
		};

		/**
		 * @brief Deterministic point-mass kinematic simulator for one UAV.
		 *
		 * This class contains no DDS, conflict-detection, avoidance-planning, or
		 * wall-clock dependencies. Each call to step() advances simulation time by
		 * exactly config.step_period_ms.
		 */
		class KinematicSimulator final
		{
		public:
			KinematicSimulator(
				const core::UavState& initial_state,
				const KinematicSimulatorConfig& config
			);

			/**
			 * @brief Restore the simulator to a caller-provided state.
			 */
			void reset(const core::UavState& state);

			/**
			 * @brief Advance one fixed step using a velocity command.
			 *
			 * The command is limited by max_speed_mps before both velocity and
			 * position are updated.
			 */
			void step(const core::Velocity3D& velocity_command);

			/**
			 * @brief Read the current state without exposing mutable internals.
			 */
			const core::UavState& state() const;

		private:
			static void validateState(const core::UavState& state);

			core::Velocity3D limitVelocity(
				const core::Velocity3D& velocity_command
			) const;

			KinematicSimulatorConfig config_;
			core::UavState state_;
		};

	} // namespace simulation
} // namespace multi_uav