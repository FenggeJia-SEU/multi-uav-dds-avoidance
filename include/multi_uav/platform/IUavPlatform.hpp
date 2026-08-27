#pragma once

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace platform
	{

		/**
		 * @brief Common platform boundary shared by simulation and real UAVs.
		 *
		 * Platform implementations expose state reads and command acceptance only.
		 * Simulation-only lifecycle operations belong to ISimulationControl.
		 */
		class IUavPlatform
		{
		public:
			virtual ~IUavPlatform() = default;

			/**
			 * @brief Copy the latest platform state into the caller-provided object.
			 *
			 * @return true when a valid state was provided; otherwise false.
			 */
			virtual bool readState(core::UavState& state) = 0;

			/**
			 * @brief Accept a complete avoidance command for later execution.
			 *
			 * Implementations must not advance simulation time from this method.
			 * Both active and inactive commands use command.desired_velocity.
			 *
			 * @return true when the command was accepted; otherwise false.
			 */
			virtual bool applyCommand(
				const core::AvoidanceCommand& command
			) = 0;
		};

	} // namespace platform
} // namespace multi_uav
