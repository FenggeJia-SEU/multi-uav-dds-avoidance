#pragma once

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace simulation
	{

		/**
		 * @brief Simulation-only lifecycle and fixed-step control boundary.
		 *
		 * Real UAV platform adapters do not implement this interface.
		 */
		class ISimulationControl
		{
		public:
			virtual ~ISimulationControl() = default;

			/**
			 * @brief Restore the simulation to a caller-provided state.
			 *
			 * @return true when the state was accepted; otherwise false.
			 */
			virtual bool reset(
				const core::UavState& state
			) = 0;

			/**
			 * @brief Advance exactly one configured simulation time step.
			 *
			 * @return true when the step completed; otherwise false.
			 */
			virtual bool step() = 0;
		};

	} // namespace simulation
} // namespace multi_uav
