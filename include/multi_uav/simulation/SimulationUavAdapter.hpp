#pragma once

#include "multi_uav/platform/IUavPlatform.hpp"
#include "multi_uav/simulation/ISimulationControl.hpp"
#include "multi_uav/simulation/KinematicSimulator.hpp"

namespace multi_uav
{
	namespace simulation
	{

		/**
		 * @brief Platform adapter backed by a deterministic kinematic simulator.
		 *
		 * Commands are accepted independently from simulation time advancement.
		 * Both active and inactive commands execute their desired_velocity.
		 */
		class SimulationUavAdapter final :
			public platform::IUavPlatform,
			public ISimulationControl
		{
		public:
			explicit SimulationUavAdapter(KinematicSimulator& simulator);

			bool readState(core::UavState& state) override;

			bool applyCommand(
				const core::AvoidanceCommand& command
			) override;

			bool reset(
				const core::UavState& state
			) override;

			bool step() override;

		private:
			KinematicSimulator& simulator_;
			core::AvoidanceCommand latest_command_;
		};

	} // namespace simulation
} // namespace multi_uav
