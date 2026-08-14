#pragma once

#include <vector>

#include "multi_uav/avoidance/IAvoidancePlanner.hpp"

namespace multi_uav
{
	namespace avoidance
	{
		namespace detail
		{
			struct OrcaSolveParameters
			{
				double time_horizon_s = 0.0;
				double collision_time_step_s = 0.0;
				double max_speed_mps = 0.0;
				double epsilon = 0.0;
			};

			struct OrcaNeighborConstraintInput
			{
				const NeighborAvoidanceInput* neighbor = nullptr;
				double safety_radius_m = 0.0;
			};

			core::AvoidanceCommand solveOrca(
				const AvoidancePlanningContext& context,
				const OrcaSolveParameters& parameters,
				const std::vector<OrcaNeighborConstraintInput>& neighbors);

		} // namespace detail
	} // namespace avoidance
} // namespace multi_uav
