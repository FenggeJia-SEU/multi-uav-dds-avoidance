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
				double minimum_progress_ratio = 0.6;
				double symmetry_break_lateral_speed_mps = 2.0;
				double epsilon = 0.0;
			};

			struct OrcaNeighborConstraintInput
			{
				const NeighborAvoidanceInput* neighbor = nullptr;
				// Combined self-plus-peer safety radius used by ORCA geometry.
				double safety_radius_m = 0.0;
			};

			struct OrcaHalfPlane
			{
				double point_east_mps = 0.0;
				double point_north_mps = 0.0;
				double direction_east = 0.0;
				double direction_north = 0.0;
			};

			struct OrcaSolveDiagnostics
			{
				std::vector<OrcaHalfPlane> half_planes;
				bool fully_feasible = true;
				bool used_minimum_violation = false;
				bool used_progress_bias = false;
				double max_constraint_violation = 0.0;
				double sanitized_epsilon = 0.0;
				double sanitized_time_horizon_s = 0.0;
				double sanitized_collision_time_step_s = 0.0;
				double sanitized_max_speed_mps = 0.0;
				std::vector<double> sanitized_combined_radii_m;
			};

			core::AvoidanceCommand solveOrca(
				const AvoidancePlanningContext& context,
				const OrcaSolveParameters& parameters,
				const std::vector<OrcaNeighborConstraintInput>& neighbors,
				OrcaSolveDiagnostics* diagnostics = nullptr);

		} // namespace detail
	} // namespace avoidance
} // namespace multi_uav
