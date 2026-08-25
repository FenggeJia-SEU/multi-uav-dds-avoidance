#pragma once

#include "multi_uav/avoidance/IAvoidancePlanner.hpp"

namespace multi_uav
{
	namespace avoidance
	{

		/**
		 * @brief Baseline parameters for horizontal-plane ORCA planning.
		 *
		 * These defaults are engineering baseline values only, not final
		 * experiment parameters. collision_time_step_s is used only to recover
		 * from an existing geometric overlap; it is not a communication delay.
		 */
		struct OrcaConfig
		{
			// Combined self-plus-peer safety radius used by ORCA geometry.
			double safety_radius_m = 3.0;
			double time_horizon_s = 8.0;
			double collision_time_step_s = 0.1;
			double max_speed_mps = 8.0;
			// Trigger a deterministic feasible re-solve when forward progress
			// falls below this fraction of preferred horizontal speed.
			double minimum_progress_ratio = 0.6;
			double symmetry_break_lateral_speed_mps = 2.0;
			double epsilon = 1.0e-6;
		};

		/**
		 * @brief Deterministic two-dimensional ORCA baseline planner.
		 *
		 * East and north participate in ORCA half-plane construction. The
		 * preferred up component is retained subject to the total speed limit.
		 */
		class OrcaPlanner : public IAvoidancePlanner
		{
		public:
			OrcaPlanner();
			explicit OrcaPlanner(const OrcaConfig& config);

			core::AvoidanceCommand plan(
				const AvoidancePlanningContext& context) override;

			const char* name() const override;

			const OrcaConfig& config() const;

		private:
			OrcaConfig config_;
		};

	} // namespace avoidance
} // namespace multi_uav
