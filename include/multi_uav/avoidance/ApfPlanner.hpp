#pragma once

#include "multi_uav/avoidance/IAvoidancePlanner.hpp"

namespace multi_uav
{
	namespace avoidance
	{

		/**
		 * @brief Baseline APF parameters local to the avoidance module.
		 *
		 * These defaults are only first-pass baseline values. They are not final
		 * experiment parameters.
		 */
		struct ApfConfig
		{
			double influence_radius_m = 20.0;
			double repulsive_gain = 8.0;
			double max_speed_mps = 8.0;
			double epsilon = 1.0e-6;
		};

		/**
		 * @brief Artificial Potential Field baseline planner.
		 *
		 * This planner combines the task preferred velocity with repulsive
		 * velocity terms from valid conflicting neighbors.
		 */
		class ApfPlanner : public IAvoidancePlanner
		{
		public:
			ApfPlanner();
			explicit ApfPlanner(const ApfConfig& config);

			core::AvoidanceCommand plan(
				const AvoidancePlanningContext& context) override;

			const char* name() const override;

			const ApfConfig& config() const;

		private:
			ApfConfig config_;
		};

	} // namespace avoidance
} // namespace multi_uav
