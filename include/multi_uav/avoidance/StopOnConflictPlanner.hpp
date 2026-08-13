#pragma once

#include "multi_uav/avoidance/IAvoidancePlanner.hpp"

namespace multi_uav
{
	namespace avoidance
	{

		/**
		 * @brief Minimal planner used to verify the avoidance planning pipeline.
		 *
		 * This planner commands zero velocity when any valid conflict record is
		 * present. It is not a production avoidance algorithm.
		 */
		class StopOnConflictPlanner : public IAvoidancePlanner
		{
		public:
			core::AvoidanceCommand plan(
				const AvoidancePlanningContext& context) override;

			const char* name() const override;
		};

	} // namespace avoidance
} // namespace multi_uav
