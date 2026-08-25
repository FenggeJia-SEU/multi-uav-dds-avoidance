#pragma once

#include <vector>

#include "multi_uav/avoidance/IAvoidancePlanner.hpp"

namespace multi_uav
{
	namespace detection
	{
		struct ConflictDetectionReport;
	}

	namespace avoidance
	{

		/**
		 * @brief Transport-neutral orchestration for one avoidance planning step.
		 *
		 * The injected planner is non-owning and must outlive this service. This
		 * class only assembles AvoidancePlanningContext from explicit inputs; it
		 * does not access communication, detection, simulation, or system clocks.
		 */
		class AvoidanceService
		{
		public:
			explicit AvoidanceService(IAvoidancePlanner& planner);

			core::AvoidanceCommand plan(
				const core::UavState& self_state,
				const core::Velocity3D& preferred_velocity,
				const std::vector<NeighborAvoidanceInput>& neighbors,
				core::TimestampMs now_ms);

			/**
			 * @brief Plan directly from one immutable detection evaluation report.
			 *
			 * The report must contain a valid aligned self state. Each neighbor is
			 * copied from one bound PeerConflictEvaluation; no cache lookup or state
			 * projection is performed by the avoidance layer.
			 */
			core::AvoidanceCommand plan(
				const detection::ConflictDetectionReport& report,
				const core::Velocity3D& preferred_velocity);

		private:
			IAvoidancePlanner& planner_;
		};

	} // namespace avoidance
} // namespace multi_uav
