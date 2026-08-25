#include "multi_uav/avoidance/AvoidanceService.hpp"

#include "multi_uav/detection/ConflictDetectionService.hpp"

#include <stdexcept>

namespace multi_uav
{
	namespace avoidance
	{

		AvoidanceService::AvoidanceService(IAvoidancePlanner& planner)
			: planner_(planner)
		{
		}

		core::AvoidanceCommand AvoidanceService::plan(
			const core::UavState& self_state,
			const core::Velocity3D& preferred_velocity,
			const std::vector<NeighborAvoidanceInput>& neighbors,
			core::TimestampMs now_ms)
		{
			AvoidancePlanningContext context;
			context.self_state = self_state;
			context.preferred_velocity = preferred_velocity;
			context.neighbors = neighbors;
			context.now_ms = now_ms;

			return planner_.plan(context);
		}

		core::AvoidanceCommand AvoidanceService::plan(
			const detection::ConflictDetectionReport& report,
			const core::Velocity3D& preferred_velocity)
		{
			core::AvoidanceCommand command;
			const AvoidanceServicePlanStatus status = tryPlan(
				report, preferred_velocity, command);
			if (status != AvoidanceServicePlanStatus::Success)
			{
				throw std::invalid_argument(
					"ConflictDetectionReport has no aligned self state");
			}

			return command;
		}

		AvoidanceServicePlanStatus AvoidanceService::tryPlan(
			const detection::ConflictDetectionReport& report,
			const core::Velocity3D& preferred_velocity,
			core::AvoidanceCommand& output_command)
		{
			if (!report.has_aligned_self_state)
			{
				return AvoidanceServicePlanStatus::MissingAlignedSelfState;
			}

			std::vector<NeighborAvoidanceInput> neighbors;
			neighbors.reserve(report.peer_evaluations.size());

			for (const detection::PeerConflictEvaluation& evaluation :
				report.peer_evaluations)
			{
				NeighborAvoidanceInput neighbor;
				neighbor.state = evaluation.aligned_peer_state;
				neighbor.conflict = evaluation.conflict_result;

				// available=true currently means only that the detection handoff
				// supplied a valid peer state. It is not complete communication
				// health; application composition or a communication adapter will
				// later supply packet loss and stale quality.
				neighbor.communication.available = true;
				neighbor.communication.state_age_s =
					(static_cast<double>(report.evaluation_timestamp_ms) -
						static_cast<double>(
							evaluation.peer_source_timestamp_ms)) /
					1000.0;

				neighbors.push_back(neighbor);
			}

			output_command = plan(
				report.aligned_self_state,
				preferred_velocity,
				neighbors,
				report.evaluation_timestamp_ms);

			return AvoidanceServicePlanStatus::Success;
		}

	} // namespace avoidance
} // namespace multi_uav
