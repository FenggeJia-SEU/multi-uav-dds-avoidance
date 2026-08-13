#include "multi_uav/avoidance/StopOnConflictPlanner.hpp"

namespace multi_uav
{
	namespace avoidance
	{

		core::AvoidanceCommand StopOnConflictPlanner::plan(
			const AvoidancePlanningContext& context)
		{
			core::AvoidanceCommand command;
			command.uav_id = context.self_state.uav_id;
			command.timestamp_ms = context.now_ms;
			command.active = false;
			command.desired_velocity = context.preferred_velocity;

			for (const NeighborAvoidanceInput& neighbor : context.neighbors)
			{
				const core::ConflictResult& conflict = neighbor.conflict;
				const bool valid_conflict =
					conflict.self_id == context.self_state.uav_id &&
					conflict.peer_id == neighbor.state.uav_id &&
					conflict.conflict;

				if (valid_conflict)
				{
					command.active = true;
					command.desired_velocity = core::Velocity3D{};
					break;
				}
			}

			return command;
		}

		const char* StopOnConflictPlanner::name() const
		{
			return "StopOnConflict";
		}

	} // namespace avoidance
} // namespace multi_uav
