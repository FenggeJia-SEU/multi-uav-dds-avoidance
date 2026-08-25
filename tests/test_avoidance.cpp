#include "multi_uav/avoidance/ApfPlanner.hpp"
#include "multi_uav/avoidance/StopOnConflictPlanner.hpp"
#include "multi_uav/avoidance/VelocityObstaclePlanner.hpp"

#include <cmath>
#include <iostream>
#include <string>

namespace
{
	namespace avoidance = multi_uav::avoidance;
	namespace core = multi_uav::core;

	core::Velocity3D makeVelocity(double east, double north, double up)
	{
		core::Velocity3D velocity;
		velocity.east_mps = east;
		velocity.north_mps = north;
		velocity.up_mps = up;
		return velocity;
	}

	void setPosition(
		core::UavState& state,
		double east,
		double north,
		double up)
	{
		state.position.east_m = east;
		state.position.north_m = north;
		state.position.up_m = up;
	}

	core::UavState makeState(core::UavId id)
	{
		core::UavState state;
		state.uav_id = id;
		state.timestamp_ms = 1000 + id;
		state.velocity = makeVelocity(1.0 * id, 0.5 * id, 0.0);
		return state;
	}

	core::ConflictResult makeConflict(
		core::UavId self_id,
		core::UavId peer_id,
		bool conflict_active)
	{
		core::ConflictResult conflict;
		conflict.self_id = self_id;
		conflict.peer_id = peer_id;
		conflict.conflict = conflict_active;
		conflict.tcpa_s = 1.0;
		conflict.dcpa_3d_m = 2.0;
		conflict.horizontal_separation_m = 2.0;
		conflict.vertical_separation_m = 0.0;
		return conflict;
	}

	avoidance::NeighborAvoidanceInput makeNeighbor(
		core::UavId self_id,
		core::UavId peer_id,
		bool conflict_active)
	{
		avoidance::NeighborAvoidanceInput neighbor;
		neighbor.state = makeState(peer_id);
		neighbor.conflict = makeConflict(self_id, peer_id, conflict_active);
		return neighbor;
	}

	avoidance::NeighborAvoidanceInput makePositionedNeighbor(
		core::UavId self_id,
		core::UavId peer_id,
		bool conflict_active,
		double east,
		double north,
		double up)
	{
		avoidance::NeighborAvoidanceInput neighbor =
			makeNeighbor(self_id, peer_id, conflict_active);
		setPosition(neighbor.state, east, north, up);
		return neighbor;
	}

	avoidance::AvoidancePlanningContext makeContext()
	{
		avoidance::AvoidancePlanningContext context;
		context.self_state = makeState(1);
		setPosition(context.self_state, 0.0, 0.0, 0.0);
		context.preferred_velocity = makeVelocity(3.0, 4.0, 0.5);
		context.now_ms = 424242;
		return context;
	}

	bool equalVelocity(
		const core::Velocity3D& lhs,
		const core::Velocity3D& rhs)
	{
		return lhs.east_mps == rhs.east_mps &&
			lhs.north_mps == rhs.north_mps &&
			lhs.up_mps == rhs.up_mps;
	}

	bool isZeroVelocity(const core::Velocity3D& velocity)
	{
		return velocity.east_mps == 0.0 &&
			velocity.north_mps == 0.0 &&
			velocity.up_mps == 0.0;
	}

	bool isFiniteVelocity(const core::Velocity3D& velocity)
	{
		return std::isfinite(velocity.east_mps) &&
			std::isfinite(velocity.north_mps) &&
			std::isfinite(velocity.up_mps);
	}

	double speed(const core::Velocity3D& velocity)
	{
		return std::sqrt(
			velocity.east_mps * velocity.east_mps +
			velocity.north_mps * velocity.north_mps +
			velocity.up_mps * velocity.up_mps);
	}

	bool check(bool condition, const std::string& name)
	{
		if (!condition)
		{
			std::cerr << "FAILED: " << name << std::endl;
			return false;
		}

		return true;
	}

	bool checkCommonOutput(
		const core::AvoidanceCommand& command,
		const avoidance::AvoidancePlanningContext& context,
		const std::string& name)
	{
		return check(command.uav_id == context.self_state.uav_id,
				name + " uav_id") &&
			check(command.timestamp_ms == context.now_ms,
				name + " timestamp_ms") &&
			check(isFiniteVelocity(command.desired_velocity),
				name + " finite velocity");
	}

	avoidance::VelocityObstacleConfig makeVoConfig(
		avoidance::VelocityObstacleMode mode)
	{
		avoidance::VelocityObstacleConfig config;
		config.mode = mode;
		config.safety_radius_m = 2.0;
		config.time_horizon_s = 10.0;
		config.max_speed_mps = 4.0;
		config.candidate_speed_samples = 8;
		config.candidate_angle_samples = 32;
		return config;
	}
}

int main()
{
	bool ok = true;

	{
		avoidance::StopOnConflictPlanner planner;

		ok = check(std::string(planner.name()) == "StopOnConflict",
				"stop name") && ok;

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "stop empty neighbors") && ok;
			ok = check(!command.active, "stop empty neighbors active") && ok;
			ok = check(equalVelocity(command.desired_velocity,
					context.preferred_velocity),
				"stop empty neighbors preferred velocity") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.neighbors.push_back(makeNeighbor(1, 2, false));
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "stop no conflict") && ok;
			ok = check(!command.active, "stop no conflict active") && ok;
			ok = check(equalVelocity(command.desired_velocity,
					context.preferred_velocity),
				"stop no conflict preferred velocity") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.neighbors.push_back(makeNeighbor(1, 2, true));
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "stop single conflict") && ok;
			ok = check(command.active, "stop single conflict active") && ok;
			ok = check(isZeroVelocity(command.desired_velocity),
				"stop single conflict zero velocity") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.neighbors.push_back(makeNeighbor(1, 2, false));
			context.neighbors.push_back(makeNeighbor(1, 3, true));
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "stop multi conflict") && ok;
			ok = check(command.active, "stop multi conflict active") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.neighbors.push_back(makeNeighbor(99, 2, true));
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "stop wrong self id") && ok;
			ok = check(!command.active, "stop wrong self id ignored") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			avoidance::NeighborAvoidanceInput neighbor = makeNeighbor(1, 2, true);
			neighbor.conflict.peer_id = 3;
			context.neighbors.push_back(neighbor);
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "stop wrong peer id") && ok;
			ok = check(!command.active, "stop wrong peer id ignored") && ok;
		}

		{
			avoidance::AvoidancePlanningContext first = makeContext();
			first.neighbors.push_back(makeNeighbor(1, 2, false));
			first.neighbors.push_back(makeNeighbor(1, 3, true));

			avoidance::AvoidancePlanningContext second = makeContext();
			second.neighbors.push_back(makeNeighbor(1, 3, true));
			second.neighbors.push_back(makeNeighbor(1, 2, false));

			const core::AvoidanceCommand first_command = planner.plan(first);
			const core::AvoidanceCommand second_command = planner.plan(second);
			ok = check(first_command.active == second_command.active,
				"stop neighbor order active result") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.neighbors.push_back(makeNeighbor(1, 2, false));
			context.neighbors.push_back(makeNeighbor(1, 3, false));
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "stop three uav input") && ok;
			ok = check(!command.active, "stop three uav no conflict") && ok;
		}
	}

	{
		avoidance::ApfPlanner planner;

		ok = check(std::string(planner.name()) == "APF",
				"apf name") && ok;

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "apf empty neighbors") && ok;
			ok = check(!command.active, "apf empty neighbors active") && ok;
			ok = check(equalVelocity(command.desired_velocity,
					context.preferred_velocity),
				"apf empty neighbors preferred velocity") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, false, 5.0, 0.0, 0.0));
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "apf no conflict") && ok;
			ok = check(!command.active, "apf no conflict active") && ok;
			ok = check(equalVelocity(command.desired_velocity,
					context.preferred_velocity),
				"apf no conflict preferred velocity") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 5.0, 0.0, 0.0));
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "apf front conflict") && ok;
			ok = check(command.active, "apf front conflict active") && ok;
			ok = check(!equalVelocity(command.desired_velocity,
					context.preferred_velocity),
				"apf front conflict changes velocity") && ok;
			ok = check(command.desired_velocity.east_mps <
					context.preferred_velocity.east_mps,
				"apf front conflict repels backward") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 0.0, 5.0, 0.0));
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "apf left conflict") && ok;
			ok = check(command.active, "apf left conflict active") && ok;
			ok = check(command.desired_velocity.north_mps <
					context.preferred_velocity.north_mps,
				"apf left conflict pushes south") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 0.0, -5.0, 0.0));
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "apf right conflict") && ok;
			ok = check(command.active, "apf right conflict active") && ok;
			ok = check(command.desired_velocity.north_mps >
					context.preferred_velocity.north_mps,
				"apf right conflict pushes north") && ok;
		}

		{
			avoidance::AvoidancePlanningContext single = makeContext();
			single.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 5.0, 0.0, 0.0));

			avoidance::AvoidancePlanningContext multiple = makeContext();
			multiple.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 5.0, 0.0, 0.0));
			multiple.neighbors.push_back(
				makePositionedNeighbor(1, 3, true, 0.0, 5.0, 0.0));

			const core::AvoidanceCommand single_command = planner.plan(single);
			const core::AvoidanceCommand multiple_command = planner.plan(multiple);
			ok = checkCommonOutput(multiple_command, multiple,
				"apf multi conflict") && ok;
			ok = check(multiple_command.active, "apf multi conflict active") && ok;
			ok = check(multiple_command.desired_velocity.north_mps <
					single_command.desired_velocity.north_mps,
				"apf multiple neighbors all contribute") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.neighbors.push_back(
				makePositionedNeighbor(99, 2, true, 5.0, 0.0, 0.0));

			avoidance::NeighborAvoidanceInput wrong_peer =
				makePositionedNeighbor(1, 2, true, 0.0, 5.0, 0.0);
			wrong_peer.conflict.peer_id = 3;
			context.neighbors.push_back(wrong_peer);

			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "apf id mismatch") && ok;
			ok = check(!command.active, "apf id mismatch ignored") && ok;
			ok = check(equalVelocity(command.desired_velocity,
					context.preferred_velocity),
				"apf id mismatch preserves preferred velocity") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			avoidance::NeighborAvoidanceInput neighbor =
				makePositionedNeighbor(1, 2, true, 0.0, 0.0, 0.0);
			neighbor.state.velocity = context.self_state.velocity;
			context.neighbors.push_back(neighbor);
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "apf overlap") && ok;
			ok = check(command.active, "apf overlap active") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 1.0e-9, 0.0, 0.0));
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "apf small distance") && ok;
			ok = check(command.active, "apf small distance active") && ok;
		}

		{
			avoidance::ApfConfig config;
			config.max_speed_mps = 1.0;
			avoidance::ApfPlanner limited_planner(config);

			avoidance::AvoidancePlanningContext context = makeContext();
			context.preferred_velocity = makeVelocity(10.0, 0.0, 0.0);
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 5.0, 0.0, 0.0));
			const core::AvoidanceCommand command = limited_planner.plan(context);
			ok = checkCommonOutput(command, context, "apf max speed") && ok;
			ok = check(speed(command.desired_velocity) <=
					config.max_speed_mps + 1.0e-9,
				"apf max speed limited") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 5.0, 0.0, 0.0));
			context.neighbors.push_back(
				makePositionedNeighbor(1, 3, false, 0.0, 5.0, 0.0));
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "apf three uav input") && ok;
			ok = check(command.active, "apf three uav active") && ok;
		}
	}

	{
		avoidance::VelocityObstacleConfig vo_config =
			makeVoConfig(avoidance::VelocityObstacleMode::VO);
		avoidance::VelocityObstaclePlanner vo_planner(vo_config);

		avoidance::VelocityObstacleConfig rvo_config =
			makeVoConfig(avoidance::VelocityObstacleMode::RVO);
		avoidance::VelocityObstaclePlanner rvo_planner(rvo_config);

		ok = check(std::string(vo_planner.name()) == "VO",
				"vo name") && ok;
		ok = check(std::string(rvo_planner.name()) == "RVO",
				"rvo name") && ok;

		{
			avoidance::IAvoidancePlanner& planner = vo_planner;
			avoidance::AvoidancePlanningContext context = makeContext();
			context.preferred_velocity = makeVelocity(2.0, 0.0, 0.0);
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkCommonOutput(command, context, "vo empty neighbors") && ok;
			ok = check(!command.active, "vo empty neighbors active") && ok;
			ok = check(equalVelocity(command.desired_velocity,
					context.preferred_velocity),
				"vo empty neighbors preferred velocity") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.preferred_velocity = makeVelocity(2.0, 0.0, 0.0);
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, false, 8.0, 0.0, 0.0));
			context.neighbors[0].state.velocity = makeVelocity(-2.0, 0.0, 0.0);
			const core::AvoidanceCommand command = vo_planner.plan(context);
			ok = checkCommonOutput(command, context, "vo no conflict") && ok;
			ok = check(!command.active, "vo no conflict active") && ok;
			ok = check(equalVelocity(command.desired_velocity,
					context.preferred_velocity),
				"vo no conflict preferred velocity") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.self_state.velocity = makeVelocity(2.0, 0.0, 0.0);
			context.preferred_velocity = makeVelocity(2.0, 0.0, 0.0);
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 8.0, 0.0, 0.0));
			context.neighbors[0].state.velocity = makeVelocity(-2.0, 0.0, 0.0);
			const core::AvoidanceCommand command = vo_planner.plan(context);
			ok = checkCommonOutput(command, context, "vo head on") && ok;
			ok = check(command.active, "vo head on active") && ok;
			ok = check(!equalVelocity(command.desired_velocity,
					context.preferred_velocity),
				"vo head on changes velocity") && ok;
			ok = check(speed(command.desired_velocity) <=
					vo_config.max_speed_mps + 1.0e-9,
				"vo head on max speed") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.self_state.velocity = makeVelocity(2.0, 0.0, 0.0);
			context.preferred_velocity = makeVelocity(2.0, 0.0, 0.0);
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 5.0, 5.0, 0.0));
			context.neighbors[0].state.velocity = makeVelocity(0.0, -2.0, 0.0);
			const core::AvoidanceCommand command = vo_planner.plan(context);
			ok = checkCommonOutput(command, context, "vo crossing") && ok;
			ok = check(command.active, "vo crossing active") && ok;
			ok = check(!equalVelocity(command.desired_velocity,
					context.preferred_velocity),
				"vo crossing changes velocity") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.self_state.velocity = makeVelocity(3.0, 0.0, 0.0);
			context.preferred_velocity = makeVelocity(3.0, 0.0, 0.0);
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 5.0, 0.0, 0.0));
			context.neighbors[0].state.velocity = makeVelocity(1.0, 0.0, 0.0);
			const core::AvoidanceCommand command = vo_planner.plan(context);
			ok = checkCommonOutput(command, context, "vo overtake") && ok;
			ok = check(command.active, "vo overtake active") && ok;
			ok = check(!equalVelocity(command.desired_velocity,
					context.preferred_velocity),
				"vo overtake changes velocity") && ok;
		}

		{
			avoidance::AvoidancePlanningContext left = makeContext();
			left.self_state.velocity = makeVelocity(2.0, 0.0, 0.0);
			left.preferred_velocity = makeVelocity(2.0, 0.0, 0.0);
			left.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 8.0, 1.0, 0.0));
			left.neighbors[0].state.velocity = makeVelocity(-2.0, 0.0, 0.0);

			avoidance::AvoidancePlanningContext right = makeContext();
			right.self_state.velocity = makeVelocity(2.0, 0.0, 0.0);
			right.preferred_velocity = makeVelocity(2.0, 0.0, 0.0);
			right.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 8.0, -1.0, 0.0));
			right.neighbors[0].state.velocity = makeVelocity(-2.0, 0.0, 0.0);

			const core::AvoidanceCommand left_command = vo_planner.plan(left);
			const core::AvoidanceCommand right_command = vo_planner.plan(right);
			ok = checkCommonOutput(left_command, left, "vo left symmetry") && ok;
			ok = checkCommonOutput(right_command, right, "vo right symmetry") && ok;
			ok = check(left_command.active && right_command.active,
				"vo symmetry active") && ok;
			ok = check(left_command.desired_velocity.north_mps *
					right_command.desired_velocity.north_mps <= 0.0,
				"vo symmetry has mirrored lateral response") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.self_state.velocity = makeVelocity(2.0, 0.0, 0.0);
			context.preferred_velocity = makeVelocity(2.0, 0.0, 0.0);
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 8.0, 0.0, 0.0));
			context.neighbors[0].state.velocity = makeVelocity(-2.0, 0.0, 0.0);
			context.neighbors.push_back(
				makePositionedNeighbor(1, 3, true, 0.0, 8.0, 0.0));
			context.neighbors[1].state.velocity = makeVelocity(0.0, -2.0, 0.0);
			const core::AvoidanceCommand command = vo_planner.plan(context);
			ok = checkCommonOutput(command, context, "vo multi constraint") && ok;
			ok = check(command.active, "vo multi constraint active") && ok;
			ok = check(speed(command.desired_velocity) <=
					vo_config.max_speed_mps + 1.0e-9,
				"vo multi constraint max speed") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.preferred_velocity = makeVelocity(2.0, 0.0, 0.0);
			context.neighbors.push_back(
				makePositionedNeighbor(99, 2, true, 8.0, 0.0, 0.0));
			avoidance::NeighborAvoidanceInput wrong_peer =
				makePositionedNeighbor(1, 2, true, 0.0, 8.0, 0.0);
			wrong_peer.conflict.peer_id = 3;
			context.neighbors.push_back(wrong_peer);
			const core::AvoidanceCommand command = vo_planner.plan(context);
			ok = checkCommonOutput(command, context, "vo id mismatch") && ok;
			ok = check(!command.active, "vo id mismatch ignored") && ok;
			ok = check(equalVelocity(command.desired_velocity,
					context.preferred_velocity),
				"vo id mismatch preferred velocity") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.preferred_velocity = makeVelocity(2.0, 0.0, 0.0);
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 1.0e-9, 0.0, 0.0));
			context.neighbors[0].state.velocity = makeVelocity(-2.0, 0.0, 0.0);
			const core::AvoidanceCommand command = vo_planner.plan(context);
			ok = checkCommonOutput(command, context, "vo very close") && ok;
			ok = check(command.active, "vo very close active") && ok;
			ok = check(speed(command.desired_velocity) <=
					vo_config.max_speed_mps + 1.0e-9,
				"vo very close max speed") && ok;
		}

		{
			avoidance::VelocityObstacleConfig limited_config =
				makeVoConfig(avoidance::VelocityObstacleMode::VO);
			limited_config.max_speed_mps = 1.0;
			avoidance::VelocityObstaclePlanner limited_planner(limited_config);

			avoidance::AvoidancePlanningContext context = makeContext();
			context.self_state.velocity = makeVelocity(3.0, 0.0, 0.0);
			context.preferred_velocity = makeVelocity(3.0, 0.0, 0.0);
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 5.0, 0.0, 0.0));
			context.neighbors[0].state.velocity = makeVelocity(1.0, 0.0, 0.0);
			const core::AvoidanceCommand command = limited_planner.plan(context);
			ok = checkCommonOutput(command, context, "vo max speed") && ok;
			ok = check(speed(command.desired_velocity) <=
					limited_config.max_speed_mps + 1.0e-9,
				"vo max speed limited") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.self_state.velocity = makeVelocity(2.0, 0.0, 0.0);
			context.preferred_velocity = makeVelocity(2.0, 0.0, 0.0);
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 8.0, 0.0, 0.0));
			context.neighbors[0].state.velocity = makeVelocity(-2.0, 0.0, 0.0);
			context.neighbors.push_back(
				makePositionedNeighbor(1, 3, true, -4.0, 6.0, 0.0));
			context.neighbors[1].state.velocity = makeVelocity(1.0, -2.0, 0.0);
			const core::AvoidanceCommand command = vo_planner.plan(context);
			ok = checkCommonOutput(command, context, "vo three uav converge") && ok;
			ok = check(command.active, "vo three uav converge active") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.self_state.velocity = makeVelocity(2.0, 0.0, 0.0);
			context.preferred_velocity = makeVelocity(2.0, 0.0, 0.0);
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 8.0, 0.0, 0.0));
			context.neighbors[0].state.velocity = makeVelocity(-2.0, 0.0, 0.0);

			const core::AvoidanceCommand vo_command = vo_planner.plan(context);
			const core::AvoidanceCommand rvo_command = rvo_planner.plan(context);
			ok = checkCommonOutput(vo_command, context, "vo same interface") && ok;
			ok = checkCommonOutput(rvo_command, context, "rvo same interface") && ok;
			ok = check(vo_command.active && rvo_command.active,
				"vo rvo both active") && ok;
			ok = check(!equalVelocity(vo_command.desired_velocity,
					rvo_command.desired_velocity),
				"vo rvo different reciprocal behavior") && ok;
		}

		{
			avoidance::AvoidancePlanningContext context = makeContext();
			context.self_state.velocity = makeVelocity(2.0, 0.0, 0.0);
			context.preferred_velocity = makeVelocity(2.0, 0.0, 0.0);
			context.neighbors.push_back(
				makePositionedNeighbor(1, 2, true, 8.0, 0.0, 0.0));
			context.neighbors[0].state.velocity = makeVelocity(-2.0, 0.0, 0.0);
			const core::AvoidanceCommand first = vo_planner.plan(context);
			const core::AvoidanceCommand second = vo_planner.plan(context);
			ok = check(equalVelocity(first.desired_velocity,
					second.desired_velocity),
				"vo deterministic velocity") && ok;
			ok = check(first.active == second.active,
				"vo deterministic active") && ok;
		}
	}

	if (!ok)
	{
		return 1;
	}

	std::cout << "All avoidance planner tests passed." << std::endl;
	return 0;
}
