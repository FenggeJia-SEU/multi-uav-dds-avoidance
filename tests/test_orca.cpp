#include "multi_uav/avoidance/OrcaPlanner.hpp"

#include <cmath>
#include <iostream>
#include <string>

namespace
{
	namespace avoidance = multi_uav::avoidance;
	namespace core = multi_uav::core;

	const double kTolerance = 1.0e-8;

	core::Velocity3D makeVelocity(double east, double north, double up)
	{
		core::Velocity3D velocity;
		velocity.east_mps = east;
		velocity.north_mps = north;
		velocity.up_mps = up;
		return velocity;
	}

	core::UavState makeState(
		core::UavId id,
		double east,
		double north,
		const core::Velocity3D& velocity)
	{
		core::UavState state;
		state.uav_id = id;
		state.position.east_m = east;
		state.position.north_m = north;
		state.position.up_m = 0.0;
		state.velocity = velocity;
		return state;
	}

	avoidance::NeighborAvoidanceInput makeNeighbor(
		core::UavId self_id,
		const core::UavState& state,
		bool conflict)
	{
		avoidance::NeighborAvoidanceInput input;
		input.state = state;
		input.conflict.self_id = self_id;
		input.conflict.peer_id = state.uav_id;
		input.conflict.conflict = conflict;
		return input;
	}

	avoidance::AvoidancePlanningContext makeContext(
		core::UavId self_id,
		double east,
		double north,
		const core::Velocity3D& current,
		const core::Velocity3D& preferred)
	{
		avoidance::AvoidancePlanningContext context;
		context.self_state = makeState(self_id, east, north, current);
		context.preferred_velocity = preferred;
		context.now_ms = 424242;
		return context;
	}

	avoidance::OrcaConfig makeConfig()
	{
		avoidance::OrcaConfig config;
		config.safety_radius_m = 2.0;
		config.time_horizon_s = 10.0;
		config.collision_time_step_s = 0.2;
		config.max_speed_mps = 4.0;
		config.epsilon = 1.0e-6;
		return config;
	}

	bool nearlyEqual(double lhs, double rhs, double tolerance = kTolerance)
	{
		return std::fabs(lhs - rhs) <= tolerance;
	}

	bool equalVelocity(
		const core::Velocity3D& lhs,
		const core::Velocity3D& rhs,
		double tolerance = kTolerance)
	{
		return nearlyEqual(lhs.east_mps, rhs.east_mps, tolerance) &&
			nearlyEqual(lhs.north_mps, rhs.north_mps, tolerance) &&
			nearlyEqual(lhs.up_mps, rhs.up_mps, tolerance);
	}

	double speed(const core::Velocity3D& velocity)
	{
		return std::sqrt(
			velocity.east_mps * velocity.east_mps +
			velocity.north_mps * velocity.north_mps +
			velocity.up_mps * velocity.up_mps);
	}

	bool finiteVelocity(const core::Velocity3D& velocity)
	{
		return std::isfinite(velocity.east_mps) &&
			std::isfinite(velocity.north_mps) &&
			std::isfinite(velocity.up_mps);
	}

	bool check(bool condition, const std::string& description)
	{
		if (!condition)
		{
			std::cerr << "FAILED: " << description << std::endl;
		}
		return condition;
	}

	bool checkOutput(
		const core::AvoidanceCommand& command,
		const avoidance::AvoidancePlanningContext& context,
		const avoidance::OrcaConfig& config,
		const std::string& description)
	{
		bool ok = true;
		ok = check(command.uav_id == context.self_state.uav_id,
			description + " uav id") && ok;
		ok = check(command.timestamp_ms == context.now_ms,
			description + " timestamp") && ok;
		ok = check(finiteVelocity(command.desired_velocity),
			description + " finite velocity") && ok;
		ok = check(speed(command.desired_velocity) <=
			config.max_speed_mps + kTolerance,
			description + " max speed") && ok;
		return ok;
	}
}

int main()
{
	bool ok = true;
	const avoidance::OrcaConfig config = makeConfig();
	avoidance::OrcaPlanner planner(config);

	ok = check(std::string(planner.name()) == "ORCA", "orca name") && ok;

	{
		avoidance::AvoidancePlanningContext context = makeContext(
			1, 0.0, 0.0, makeVelocity(1.0, 0.0, 0.0),
			makeVelocity(2.0, 0.5, 0.25));
		const core::AvoidanceCommand command = planner.plan(context);
		ok = checkOutput(command, context, config, "no neighbor") && ok;
		ok = check(!command.active, "no neighbor inactive") && ok;
		ok = check(equalVelocity(command.desired_velocity,
			context.preferred_velocity), "no neighbor preferred") && ok;
	}

	{
		avoidance::AvoidancePlanningContext context = makeContext(
			1, 0.0, 0.0, makeVelocity(2.0, 0.0, 0.0),
			makeVelocity(2.0, 0.0, 0.0));
		context.neighbors.push_back(makeNeighbor(
			1, makeState(2, 8.0, 0.0, makeVelocity(-2.0, 0.0, 0.0)), false));
		const core::AvoidanceCommand command = planner.plan(context);
		ok = checkOutput(command, context, config, "conflict false") && ok;
		ok = check(!command.active, "conflict false inactive") && ok;
		ok = check(equalVelocity(command.desired_velocity,
			context.preferred_velocity), "conflict false preferred") && ok;
	}

	{
		avoidance::AvoidancePlanningContext context = makeContext(
			1, 0.0, 0.0, makeVelocity(2.0, 0.0, 0.0),
			makeVelocity(2.0, 0.0, 0.0));
		context.neighbors.push_back(makeNeighbor(
			1, makeState(2, 8.0, 0.0, makeVelocity(-2.0, 0.0, 0.0)), true));
		const core::AvoidanceCommand command = planner.plan(context);
		ok = checkOutput(command, context, config, "head on") && ok;
		ok = check(command.active, "head on active") && ok;
		ok = check(!equalVelocity(command.desired_velocity,
			context.preferred_velocity), "head on changed") && ok;
	}

	{
		avoidance::AvoidancePlanningContext context = makeContext(
			1, 0.0, 0.0, makeVelocity(2.0, 0.0, 0.0),
			makeVelocity(2.0, 0.0, 0.0));
		context.neighbors.push_back(makeNeighbor(
			1, makeState(2, 5.0, 5.0, makeVelocity(0.0, -2.0, 0.0)), true));
		const core::AvoidanceCommand command = planner.plan(context);
		ok = checkOutput(command, context, config, "crossing") && ok;
		ok = check(command.active, "crossing active") && ok;
		ok = check(!equalVelocity(command.desired_velocity,
			context.preferred_velocity), "crossing changed") && ok;
	}

	{
		avoidance::AvoidancePlanningContext context = makeContext(
			1, 0.0, 0.0, makeVelocity(3.0, 0.0, 0.0),
			makeVelocity(3.0, 0.0, 0.0));
		context.neighbors.push_back(makeNeighbor(
			1, makeState(2, 5.0, 0.0, makeVelocity(1.0, 0.0, 0.0)), true));
		const core::AvoidanceCommand command = planner.plan(context);
		ok = checkOutput(command, context, config, "overtake") && ok;
		ok = check(command.active, "overtake active") && ok;
	}

	{
		avoidance::AvoidancePlanningContext left = makeContext(
			1, 0.0, 0.0, makeVelocity(2.0, 0.0, 0.0),
			makeVelocity(2.0, 0.0, 0.0));
		left.neighbors.push_back(makeNeighbor(
			1, makeState(2, 8.0, 1.0, makeVelocity(-2.0, 0.0, 0.0)), true));
		avoidance::AvoidancePlanningContext right = makeContext(
			1, 0.0, 0.0, makeVelocity(2.0, 0.0, 0.0),
			makeVelocity(2.0, 0.0, 0.0));
		right.neighbors.push_back(makeNeighbor(
			1, makeState(2, 8.0, -1.0, makeVelocity(-2.0, 0.0, 0.0)), true));
		const core::AvoidanceCommand left_command = planner.plan(left);
		const core::AvoidanceCommand right_command = planner.plan(right);
		ok = checkOutput(left_command, left, config, "left mirror") && ok;
		ok = checkOutput(right_command, right, config, "right mirror") && ok;
		ok = check(left_command.active && right_command.active,
			"mirror active") && ok;
		ok = check(nearlyEqual(left_command.desired_velocity.east_mps,
			right_command.desired_velocity.east_mps, 1.0e-7),
			"mirror east") && ok;
		ok = check(nearlyEqual(left_command.desired_velocity.north_mps,
			-right_command.desired_velocity.north_mps, 1.0e-7),
			"mirror north") && ok;
	}

	{
		avoidance::AvoidancePlanningContext a = makeContext(
			1, 0.0, 0.0, makeVelocity(2.0, 0.0, 0.0),
			makeVelocity(2.0, 0.0, 0.0));
		a.neighbors.push_back(makeNeighbor(
			1, makeState(2, 8.0, 0.0, makeVelocity(-2.0, 0.0, 0.0)), true));
		avoidance::AvoidancePlanningContext b = makeContext(
			2, 8.0, 0.0, makeVelocity(-2.0, 0.0, 0.0),
			makeVelocity(-2.0, 0.0, 0.0));
		b.neighbors.push_back(makeNeighbor(
			2, makeState(1, 0.0, 0.0, makeVelocity(2.0, 0.0, 0.0)), true));
		const core::AvoidanceCommand a_command = planner.plan(a);
		const core::AvoidanceCommand b_command = planner.plan(b);
		ok = checkOutput(a_command, a, config, "reciprocal A") && ok;
		ok = checkOutput(b_command, b, config, "reciprocal B") && ok;
		ok = check(a_command.active && b_command.active,
			"reciprocal both active") && ok;
		ok = check(nearlyEqual(a_command.desired_velocity.east_mps,
			-b_command.desired_velocity.east_mps, 1.0e-7),
			"reciprocal symmetric east") && ok;
		ok = check(nearlyEqual(a_command.desired_velocity.north_mps,
			-b_command.desired_velocity.north_mps, 1.0e-7),
			"reciprocal symmetric north") && ok;
	}

	{
		avoidance::AvoidancePlanningContext context = makeContext(
			1, 0.0, 0.0, makeVelocity(2.0, 2.0, 0.0),
			makeVelocity(2.0, 2.0, 0.0));
		context.neighbors.push_back(makeNeighbor(
			1, makeState(2, 8.0, 0.0, makeVelocity(-2.0, 2.0, 0.0)), true));
		context.neighbors.push_back(makeNeighbor(
			1, makeState(3, 0.0, 8.0, makeVelocity(2.0, -2.0, 0.0)), true));
		avoidance::AvoidancePlanningContext east_only = context;
		east_only.neighbors.pop_back();
		avoidance::AvoidancePlanningContext north_only = context;
		north_only.neighbors.erase(north_only.neighbors.begin());
		const core::AvoidanceCommand command = planner.plan(context);
		const core::AvoidanceCommand east_command = planner.plan(east_only);
		const core::AvoidanceCommand north_command = planner.plan(north_only);
		ok = checkOutput(command, context, config, "multi constraint") && ok;
		ok = check(command.active, "multi constraint active") && ok;
		ok = check(!equalVelocity(command.desired_velocity,
			context.preferred_velocity), "multi constraint changes preferred") && ok;
		ok = check(!equalVelocity(command.desired_velocity,
			east_command.desired_velocity), "north constraint participates") && ok;
		ok = check(!equalVelocity(command.desired_velocity,
			north_command.desired_velocity), "east constraint participates") && ok;
	}

	{
		avoidance::AvoidancePlanningContext context = makeContext(
			1, 0.0, 0.0, makeVelocity(2.0, 1.0, 0.0),
			makeVelocity(2.0, 1.0, 0.0));
		context.neighbors.push_back(makeNeighbor(
			1, makeState(2, 7.0, 0.0, makeVelocity(-2.0, 0.0, 0.0)), true));
		context.neighbors.push_back(makeNeighbor(
			1, makeState(3, -3.5, 6.0, makeVelocity(1.0, -2.0, 0.0)), true));
		const core::AvoidanceCommand command = planner.plan(context);
		ok = checkOutput(command, context, config, "three uav converge") && ok;
	}

	{
		const double distances[] = { 2.0 + 1.0e-9, 1.5, 1.0e-12 };
		for (int index = 0; index < 3; ++index)
		{
			avoidance::AvoidancePlanningContext context = makeContext(
				1, 0.0, 0.0, makeVelocity(0.0, 0.0, 0.0),
				makeVelocity(0.0, 0.0, 0.0));
			context.neighbors.push_back(makeNeighbor(
				1, makeState(2, distances[index], 0.0,
					makeVelocity(0.0, 0.0, 0.0)), true));
			const core::AvoidanceCommand command = planner.plan(context);
			ok = checkOutput(command, context, config,
				"near or inside radius") && ok;
			if (distances[index] < config.safety_radius_m)
			{
				ok = check(command.active,
					"inside radius active recovery") && ok;
			}
		}
	}

	{
		avoidance::AvoidancePlanningContext a = makeContext(
			1, 0.0, 0.0, makeVelocity(0.0, 0.0, 0.0),
			makeVelocity(0.0, 0.0, 0.0));
		a.neighbors.push_back(makeNeighbor(
			1, makeState(2, 0.0, 0.0, makeVelocity(0.0, 0.0, 0.0)), true));
		avoidance::AvoidancePlanningContext b = makeContext(
			2, 0.0, 0.0, makeVelocity(0.0, 0.0, 0.0),
			makeVelocity(0.0, 0.0, 0.0));
		b.neighbors.push_back(makeNeighbor(
			2, makeState(1, 0.0, 0.0, makeVelocity(0.0, 0.0, 0.0)), true));
		const core::AvoidanceCommand a_command = planner.plan(a);
		const core::AvoidanceCommand b_command = planner.plan(b);
		ok = checkOutput(a_command, a, config, "overlap A") && ok;
		ok = checkOutput(b_command, b, config, "overlap B") && ok;
		ok = check(a_command.active && b_command.active, "overlap active") && ok;
		ok = check(nearlyEqual(a_command.desired_velocity.east_mps,
			-b_command.desired_velocity.east_mps, 1.0e-7),
			"overlap deterministic separation") && ok;
	}

	{
		avoidance::AvoidancePlanningContext context = makeContext(
			1, 0.0, 0.0, makeVelocity(1.0, 1.0, 0.0),
			makeVelocity(1.0, 1.0, 0.0));
		context.neighbors.push_back(makeNeighbor(
			1, makeState(2, 20.0, 0.0, makeVelocity(1.0, 1.0, 0.0)), true));
		const core::AvoidanceCommand command = planner.plan(context);
		ok = checkOutput(command, context, config, "zero relative velocity") && ok;
	}

	{
		avoidance::AvoidancePlanningContext context = makeContext(
			1, 0.0, 0.0, makeVelocity(2.0, 0.0, 0.0),
			makeVelocity(2.0, 0.0, 0.0));
		avoidance::NeighborAvoidanceInput wrong_self = makeNeighbor(
			99, makeState(2, 8.0, 0.0, makeVelocity(-2.0, 0.0, 0.0)), true);
		avoidance::NeighborAvoidanceInput wrong_peer = makeNeighbor(
			1, makeState(3, 8.0, 0.0, makeVelocity(-2.0, 0.0, 0.0)), true);
		wrong_peer.conflict.peer_id = 2;
		context.neighbors.push_back(wrong_self);
		context.neighbors.push_back(wrong_peer);
		const core::AvoidanceCommand command = planner.plan(context);
		ok = checkOutput(command, context, config, "id mismatch") && ok;
		ok = check(!command.active, "id mismatch inactive") && ok;
		ok = check(equalVelocity(command.desired_velocity,
			context.preferred_velocity), "id mismatch ignored") && ok;
	}

	{
		avoidance::OrcaConfig limited_config = makeConfig();
		limited_config.max_speed_mps = 3.0;
		avoidance::OrcaPlanner limited_planner(limited_config);
		avoidance::AvoidancePlanningContext context = makeContext(
			1, 0.0, 0.0, makeVelocity(10.0, 0.0, 2.0),
			makeVelocity(10.0, 0.0, 2.0));
		const core::AvoidanceCommand command = limited_planner.plan(context);
		ok = checkOutput(command, context, limited_config, "three dimensional limit") && ok;
		ok = check(nearlyEqual(command.desired_velocity.up_mps, 2.0),
			"preferred up retained") && ok;
	}

	{
		avoidance::AvoidancePlanningContext context = makeContext(
			1, 0.0, 0.0, makeVelocity(2.0, 0.0, 0.0),
			makeVelocity(2.0, 0.0, 0.0));
		context.neighbors.push_back(makeNeighbor(
			1, makeState(2, 8.0, 1.0, makeVelocity(-2.0, 0.0, 0.0)), true));
		const core::AvoidanceCommand first = planner.plan(context);
		const core::AvoidanceCommand second = planner.plan(context);
		ok = check(equalVelocity(first.desired_velocity, second.desired_velocity, 0.0),
			"deterministic velocity") && ok;
		ok = check(first.active == second.active, "deterministic active") && ok;
	}

	{
		avoidance::IAvoidancePlanner* interface_planner = &planner;
		avoidance::AvoidancePlanningContext context = makeContext(
			1, 0.0, 0.0, makeVelocity(2.0, 0.0, 0.0),
			makeVelocity(2.0, 0.0, 0.0));
		context.neighbors.push_back(makeNeighbor(
			1, makeState(2, 8.0, 0.0, makeVelocity(-2.0, 0.0, 0.0)), true));
		const core::AvoidanceCommand command = interface_planner->plan(context);
		ok = checkOutput(command, context, config, "interface pointer") && ok;
		ok = check(std::string(interface_planner->name()) == "ORCA",
			"interface pointer name") && ok;
	}

	if (!ok)
	{
		return 1;
	}

	std::cout << "All ORCA planner tests passed." << std::endl;
	return 0;
}
