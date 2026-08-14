#include "multi_uav/avoidance/DelayAwareOrcaPlanner.hpp"
#include "multi_uav/avoidance/OrcaPlanner.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <string>

namespace
{
	namespace avoidance = multi_uav::avoidance;
	namespace core = multi_uav::core;

	const double kTolerance = 1.0e-8;

	core::Velocity3D velocity(double east, double north, double up = 0.0)
	{
		core::Velocity3D result;
		result.east_mps = east;
		result.north_mps = north;
		result.up_mps = up;
		return result;
	}

	core::UavState state(
		core::UavId id,
		double east,
		double north,
		const core::Velocity3D& current)
	{
		core::UavState result;
		result.uav_id = id;
		result.position.east_m = east;
		result.position.north_m = north;
		result.position.up_m = 0.0;
		result.velocity = current;
		return result;
	}

	avoidance::NeighborAvoidanceInput neighbor(
		core::UavId self_id,
		const core::UavState& peer,
		bool conflict = true)
	{
		avoidance::NeighborAvoidanceInput result;
		result.state = peer;
		result.conflict.self_id = self_id;
		result.conflict.peer_id = peer.uav_id;
		result.conflict.conflict = conflict;
		return result;
	}

	avoidance::CommunicationQuality quality(
		double age,
		double loss,
		bool stale = false)
	{
		avoidance::CommunicationQuality result;
		result.state_age_s = age;
		result.packet_loss_ratio = loss;
		result.stale = stale;
		return result;
	}

	avoidance::DelayAwarePlanningContext delayContext(
		const core::UavState& self,
		const core::Velocity3D& preferred)
	{
		avoidance::DelayAwarePlanningContext result;
		result.self_state = self;
		result.preferred_velocity = preferred;
		result.now_ms = 987654;
		return result;
	}

	void addNeighbor(
		avoidance::DelayAwarePlanningContext& context,
		const core::UavState& peer,
		const avoidance::CommunicationQuality& communication,
		bool conflict = true)
	{
		avoidance::DelayAwareNeighborInput input;
		input.avoidance = neighbor(
			context.self_state.uav_id,
			peer,
			conflict);
		input.communication = communication;
		context.neighbors.push_back(input);
	}

	avoidance::AvoidancePlanningContext standardContext(
		const avoidance::DelayAwarePlanningContext& source)
	{
		avoidance::AvoidancePlanningContext result;
		result.self_state = source.self_state;
		result.preferred_velocity = source.preferred_velocity;
		result.now_ms = source.now_ms;
		for (const avoidance::DelayAwareNeighborInput& input : source.neighbors)
		{
			result.neighbors.push_back(input.avoidance);
		}
		return result;
	}

	avoidance::DelayAwareOrcaConfig config()
	{
		avoidance::DelayAwareOrcaConfig result;
		result.base_safety_radius_m = 2.0;
		result.time_horizon_s = 5.0;
		result.collision_time_step_s = 0.2;
		result.max_speed_mps = 4.0;
		result.k_velocity_s = 0.25;
		result.k_state_age_mps = 1.5;
		result.k_loss_m = 2.0;
		result.stale_margin_m = 1.5;
		result.max_velocity_margin_m = 2.0;
		result.max_age_margin_m = 5.0;
		result.max_loss_margin_m = 2.0;
		result.max_stale_margin_m = 1.5;
		result.minimum_effective_radius_m = 1.0;
		result.maximum_effective_radius_m = 9.0;
		result.epsilon = 1.0e-6;
		return result;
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

	double speed(const core::Velocity3D& value)
	{
		return std::sqrt(
			value.east_mps * value.east_mps +
			value.north_mps * value.north_mps +
			value.up_mps * value.up_mps);
	}

	bool finiteVelocity(const core::Velocity3D& value)
	{
		return std::isfinite(value.east_mps) &&
			std::isfinite(value.north_mps) &&
			std::isfinite(value.up_mps);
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
		const avoidance::DelayAwarePlanningContext& context,
		const avoidance::DelayAwareOrcaConfig& planner_config,
		const std::string& description)
	{
		bool ok = true;
		ok = check(command.uav_id == context.self_state.uav_id,
			description + " id") && ok;
		ok = check(command.timestamp_ms == context.now_ms,
			description + " timestamp") && ok;
		ok = check(finiteVelocity(command.desired_velocity),
			description + " finite") && ok;
		ok = check(speed(command.desired_velocity) <=
			planner_config.max_speed_mps + kTolerance,
			description + " max speed") && ok;
		return ok;
	}
}

int main()
{
	bool ok = true;
	const avoidance::DelayAwareOrcaConfig planner_config = config();
	avoidance::DelayAwareOrcaPlanner planner(planner_config);

	ok = check(std::string(planner.name()) == "DelayAwareORCA",
		"planner name") && ok;

	{
		const double normal = planner.effectiveSafetyRadius(
			0.0, quality(0.0, 0.0));
		const double low_speed = planner.effectiveSafetyRadius(
			0.2, quality(0.01, 0.01));
		ok = check(nearlyEqual(normal,
			planner_config.base_safety_radius_m),
			"normal communication base radius") && ok;
		ok = check(low_speed >= normal && low_speed - normal < 0.1,
			"normal communication remains near base") && ok;
	}

	{
		const double age0 = planner.effectiveSafetyRadius(
			0.0, quality(0.0, 0.0));
		const double age1 = planner.effectiveSafetyRadius(
			0.0, quality(1.0, 0.0));
		const double age3 = planner.effectiveSafetyRadius(
			0.0, quality(3.0, 0.0));
		ok = check(age0 <= age1 && age1 <= age3,
			"state age monotonic") && ok;
		ok = check(nearlyEqual(
			planner.effectiveSafetyRadius(0.0, quality(-5.0, 0.0)),
			age0), "negative state age clamp") && ok;
	}

	{
		const double speed0 = planner.effectiveSafetyRadius(
			0.0, quality(0.0, 0.0));
		const double speed2 = planner.effectiveSafetyRadius(
			2.0, quality(0.0, 0.0));
		const double speed20 = planner.effectiveSafetyRadius(
			20.0, quality(0.0, 0.0));
		ok = check(speed0 <= speed2 && speed2 <= speed20,
			"relative speed monotonic") && ok;
		ok = check(speed20 - speed0 <=
			planner_config.max_velocity_margin_m + kTolerance,
			"velocity margin capped") && ok;
	}

	{
		const double loss0 = planner.effectiveSafetyRadius(
			0.0, quality(0.0, 0.0));
		const double loss_half = planner.effectiveSafetyRadius(
			0.0, quality(0.0, 0.5));
		const double loss1 = planner.effectiveSafetyRadius(
			0.0, quality(0.0, 1.0));
		ok = check(loss0 <= loss_half && loss_half <= loss1,
			"packet loss monotonic") && ok;
		ok = check(nearlyEqual(
			planner.effectiveSafetyRadius(0.0, quality(0.0, -5.0)),
			loss0), "negative packet loss clamp") && ok;
		ok = check(nearlyEqual(
			planner.effectiveSafetyRadius(0.0, quality(0.0, 5.0)),
			loss1), "large packet loss clamp") && ok;
	}

	{
		const double fresh = planner.effectiveSafetyRadius(
			1.0, quality(1.0, 0.2, false));
		const double stale = planner.effectiveSafetyRadius(
			1.0, quality(1.0, 0.2, true));
		ok = check(stale > fresh, "stale adds bounded margin") && ok;
	}

	{
		const double huge = planner.effectiveSafetyRadius(
			1.0e100, quality(1.0e100, 1.0e100, true));
		ok = check(nearlyEqual(huge,
			planner_config.maximum_effective_radius_m),
			"effective radius maximum clamp") && ok;
	}

	{
		const double nan = std::numeric_limits<double>::quiet_NaN();
		const double infinity = std::numeric_limits<double>::infinity();
		const double nan_radius = planner.effectiveSafetyRadius(
			nan, quality(nan, nan, true));
		const double infinity_radius = planner.effectiveSafetyRadius(
			infinity, quality(infinity, infinity, true));
		ok = check(std::isfinite(nan_radius), "NaN radius finite") && ok;
		ok = check(std::isfinite(infinity_radius), "Inf radius finite") && ok;
		ok = check(infinity_radius <=
			planner_config.maximum_effective_radius_m,
			"Inf radius clamped") && ok;
	}

	{
		avoidance::DelayAwareOrcaConfig fair_config = planner_config;
		fair_config.k_velocity_s = 0.0;
		fair_config.k_state_age_mps = 0.0;
		fair_config.k_loss_m = 0.0;
		fair_config.stale_margin_m = 0.0;
		avoidance::DelayAwareOrcaPlanner delay_planner(fair_config);
		avoidance::OrcaConfig standard_config;
		standard_config.safety_radius_m = fair_config.base_safety_radius_m;
		standard_config.time_horizon_s = fair_config.time_horizon_s;
		standard_config.collision_time_step_s =
			fair_config.collision_time_step_s;
		standard_config.max_speed_mps = fair_config.max_speed_mps;
		standard_config.epsilon = fair_config.epsilon;
		avoidance::OrcaPlanner standard_planner(standard_config);

		avoidance::DelayAwarePlanningContext context = delayContext(
			state(1, 0.0, 0.0, velocity(2.0, 0.0)), velocity(2.0, 0.0));
		addNeighbor(context,
			state(2, 8.0, 0.0, velocity(-2.0, 0.0)),
			quality(0.0, 0.0));
		const core::AvoidanceCommand delay_command =
			delay_planner.planWithCommunication(context);
		const core::AvoidanceCommand standard_command =
			standard_planner.plan(standardContext(context));
		ok = check(equalVelocity(delay_command.desired_velocity,
			standard_command.desired_velocity, 0.0),
			"zero margins exactly match standard ORCA") && ok;
		ok = check(delay_command.active == standard_command.active,
			"zero margins match standard active") && ok;
	}

	{
		avoidance::DelayAwareOrcaConfig early_config = planner_config;
		early_config.k_velocity_s = 0.0;
		early_config.k_state_age_mps = 2.0;
		early_config.max_age_margin_m = 6.0;
		avoidance::DelayAwareOrcaPlanner early_planner(early_config);
		avoidance::DelayAwarePlanningContext low = delayContext(
			state(1, 0.0, 0.0, velocity(2.0, 0.0)), velocity(2.0, 0.0));
		addNeighbor(low,
			state(2, 22.0, 0.0, velocity(-2.0, 0.0)),
			quality(0.0, 0.0));
		avoidance::DelayAwarePlanningContext high = low;
		high.neighbors[0].communication.state_age_s = 3.0;
		const core::AvoidanceCommand low_command =
			early_planner.planWithCommunication(low);
		const core::AvoidanceCommand high_command =
			early_planner.planWithCommunication(high);
		ok = checkOutput(low_command, low, early_config, "low age head on") && ok;
		ok = checkOutput(high_command, high, early_config, "high age head on") && ok;
		ok = check(!low_command.active, "low age head on not yet constrained") && ok;
		ok = check(high_command.active, "high age head on earlier avoidance") && ok;
		ok = check(!equalVelocity(high_command.desired_velocity,
			low_command.desired_velocity), "high age stronger change") && ok;
	}

	{
		avoidance::DelayAwarePlanningContext fresh = delayContext(
			state(1, 0.0, 0.0, velocity(2.0, 0.0)), velocity(2.0, 0.0));
		addNeighbor(fresh,
			state(2, 10.0, 10.0, velocity(0.0, -2.0)),
			quality(0.0, 0.0));
		avoidance::DelayAwarePlanningContext degraded = fresh;
		degraded.neighbors[0].communication = quality(3.0, 0.8, true);
		const core::AvoidanceCommand fresh_command =
			planner.planWithCommunication(fresh);
		const core::AvoidanceCommand degraded_command =
			planner.planWithCommunication(degraded);
		ok = checkOutput(fresh_command, fresh, planner_config,
			"fresh crossing") && ok;
		ok = checkOutput(degraded_command, degraded, planner_config,
			"degraded crossing") && ok;
		ok = check(!equalVelocity(fresh_command.desired_velocity,
			degraded_command.desired_velocity),
			"degraded crossing expands constraint") && ok;
	}

	{
		avoidance::DelayAwarePlanningContext context = delayContext(
			state(1, 0.0, 0.0, velocity(2.0, 1.0)), velocity(2.0, 1.0));
		addNeighbor(context,
			state(2, 8.0, 0.0, velocity(-2.0, 0.0)),
			quality(0.1, 0.0));
		addNeighbor(context,
			state(3, 0.0, 8.0, velocity(0.0, -2.0)),
			quality(3.0, 0.8, true));
		const double radius_a = planner.effectiveSafetyRadius(
			std::sqrt(17.0), context.neighbors[0].communication);
		const double radius_b = planner.effectiveSafetyRadius(
			std::sqrt(13.0), context.neighbors[1].communication);
		const core::AvoidanceCommand command = planner.planWithCommunication(context);
		ok = check(radius_b > radius_a,
			"three UAV neighbors have independent radii") && ok;
		ok = checkOutput(command, context, planner_config,
			"three UAV different quality") && ok;
	}

	{
		avoidance::DelayAwarePlanningContext context = delayContext(
			state(1, 0.0, 0.0, velocity(2.0, 0.0)), velocity(2.0, 0.0));
		addNeighbor(context,
			state(2, 8.0, 0.0, velocity(-2.0, 0.0)),
			quality(100.0, 1.0, true));
		context.neighbors[0].avoidance.conflict.self_id = 99;
		const core::AvoidanceCommand command = planner.planWithCommunication(context);
		ok = checkOutput(command, context, planner_config, "ID mismatch") && ok;
		ok = check(!command.active, "ID mismatch ignored") && ok;
		ok = check(equalVelocity(command.desired_velocity,
			context.preferred_velocity), "ID mismatch preferred") && ok;
	}

	{
		avoidance::DelayAwarePlanningContext context = delayContext(
			state(1, 0.0, 0.0, velocity(2.0, 0.0)), velocity(2.0, 0.0));
		addNeighbor(context,
			state(2, 8.0, 0.0, velocity(-2.0, 0.0)),
			quality(100.0, 1.0, true), false);
		const core::AvoidanceCommand command = planner.planWithCommunication(context);
		ok = checkOutput(command, context, planner_config, "no valid conflict") && ok;
		ok = check(!command.active, "poor communication alone does not trigger") && ok;
	}

	{
		avoidance::DelayAwareOrcaConfig limited_config = planner_config;
		limited_config.max_speed_mps = 2.0;
		avoidance::DelayAwareOrcaPlanner limited(limited_config);
		avoidance::DelayAwarePlanningContext context = delayContext(
			state(1, 0.0, 0.0, velocity(10.0, 0.0, 1.0)),
			velocity(10.0, 0.0, 1.0));
		addNeighbor(context,
			state(2, 5.0, 0.0, velocity(-2.0, 0.0)),
			quality(5.0, 1.0, true));
		const core::AvoidanceCommand command = limited.planWithCommunication(context);
		ok = checkOutput(command, context, limited_config, "max speed") && ok;
	}

	{
		avoidance::DelayAwarePlanningContext context = delayContext(
			state(1, 0.0, 0.0, velocity(0.0, 0.0)), velocity(0.0, 0.0));
		addNeighbor(context,
			state(2, 0.0, 0.0, velocity(0.0, 0.0)),
			quality(5.0, 1.0, true));
		const core::AvoidanceCommand command = planner.planWithCommunication(context);
		ok = checkOutput(command, context, planner_config, "complete overlap") && ok;
		ok = check(command.active, "complete overlap recovery active") && ok;
	}

	{
		const double nan = std::numeric_limits<double>::quiet_NaN();
		const double infinity = std::numeric_limits<double>::infinity();
		avoidance::DelayAwarePlanningContext context = delayContext(
			state(1, 0.0, 0.0, velocity(2.0, 0.0)), velocity(2.0, 0.0));
		addNeighbor(context,
			state(2, 8.0, 0.0, velocity(-2.0, 0.0)),
			quality(nan, infinity, true));
		const core::AvoidanceCommand command = planner.planWithCommunication(context);
		ok = checkOutput(command, context, planner_config,
			"non-finite communication") && ok;
	}

	{
		avoidance::DelayAwarePlanningContext context = delayContext(
			state(1, 0.0, 0.0, velocity(2.0, 0.0)), velocity(2.0, 0.0));
		addNeighbor(context,
			state(2, 8.0, 1.0, velocity(-2.0, 0.0)),
			quality(2.0, 0.5, true));
		const core::AvoidanceCommand first = planner.planWithCommunication(context);
		const core::AvoidanceCommand second = planner.planWithCommunication(context);
		ok = check(equalVelocity(first.desired_velocity,
			second.desired_velocity, 0.0), "deterministic velocity") && ok;
		ok = check(first.active == second.active, "deterministic active") && ok;
	}

	{
		avoidance::IAvoidancePlanner* interface_planner = &planner;
		avoidance::AvoidancePlanningContext context;
		context.self_state = state(1, 0.0, 0.0, velocity(2.0, 0.0));
		context.preferred_velocity = velocity(2.0, 0.0);
		context.now_ms = 112233;
		context.neighbors.push_back(neighbor(
			1, state(2, 8.0, 0.0, velocity(-2.0, 0.0))));
		const core::AvoidanceCommand command = interface_planner->plan(context);
		ok = check(command.uav_id == context.self_state.uav_id,
			"IAvoidancePlanner id") && ok;
		ok = check(command.timestamp_ms == context.now_ms,
			"IAvoidancePlanner timestamp") && ok;
		ok = check(finiteVelocity(command.desired_velocity),
			"IAvoidancePlanner finite") && ok;
	}

	if (!ok)
	{
		return 1;
	}

	std::cout << "All Delay-aware ORCA planner tests passed." << std::endl;
	return 0;
}
