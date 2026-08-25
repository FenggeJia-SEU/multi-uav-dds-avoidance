#include "multi_uav/avoidance/DelayAwareOrcaPlanner.hpp"
#include "multi_uav/avoidance/OrcaPlanner.hpp"

#include "OrcaSolver.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace
{
	namespace avoidance = multi_uav::avoidance;
	namespace core = multi_uav::core;
	namespace detail = multi_uav::avoidance::detail;

	const double kTolerance = 1.0e-7;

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
		const core::UavState& peer)
	{
		avoidance::NeighborAvoidanceInput result;
		result.state = peer;
		result.conflict.self_id = self_id;
		result.conflict.peer_id = peer.uav_id;
		result.conflict.conflict = true;
		return result;
	}

	avoidance::AvoidancePlanningContext context(
		core::UavId self_id,
		double east,
		double north,
		const core::Velocity3D& current,
		const core::Velocity3D& preferred)
	{
		avoidance::AvoidancePlanningContext result;
		result.self_state = state(self_id, east, north, current);
		result.preferred_velocity = preferred;
		result.now_ms = 246810;
		return result;
	}

	detail::OrcaSolveParameters parameters(
		double horizon = 10.0,
		double time_step = 0.2,
		double max_speed = 4.0)
	{
		detail::OrcaSolveParameters result;
		result.time_horizon_s = horizon;
		result.collision_time_step_s = time_step;
		result.max_speed_mps = max_speed;
		result.epsilon = 1.0e-6;
		return result;
	}

	core::AvoidanceCommand solve(
		const avoidance::AvoidancePlanningContext& planning_context,
		const detail::OrcaSolveParameters& solve_parameters,
		const std::vector<double>& combined_radii,
		detail::OrcaSolveDiagnostics& diagnostics)
	{
		std::vector<detail::OrcaNeighborConstraintInput> inputs;
		for (std::size_t index = 0;
			index < planning_context.neighbors.size();
			++index)
		{
			detail::OrcaNeighborConstraintInput input;
			input.neighbor = &planning_context.neighbors[index];
			input.safety_radius_m = combined_radii[index];
			inputs.push_back(input);
		}
		return detail::solveOrca(
			planning_context,
			solve_parameters,
			inputs,
			&diagnostics);
	}

	double violation(
		const detail::OrcaHalfPlane& half_plane,
		const core::Velocity3D& result)
	{
		const double delta_east =
			half_plane.point_east_mps - result.east_mps;
		const double delta_north =
			half_plane.point_north_mps - result.north_mps;
		return half_plane.direction_east * delta_north -
			half_plane.direction_north * delta_east;
	}

	double maximumViolation(
		const std::vector<detail::OrcaHalfPlane>& half_planes,
		const core::Velocity3D& result)
	{
		double maximum = 0.0;
		for (const detail::OrcaHalfPlane& half_plane : half_planes)
		{
			maximum = std::max(maximum, violation(half_plane, result));
		}
		return maximum;
	}

	bool allSatisfied(
		const std::vector<detail::OrcaHalfPlane>& half_planes,
		const core::Velocity3D& result)
	{
		for (const detail::OrcaHalfPlane& half_plane : half_planes)
		{
			if (violation(half_plane, result) > kTolerance)
			{
				return false;
			}
		}
		return true;
	}

	double speed(const core::Velocity3D& result)
	{
		return std::sqrt(
			result.east_mps * result.east_mps +
			result.north_mps * result.north_mps +
			result.up_mps * result.up_mps);
	}

	bool finite(const core::Velocity3D& result)
	{
		return std::isfinite(result.east_mps) &&
			std::isfinite(result.north_mps) &&
			std::isfinite(result.up_mps);
	}

	bool nearlyEqual(double lhs, double rhs)
	{
		return std::fabs(lhs - rhs) <= kTolerance;
	}

	bool check(bool condition, const std::string& description)
	{
		if (!condition)
		{
			std::cerr << "FAILED: " << description << std::endl;
		}
		return condition;
	}
}

int main()
{
	bool ok = true;

	{
		avoidance::AvoidancePlanningContext input = context(
			1, 0.0, 0.0, velocity(1.0, 0.0), velocity(3.0, 1.0));
		detail::OrcaSolveDiagnostics diagnostics;
		const core::AvoidanceCommand command = solve(
			input, parameters(8.0, 0.1, 8.0),
			std::vector<double>(), diagnostics);
		ok = check(!command.active && !diagnostics.used_progress_bias,
			"no conflict never activates progress bias") && ok;
		ok = check(command.desired_velocity.east_mps == 3.0 &&
			command.desired_velocity.north_mps == 1.0,
			"no conflict preserves preferred velocity exactly") && ok;
	}

	{
		avoidance::AvoidancePlanningContext a = context(
			1, -25.0, 0.0, velocity(3.0, 0.0), velocity(5.0, 0.0));
		a.neighbors.push_back(neighbor(
			1, state(2, 25.0, 0.0, velocity(-3.0, 0.0))));
		avoidance::AvoidancePlanningContext b = context(
			2, 25.0, 0.0, velocity(-3.0, 0.0), velocity(-5.0, 0.0));
		b.neighbors.push_back(neighbor(
			2, state(1, -25.0, 0.0, velocity(3.0, 0.0))));
		detail::OrcaSolveDiagnostics a_diagnostics;
		detail::OrcaSolveDiagnostics b_diagnostics;
		const core::AvoidanceCommand a_command = solve(
			a, parameters(8.0, 0.1, 8.0),
			std::vector<double>(1, 3.0), a_diagnostics);
		const core::AvoidanceCommand b_command = solve(
			b, parameters(8.0, 0.1, 8.0),
			std::vector<double>(1, 3.0), b_diagnostics);
		ok = check(a_diagnostics.used_progress_bias &&
			b_diagnostics.used_progress_bias,
			"symmetric head-on triggers progress bias") && ok;
		ok = check(a_command.desired_velocity.north_mps < 0.0 &&
			b_command.desired_velocity.north_mps > 0.0,
			"reciprocal UAVs receive complementary lateral motion") && ok;
		ok = check(nearlyEqual(a_command.desired_velocity.east_mps,
			-b_command.desired_velocity.east_mps) &&
			nearlyEqual(a_command.desired_velocity.north_mps,
			-b_command.desired_velocity.north_mps),
			"symmetric progress bias remains reciprocal") && ok;
		ok = check(a_diagnostics.fully_feasible &&
			b_diagnostics.fully_feasible &&
			allSatisfied(a_diagnostics.half_planes,
				a_command.desired_velocity) &&
			allSatisfied(b_diagnostics.half_planes,
				b_command.desired_velocity),
			"progress-biased head-on results satisfy half-planes") && ok;

		avoidance::AvoidancePlanningContext rotated = context(
			1, 0.0, -25.0, velocity(0.0, 3.0), velocity(0.0, 5.0));
		rotated.neighbors.push_back(neighbor(
			1, state(2, 0.0, 25.0, velocity(0.0, -3.0))));
		detail::OrcaSolveDiagnostics rotated_diagnostics;
		const core::AvoidanceCommand rotated_command = solve(
			rotated, parameters(8.0, 0.1, 8.0),
			std::vector<double>(1, 3.0), rotated_diagnostics);
		ok = check(rotated_diagnostics.used_progress_bias,
			"rotated symmetric case triggers progress bias") && ok;
		ok = check(nearlyEqual(
			rotated_command.desired_velocity.east_mps,
			-a_command.desired_velocity.north_mps) &&
			nearlyEqual(rotated_command.desired_velocity.north_mps,
				a_command.desired_velocity.east_mps),
			"progress-biased output rotates with the scenario") && ok;
		ok = check(allSatisfied(rotated_diagnostics.half_planes,
			rotated_command.desired_velocity),
			"rotated progress-biased result satisfies half-plane") && ok;
	}

	{
		avoidance::AvoidancePlanningContext input = context(
			1, 0.0, 0.0, velocity(5.0, 0.0), velocity(5.0, 0.0));
		input.neighbors.push_back(neighbor(
			1, state(2, 40.0, 2.0, velocity(-5.0, 0.0))));
		detail::OrcaSolveDiagnostics diagnostics;
		const core::AvoidanceCommand command = solve(
			input, parameters(8.0, 0.1, 8.0),
			std::vector<double>(1, 3.0), diagnostics);
		ok = check(command.active,
			"asymmetric normal conflict remains active") && ok;
		ok = check(!diagnostics.used_progress_bias,
			"asymmetric normal conflict avoids unnecessary progress bias") && ok;
		ok = check(allSatisfied(diagnostics.half_planes,
			command.desired_velocity),
			"asymmetric normal result satisfies half-plane") && ok;
	}

	{
		avoidance::AvoidancePlanningContext input = context(
			1, -25.0, 0.0, velocity(3.0, 0.0), velocity(5.0, 0.0));
		input.neighbors.push_back(neighbor(
			1, state(2, 12.5, -21.6506350946,
				velocity(-1.5, 2.59807621135))));
		input.neighbors.push_back(neighbor(
			1, state(3, 12.5, 21.6506350946,
				velocity(-1.5, -2.59807621135))));
		detail::OrcaSolveDiagnostics first_diagnostics;
		detail::OrcaSolveDiagnostics second_diagnostics;
		const core::AvoidanceCommand first = solve(
			input, parameters(8.0, 0.1, 8.0),
			std::vector<double>(2, 3.0), first_diagnostics);
		const core::AvoidanceCommand second = solve(
			input, parameters(8.0, 0.1, 8.0),
			std::vector<double>(2, 3.0), second_diagnostics);
		ok = check(first_diagnostics.used_progress_bias,
			"symmetric three-UAV convergence triggers progress bias") && ok;
		ok = check(nearlyEqual(first.desired_velocity.east_mps,
			second.desired_velocity.east_mps) &&
			nearlyEqual(first.desired_velocity.north_mps,
				second.desired_velocity.north_mps),
			"three-UAV progress bias is deterministic") && ok;
		ok = check(first_diagnostics.fully_feasible &&
			allSatisfied(first_diagnostics.half_planes,
				first.desired_velocity),
			"three-UAV progress-biased result satisfies all half-planes") && ok;
	}

	{
		avoidance::AvoidancePlanningContext input = context(
			1, 0.0, 0.0, velocity(2.0, 0.0), velocity(2.0, 0.0));
		input.neighbors.push_back(neighbor(
			1, state(2, 8.0, 0.0, velocity(-2.0, 0.0))));
		detail::OrcaSolveDiagnostics diagnostics;
		const core::AvoidanceCommand command = solve(
			input, parameters(), std::vector<double>(1, 2.0), diagnostics);
		ok = check(diagnostics.fully_feasible,
			"single constraint reports feasible") && ok;
		ok = check(diagnostics.half_planes.size() == 1U,
			"single constraint constructed") && ok;
		ok = check(allSatisfied(diagnostics.half_planes,
			command.desired_velocity), "single half-plane satisfied") && ok;
	}

	{
		avoidance::AvoidancePlanningContext input = context(
			1, 0.0, 0.0, velocity(2.0, 2.0), velocity(2.0, 2.0));
		input.neighbors.push_back(neighbor(
			1, state(2, 8.0, 0.0, velocity(-2.0, 2.0))));
		input.neighbors.push_back(neighbor(
			1, state(3, 0.0, 8.0, velocity(2.0, -2.0))));
		detail::OrcaSolveDiagnostics diagnostics;
		const core::AvoidanceCommand command = solve(
			input, parameters(), std::vector<double>(2, 2.0), diagnostics);
		ok = check(diagnostics.fully_feasible,
			"multiple constraints report feasible") && ok;
		ok = check(diagnostics.half_planes.size() == 2U,
			"multiple constraints constructed") && ok;
		ok = check(allSatisfied(diagnostics.half_planes,
			command.desired_velocity), "all multiple half-planes satisfied") && ok;
	}

	{
		avoidance::AvoidancePlanningContext input = context(
			1, 0.0, 0.0, velocity(2.0, 1.0), velocity(2.0, 1.0));
		input.neighbors.push_back(neighbor(
			1, state(2, 7.0, 0.0, velocity(-2.0, 0.0))));
		input.neighbors.push_back(neighbor(
			1, state(3, -3.5, 6.0, velocity(1.0, -2.0))));
		detail::OrcaSolveDiagnostics diagnostics;
		const core::AvoidanceCommand command = solve(
			input, parameters(), std::vector<double>(2, 2.0), diagnostics);
		ok = check(diagnostics.fully_feasible,
			"three UAV convergence reports feasible") && ok;
		ok = check(allSatisfied(diagnostics.half_planes,
			command.desired_velocity), "three UAV half-planes satisfied") && ok;
	}

	{
		avoidance::DelayAwareOrcaConfig config;
		config.base_safety_radius_m = 2.0;
		config.time_horizon_s = 10.0;
		config.collision_time_step_s = 0.2;
		config.max_speed_mps = 4.0;
		config.k_velocity_s = 0.1;
		config.k_state_age_mps = 0.5;
		config.k_loss_m = 1.0;
		config.max_velocity_margin_m = 1.0;
		config.max_age_margin_m = 2.0;
		config.max_loss_margin_m = 1.0;
		config.maximum_effective_radius_m = 6.0;
		avoidance::DelayAwareOrcaPlanner planner(config);

		avoidance::AvoidancePlanningContext delay_context;
		delay_context.self_state = state(1, 0.0, 0.0, velocity(1.5, 1.0));
		delay_context.preferred_velocity = velocity(1.5, 1.0);
		delay_context.now_ms = 13579;
		avoidance::NeighborAvoidanceInput first = neighbor(
			1, state(2, 12.0, 0.0, velocity(-1.5, 1.0)));
		first.communication.available = true;
		first.communication.state_age_s = 0.1;
		avoidance::NeighborAvoidanceInput second = neighbor(
			1, state(3, 0.0, 12.0, velocity(1.5, -1.0)));
		second.communication.available = true;
		second.communication.state_age_s = 2.0;
		second.communication.packet_loss_ratio = 0.5;
		delay_context.neighbors.push_back(first);
		delay_context.neighbors.push_back(second);

		const core::AvoidanceCommand planner_command =
			planner.plan(delay_context);
		avoidance::AvoidancePlanningContext base = delay_context;
		std::vector<double> radii;
		radii.push_back(planner.effectiveSafetyRadius(
			3.0, first.communication));
		radii.push_back(planner.effectiveSafetyRadius(
			2.0, second.communication));
		detail::OrcaSolveDiagnostics diagnostics;
		const core::AvoidanceCommand diagnostic_command = solve(
			base,
			parameters(
				config.time_horizon_s,
				config.collision_time_step_s,
				config.max_speed_mps),
			radii,
			diagnostics);
		ok = check(radii[1] > radii[0],
			"Delay-aware neighbors use different radii") && ok;
		ok = check(diagnostics.fully_feasible,
			"Delay-aware constraints report feasible") && ok;
		ok = check(allSatisfied(diagnostics.half_planes,
			planner_command.desired_velocity),
			"Delay-aware dynamic half-planes satisfied") && ok;
		ok = check(nearlyEqual(planner_command.desired_velocity.east_mps,
			diagnostic_command.desired_velocity.east_mps) &&
			nearlyEqual(planner_command.desired_velocity.north_mps,
				diagnostic_command.desired_velocity.north_mps),
			"Delay-aware planner uses shared solver result") && ok;
	}

	{
		avoidance::AvoidancePlanningContext input = context(
			2, 0.0, 0.0, velocity(0.0, 0.0), velocity(0.0, 0.0));
		input.neighbors.push_back(neighbor(
			2, state(1, 0.0, 0.0, velocity(0.0, 0.0))));
		input.neighbors.push_back(neighbor(
			2, state(3, 0.0, 0.0, velocity(0.0, 0.0))));
		detail::OrcaSolveDiagnostics diagnostics;
		const core::AvoidanceCommand command = solve(
			input, parameters(), std::vector<double>(2, 2.0), diagnostics);

		core::Velocity3D naive = velocity(-4.0, 0.0);
		const double naive_violation = maximumViolation(
			diagnostics.half_planes,
			naive);
		const double recovered_violation = maximumViolation(
			diagnostics.half_planes,
			command.desired_velocity);
		ok = check(diagnostics.half_planes.size() == 2U &&
			std::fabs(diagnostics.half_planes[0].point_east_mps) >
				diagnostics.sanitized_max_speed_mps &&
			std::fabs(diagnostics.half_planes[1].point_east_mps) >
				diagnostics.sanitized_max_speed_mps &&
			diagnostics.half_planes[0].direction_north *
				diagnostics.half_planes[1].direction_north < 0.0,
			"opposing half-planes exclude the complete speed circle") && ok;
		ok = check(!diagnostics.fully_feasible,
			"opposing overlap constraints are infeasible") && ok;
		ok = check(diagnostics.used_minimum_violation,
			"infeasible case uses minimum-violation stage") && ok;
		ok = check(finite(command.desired_velocity),
			"minimum-violation result finite") && ok;
		ok = check(speed(command.desired_velocity) <=
			diagnostics.sanitized_max_speed_mps + kTolerance,
			"minimum-violation result inside speed circle") && ok;
		ok = check(recovered_violation <= naive_violation + kTolerance,
			"minimum-violation result no worse than naive fallback") && ok;
		ok = check(nearlyEqual(recovered_violation,
			diagnostics.max_constraint_violation),
			"diagnostic violation matches direct check") && ok;
	}

	{
		const double nan = std::numeric_limits<double>::quiet_NaN();
		avoidance::AvoidancePlanningContext a = context(
			1, 0.0, 0.0, velocity(0.0, 0.0), velocity(0.0, 0.0));
		a.neighbors.push_back(neighbor(
			1, state(2, nan, 0.0, velocity(0.0, 0.0))));
		avoidance::AvoidancePlanningContext b = context(
			2, 0.0, 0.0, velocity(0.0, 0.0), velocity(0.0, 0.0));
		b.neighbors.push_back(neighbor(
			2, state(1, nan, 0.0, velocity(0.0, 0.0))));
		detail::OrcaSolveDiagnostics a_diagnostics;
		detail::OrcaSolveDiagnostics b_diagnostics;
		const core::AvoidanceCommand a_command = solve(
			a, parameters(), std::vector<double>(1, 2.0), a_diagnostics);
		const core::AvoidanceCommand b_command = solve(
			b, parameters(), std::vector<double>(1, 2.0), b_diagnostics);
		ok = check(a_diagnostics.half_planes.size() == 1U &&
			b_diagnostics.half_planes.size() == 1U,
			"non-finite geometry produces deterministic constraints") && ok;
		ok = check(nearlyEqual(
			a_diagnostics.half_planes[0].point_east_mps,
			-b_diagnostics.half_planes[0].point_east_mps),
			"ID swap mirrors abnormal line point") && ok;
		ok = check(nearlyEqual(
			a_diagnostics.half_planes[0].direction_north,
			-b_diagnostics.half_planes[0].direction_north),
			"ID swap mirrors abnormal line direction") && ok;
		ok = check(nearlyEqual(a_command.desired_velocity.east_mps,
			-b_command.desired_velocity.east_mps),
			"ID swap mirrors abnormal recovery velocity") && ok;
	}

	{
		const double nan = std::numeric_limits<double>::quiet_NaN();
		const double infinity = std::numeric_limits<double>::infinity();
		avoidance::AvoidancePlanningContext input = context(
			1, 0.0, 0.0, velocity(1.0, 0.0), velocity(1.0, 0.0));
		input.neighbors.push_back(neighbor(
			1, state(2, 8.0, 0.0, velocity(-1.0, 0.0))));
		detail::OrcaSolveParameters invalid;
		invalid.epsilon = nan;
		invalid.time_horizon_s = infinity;
		invalid.collision_time_step_s = -1.0;
		invalid.max_speed_mps = nan;
		detail::OrcaSolveDiagnostics diagnostics;
		const core::AvoidanceCommand command = solve(
			input, invalid, std::vector<double>(1, infinity), diagnostics);
		ok = check(finite(command.desired_velocity),
			"invalid configuration produces finite velocity") && ok;
		ok = check(std::isfinite(diagnostics.sanitized_epsilon) &&
			diagnostics.sanitized_epsilon > 0.0,
			"epsilon sanitized") && ok;
		ok = check(std::isfinite(diagnostics.sanitized_time_horizon_s) &&
			diagnostics.sanitized_time_horizon_s > 0.0,
			"time horizon sanitized") && ok;
		ok = check(std::isfinite(
			diagnostics.sanitized_collision_time_step_s) &&
			diagnostics.sanitized_collision_time_step_s > 0.0,
			"collision timestep sanitized") && ok;
		ok = check(std::isfinite(diagnostics.sanitized_max_speed_mps) &&
			diagnostics.sanitized_max_speed_mps >= 0.0,
			"max speed sanitized") && ok;
		ok = check(diagnostics.sanitized_combined_radii_m.size() == 1U &&
			nearlyEqual(diagnostics.sanitized_combined_radii_m[0], 3.0),
			"combined radius sanitized") && ok;

		avoidance::OrcaConfig public_config;
		public_config.safety_radius_m = nan;
		public_config.time_horizon_s = infinity;
		public_config.collision_time_step_s = 0.0;
		public_config.max_speed_mps = nan;
		public_config.epsilon = nan;
		avoidance::OrcaPlanner public_planner(public_config);
		const core::AvoidanceCommand public_command = public_planner.plan(input);
		ok = check(finite(public_command.desired_velocity),
			"standard OrcaPlanner sanitizes public configuration") && ok;
	}

	{
		avoidance::DelayAwareOrcaConfig config;
		avoidance::DelayAwareOrcaPlanner planner(config);
		avoidance::CommunicationQuality normal;
		const double nan = std::numeric_limits<double>::quiet_NaN();
		const double normal_radius = planner.effectiveSafetyRadius(0.0, normal);
		const double unknown_radius = planner.effectiveSafetyRadius(nan, normal);
		ok = check(nearlyEqual(
			unknown_radius - normal_radius,
			config.max_velocity_margin_m),
			"NaN relative speed uses maximum velocity margin") && ok;
	}

	if (!ok)
	{
		return 1;
	}

	std::cout << "All ORCA mathematical invariant tests passed." << std::endl;
	return 0;
}
