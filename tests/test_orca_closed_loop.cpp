#include "multi_uav/avoidance/DelayAwareOrcaPlanner.hpp"
#include "multi_uav/avoidance/OrcaPlanner.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace
{
	namespace avoidance = multi_uav::avoidance;
	namespace core = multi_uav::core;

	const double kDtS = 0.1;
	const double kSimulationTimeS = 30.0;
	const double kSafetyRadiusM = 3.0;
	const double kVelocityToleranceMps = 1.0e-6;
	const std::size_t kRecoverySteps = 20;

	struct SimUav
	{
		core::UavState state;
		core::Velocity3D preferred_velocity;
	};

	struct Scenario
	{
		std::string name;
		std::vector<SimUav> uavs;
	};

	struct StepSample
	{
		std::vector<core::Velocity3D> velocities;
		std::vector<bool> active;
	};

	struct ScenarioMetrics
	{
		std::string scenario;
		std::string planner;
		double minimum_separation_m =
			std::numeric_limits<double>::infinity();
		double initial_separation_m = 0.0;
		double final_separation_m = 0.0;
		double total_time_s = 0.0;
		double completion_time_s = -1.0;
		bool collision = false;
		bool passed = false;
		bool recovered = false;
		bool deadlocked = false;
		bool io_ok = true;
		std::size_t active_uav_steps = 0;
		std::size_t material_velocity_changes = 0;
		double maximum_lateral_deviation_mps = 0.0;
		std::vector<core::Position3D> final_positions;
	};

	core::Velocity3D velocity(double east, double north, double up = 0.0)
	{
		core::Velocity3D result;
		result.east_mps = east;
		result.north_mps = north;
		result.up_mps = up;
		return result;
	}

	SimUav uav(
		core::UavId id,
		double east,
		double north,
		const core::Velocity3D& preferred)
	{
		SimUav result;
		result.state.uav_id = id;
		result.state.position.east_m = east;
		result.state.position.north_m = north;
		result.state.velocity = preferred;
		result.preferred_velocity = preferred;
		return result;
	}

	Scenario headOnScenario()
	{
		Scenario result;
		result.name = "head_on";
		result.uavs.push_back(uav(1, -50.0, 0.0, velocity(5.0, 0.0)));
		result.uavs.push_back(uav(2, 50.0, 0.0, velocity(-5.0, 0.0)));
		return result;
	}

	Scenario crossingScenario()
	{
		Scenario result;
		result.name = "cross";
		result.uavs.push_back(uav(1, -50.0, -50.0, velocity(5.0, 5.0)));
		result.uavs.push_back(uav(2, 50.0, -50.0, velocity(-5.0, 5.0)));
		return result;
	}

	Scenario threeUavScenario()
	{
		Scenario result;
		result.name = "three_uav";
		result.uavs.push_back(uav(1, -50.0, 0.0, velocity(5.0, 0.0)));
		result.uavs.push_back(uav(
			2, 25.0, -43.3012701892, velocity(-2.5, 4.33012701892)));
		result.uavs.push_back(uav(
			3, 25.0, 43.3012701892, velocity(-2.5, -4.33012701892)));
		return result;
	}

	double squaredSpeed(const core::Velocity3D& value)
	{
		return value.east_mps * value.east_mps +
			value.north_mps * value.north_mps +
			value.up_mps * value.up_mps;
	}

	double velocityDifference(
		const core::Velocity3D& lhs,
		const core::Velocity3D& rhs)
	{
		return std::sqrt(
			(lhs.east_mps - rhs.east_mps) *
				(lhs.east_mps - rhs.east_mps) +
			(lhs.north_mps - rhs.north_mps) *
				(lhs.north_mps - rhs.north_mps) +
			(lhs.up_mps - rhs.up_mps) *
				(lhs.up_mps - rhs.up_mps));
	}

	double horizontalDistance(
		const core::Position3D& lhs,
		const core::Position3D& rhs)
	{
		const double east = lhs.east_m - rhs.east_m;
		const double north = lhs.north_m - rhs.north_m;
		return std::sqrt(east * east + north * north);
	}

	double minimumPairDistance(const std::vector<SimUav>& uavs)
	{
		double result = std::numeric_limits<double>::infinity();
		for (std::size_t first = 0; first < uavs.size(); ++first)
		{
			for (std::size_t second = first + 1; second < uavs.size(); ++second)
			{
				result = std::min(result, horizontalDistance(
					uavs[first].state.position,
					uavs[second].state.position));
			}
		}
		return result;
	}

	double lateralDeviation(
		const core::Velocity3D& actual,
		const core::Velocity3D& preferred)
	{
		const double preferred_speed = std::sqrt(
			preferred.east_mps * preferred.east_mps +
			preferred.north_mps * preferred.north_mps);
		if (preferred_speed <= kVelocityToleranceMps)
		{
			return std::sqrt(
				actual.east_mps * actual.east_mps +
				actual.north_mps * actual.north_mps);
		}
		return std::fabs(
			preferred.east_mps * actual.north_mps -
			preferred.north_mps * actual.east_mps) / preferred_speed;
	}

	std::string joinPath(const std::string& directory, const std::string& file)
	{
		if (directory.empty())
		{
			return file;
		}
		const char last = directory[directory.size() - 1];
		if (last == '/' || last == '\\')
		{
			return directory + file;
		}
		return directory + "/" + file;
	}

	avoidance::CommunicationQuality communicationQuality(bool delay_aware)
	{
		avoidance::CommunicationQuality result;
		if (delay_aware)
		{
			result.available = true;
			result.state_age_s = 0.5;
			result.packet_loss_ratio = 0.1;
			result.stale = false;
		}
		return result;
	}

	avoidance::AvoidancePlanningContext planningContext(
		const std::vector<SimUav>& snapshot,
		std::size_t self_index,
		core::TimestampMs now_ms,
		bool delay_aware)
	{
		avoidance::AvoidancePlanningContext result;
		result.self_state = snapshot[self_index].state;
		result.preferred_velocity = snapshot[self_index].preferred_velocity;
		result.now_ms = now_ms;
		for (std::size_t peer_index = 0;
			peer_index < snapshot.size(); ++peer_index)
		{
			if (peer_index == self_index)
			{
				continue;
			}
			avoidance::NeighborAvoidanceInput neighbor;
			neighbor.state = snapshot[peer_index].state;
			neighbor.conflict.self_id = snapshot[self_index].state.uav_id;
			neighbor.conflict.peer_id = snapshot[peer_index].state.uav_id;
			// Conflict detection is outside this harness. All pairs are supplied as
			// eligible so this test observes only the existing planner geometry.
			neighbor.conflict.conflict = true;
			neighbor.communication = communicationQuality(delay_aware);
			result.neighbors.push_back(neighbor);
		}
		return result;
	}

	bool recoveredWindowEndingAt(
		const std::vector<StepSample>& samples,
		const std::vector<SimUav>& final_uavs,
		std::size_t end_step)
	{
		if (end_step >= samples.size() || end_step + 1 < kRecoverySteps)
		{
			return false;
		}
		const std::size_t first_step = end_step + 1 - kRecoverySteps;
		for (std::size_t step = first_step; step <= end_step; ++step)
		{
			for (std::size_t index = 0; index < final_uavs.size(); ++index)
			{
				if (samples[step].active[index] ||
					velocityDifference(
						samples[step].velocities[index],
						final_uavs[index].preferred_velocity) >
						kVelocityToleranceMps)
				{
					return false;
				}
			}
		}
		return true;
	}

	bool recoveredPreferredVelocity(
		const std::vector<StepSample>& samples,
		const std::vector<SimUav>& final_uavs)
	{
		return !samples.empty() && recoveredWindowEndingAt(
			samples,
			final_uavs,
			samples.size() - 1);
	}

	ScenarioMetrics runScenario(
		const Scenario& initial,
		avoidance::IAvoidancePlanner& planner,
		const std::string& planner_label,
		bool delay_aware,
		const std::string& output_directory)
	{
		ScenarioMetrics metrics;
		metrics.scenario = initial.name;
		metrics.planner = planner_label;
		std::vector<SimUav> uavs = initial.uavs;
		std::vector<double> separation_history;
		std::vector<StepSample> samples;
		std::vector<core::Velocity3D> previous_velocities;
		for (const SimUav& item : uavs)
		{
			previous_velocities.push_back(item.state.velocity);
		}

		const std::string log_path = joinPath(
			output_directory,
			"scenario_" + initial.name + "_" + planner_label + ".csv");
		std::ofstream log(log_path.c_str());
		if (!log)
		{
			std::cerr << "Unable to open trajectory log: " << log_path << std::endl;
			metrics.io_ok = false;
			return metrics;
		}
		log << "time_s,uav_id,east_m,north_m,up_m,east_mps,north_mps,"
			"up_mps,active\n";
		log << std::fixed << std::setprecision(9);

		metrics.initial_separation_m = minimumPairDistance(uavs);
		metrics.minimum_separation_m = metrics.initial_separation_m;
		separation_history.push_back(metrics.initial_separation_m);
		const std::size_t step_count = static_cast<std::size_t>(
			std::ceil(kSimulationTimeS / kDtS));

		for (std::size_t step = 0; step < step_count; ++step)
		{
			const double time_s = static_cast<double>(step) * kDtS;
			const core::TimestampMs now_ms = static_cast<core::TimestampMs>(
				std::llround(time_s * 1000.0));
			const std::vector<SimUav> snapshot = uavs;
			StepSample sample;
			sample.velocities.resize(uavs.size());
			sample.active.resize(uavs.size(), false);

			for (std::size_t index = 0; index < uavs.size(); ++index)
			{
				const avoidance::AvoidancePlanningContext context = planningContext(
					snapshot, index, now_ms, delay_aware);
				const core::AvoidanceCommand command = planner.plan(context);
				const core::Velocity3D applied = command.active ?
					command.desired_velocity : uavs[index].preferred_velocity;
				uavs[index].state.velocity = applied;
				uavs[index].state.timestamp_ms = now_ms;
				sample.velocities[index] = applied;
				sample.active[index] = command.active;
				if (command.active)
				{
					++metrics.active_uav_steps;
				}
				if (velocityDifference(applied, previous_velocities[index]) > 0.01)
				{
					++metrics.material_velocity_changes;
				}
				previous_velocities[index] = applied;
				metrics.maximum_lateral_deviation_mps = std::max(
					metrics.maximum_lateral_deviation_mps,
					lateralDeviation(applied, uavs[index].preferred_velocity));

				log << time_s << ',' << uavs[index].state.uav_id << ','
					<< uavs[index].state.position.east_m << ','
					<< uavs[index].state.position.north_m << ','
					<< uavs[index].state.position.up_m << ','
					<< applied.east_mps << ',' << applied.north_mps << ','
					<< applied.up_mps << ',' << (command.active ? 1 : 0) << '\n';
			}

			for (std::size_t index = 0; index < uavs.size(); ++index)
			{
				uavs[index].state.position.east_m +=
					uavs[index].state.velocity.east_mps * kDtS;
				uavs[index].state.position.north_m +=
					uavs[index].state.velocity.north_mps * kDtS;
				uavs[index].state.position.up_m +=
					uavs[index].state.velocity.up_mps * kDtS;
			}
			samples.push_back(sample);
			const double separation = minimumPairDistance(uavs);
			separation_history.push_back(separation);
			metrics.minimum_separation_m = std::min(
				metrics.minimum_separation_m, separation);
		}

		metrics.total_time_s = static_cast<double>(step_count) * kDtS;
		metrics.final_separation_m = separation_history.back();
		metrics.collision = metrics.minimum_separation_m < kSafetyRadiusM;
		const std::vector<double>::const_iterator minimum_position =
			std::min_element(separation_history.begin(), separation_history.end());
		const std::size_t minimum_index = static_cast<std::size_t>(
			minimum_position - separation_history.begin());
		metrics.passed = minimum_index > 0 &&
			minimum_index + 1 < separation_history.size() &&
			metrics.minimum_separation_m + 1.0 < metrics.initial_separation_m &&
			metrics.final_separation_m > metrics.minimum_separation_m + 1.0 &&
			metrics.final_separation_m > kSafetyRadiusM;
		metrics.recovered = recoveredPreferredVelocity(samples, uavs);
		for (std::size_t separation_index = minimum_index + 1;
			separation_index < separation_history.size(); ++separation_index)
		{
			if (separation_history[separation_index] >
					metrics.minimum_separation_m + 1.0 &&
				separation_history[separation_index] > kSafetyRadiusM &&
				recoveredWindowEndingAt(
					samples,
					uavs,
					separation_index - 1))
			{
				metrics.completion_time_s =
					static_cast<double>(separation_index) * kDtS;
				break;
			}
		}

		double maximum_final_speed = 0.0;
		for (const SimUav& item : uavs)
		{
			metrics.final_positions.push_back(item.state.position);
			maximum_final_speed = std::max(
				maximum_final_speed, std::sqrt(squaredSpeed(item.state.velocity)));
		}
		metrics.deadlocked = !metrics.passed && maximum_final_speed < 0.2;
		return metrics;
	}

	void printMetrics(const ScenarioMetrics& metrics)
	{
		std::cout << std::fixed << std::setprecision(6)
			<< "scenario=" << metrics.scenario
			<< " planner=" << metrics.planner
			<< " minimum_separation_m=" << metrics.minimum_separation_m
			<< " final_separation_m=" << metrics.final_separation_m
			<< " total_time_s=" << metrics.total_time_s
			<< " completion_time_s=" << metrics.completion_time_s
			<< " collision=" << (metrics.collision ? "yes" : "no")
			<< " passed=" << (metrics.passed ? "yes" : "no")
			<< " recovered=" << (metrics.recovered ? "yes" : "no")
			<< " deadlocked=" << (metrics.deadlocked ? "yes" : "no")
			<< " active_uav_steps=" << metrics.active_uav_steps
			<< " velocity_changes=" << metrics.material_velocity_changes
			<< " max_lateral_deviation_mps="
			<< metrics.maximum_lateral_deviation_mps << '\n';
		for (std::size_t index = 0;
			index < metrics.final_positions.size(); ++index)
		{
			std::cout << "  final_uav=" << index + 1
				<< " east_m=" << metrics.final_positions[index].east_m
				<< " north_m=" << metrics.final_positions[index].north_m
				<< " up_m=" << metrics.final_positions[index].up_m << '\n';
		}
	}

	bool behaviorPasses(const ScenarioMetrics& metrics)
	{
		return metrics.io_ok && !metrics.collision && metrics.passed &&
			metrics.recovered && !metrics.deadlocked;
	}
}

int main(int argc, char* argv[])
{
	const std::string output_directory = argc > 1 ? argv[1] : ".";
	avoidance::OrcaConfig orca_config;
	orca_config.safety_radius_m = kSafetyRadiusM;
	orca_config.time_horizon_s = 8.0;
	orca_config.collision_time_step_s = kDtS;
	orca_config.max_speed_mps = 8.0;
	orca_config.minimum_progress_ratio = 0.6;
	orca_config.symmetry_break_lateral_speed_mps = 2.0;
	avoidance::OrcaPlanner orca(orca_config);

	avoidance::DelayAwareOrcaConfig delay_config;
	delay_config.base_safety_radius_m = kSafetyRadiusM;
	delay_config.time_horizon_s = 8.0;
	delay_config.collision_time_step_s = kDtS;
	delay_config.max_speed_mps = 8.0;
	delay_config.minimum_progress_ratio = 0.6;
	delay_config.symmetry_break_lateral_speed_mps = 2.0;
	avoidance::DelayAwareOrcaPlanner delay_aware(delay_config);

	std::vector<Scenario> scenarios;
	scenarios.push_back(headOnScenario());
	scenarios.push_back(crossingScenario());
	scenarios.push_back(threeUavScenario());
	std::vector<ScenarioMetrics> results;
	for (const Scenario& scenario : scenarios)
	{
		results.push_back(runScenario(
			scenario, orca, "orca", false, output_directory));
		results.push_back(runScenario(
			scenario, delay_aware, "delay_aware_orca", true,
			output_directory));
	}

	bool all_passed = true;
	for (const ScenarioMetrics& metrics : results)
	{
		printMetrics(metrics);
		all_passed = behaviorPasses(metrics) && all_passed;
	}
	if (!all_passed)
	{
		std::cerr << "One or more closed-loop behavior checks failed. "
			"See the CSV trajectories for diagnosis." << std::endl;
		return 1;
	}

	std::cout << "All ORCA closed-loop behavior checks passed." << std::endl;
	return 0;
}
