#include "multi_uav/avoidance/DelayAwareOrcaPlanner.hpp"
#include "multi_uav/avoidance/OrcaPlanner.hpp"
#include "multi_uav/simulation/ScenarioFactory.hpp"
#include "multi_uav/simulation/SimulationUavAdapter.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
	namespace avoidance = multi_uav::avoidance;
	namespace core = multi_uav::core;
	namespace simulation = multi_uav::simulation;

	const core::TimestampMs kStepPeriodMs = 100;
	const double kStepSeconds = 0.1;
	const double kMaximumSimulationSeconds = 30.0;
	const double kSafetyRadiusM = 3.0;
	const double kSimulatorMaxSpeedMps = 8.0;
	const double kArrivalToleranceM = 1.0e-6;
	const double kComparisonTolerance = 1.0e-8;
	const std::size_t kRecoveryWindowSteps = 20;

	void require(bool condition, const char* message)
	{
		if (!condition)
		{
			throw std::runtime_error(message);
		}
	}

	double distance(
		const core::Position3D& first,
		const core::Position3D& second)
	{
		const double east = first.east_m - second.east_m;
		const double north = first.north_m - second.north_m;
		const double up = first.up_m - second.up_m;
		return std::sqrt(east * east + north * north + up * up);
	}

	double velocityDifference(
		const core::Velocity3D& first,
		const core::Velocity3D& second)
	{
		const double east = first.east_mps - second.east_mps;
		const double north = first.north_mps - second.north_mps;
		const double up = first.up_mps - second.up_mps;
		return std::sqrt(east * east + north * north + up * up);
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

	bool finiteState(const core::UavState& state)
	{
		return std::isfinite(state.position.east_m) &&
			std::isfinite(state.position.north_m) &&
			std::isfinite(state.position.up_m) && finiteVelocity(state.velocity);
	}

	core::Velocity3D preferredVelocityToGoal(
		const core::Position3D& position,
		const core::Position3D& goal,
		double cruise_speed_mps)
	{
		core::Velocity3D result;
		const double remaining = distance(position, goal);
		if (remaining <= kArrivalToleranceM)
		{
			return result;
		}

		const double speed = std::min(
			cruise_speed_mps, remaining / kStepSeconds);
		result.east_mps = (goal.east_m - position.east_m) * speed / remaining;
		result.north_mps = (goal.north_m - position.north_m) * speed / remaining;
		result.up_mps = (goal.up_m - position.up_m) * speed / remaining;
		return result;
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
		const std::vector<core::UavState>& snapshot,
		std::size_t self_index,
		const core::Velocity3D& preferred_velocity,
		core::TimestampMs now_ms,
		bool delay_aware)
	{
		avoidance::AvoidancePlanningContext result;
		result.self_state = snapshot[self_index];
		result.preferred_velocity = preferred_velocity;
		result.now_ms = now_ms;
		for (std::size_t peer_index = 0; peer_index < snapshot.size(); ++peer_index)
		{
			if (peer_index == self_index)
			{
				continue;
			}
			avoidance::NeighborAvoidanceInput neighbor;
			neighbor.state = snapshot[peer_index];
			neighbor.conflict.self_id = snapshot[self_index].uav_id;
			neighbor.conflict.peer_id = snapshot[peer_index].uav_id;
			// Detection is outside this test. The planner decides when a candidate
			// pair requires a velocity correction.
			neighbor.conflict.conflict = true;
			neighbor.communication = communicationQuality(delay_aware);
			result.neighbors.push_back(neighbor);
		}
		return result;
	}

	std::string joinPath(const std::string& directory, const std::string& file)
	{
		if (directory.empty())
		{
			return file;
		}
		const char last = directory[directory.size() - 1];
		return last == '/' || last == '\\' ? directory + file :
			directory + "/" + file;
	}

	struct RuntimeUav
	{
		explicit RuntimeUav(const simulation::RecoveryScenarioUav& scenario_uav)
			: definition(scenario_uav),
			  simulator(
				scenario_uav.initial_state,
				simulation::KinematicSimulatorConfig(
					kStepPeriodMs, kSimulatorMaxSpeedMps)),
			  adapter(simulator)
		{
		}

		simulation::RecoveryScenarioUav definition;
		simulation::KinematicSimulator simulator;
		simulation::SimulationUavAdapter adapter;
		bool arrived = false;
	};

	struct RecoveryMetrics
	{
		std::string planner;
		double minimum_separation_m = std::numeric_limits<double>::infinity();
		double recovery_time_s = -1.0;
		double completion_time_s = -1.0;
		std::size_t active_uav_steps = 0;
		std::size_t arrival_count = 0;
		bool recovered = false;
		bool valid = true;
		bool io_ok = true;
		std::string failure_reason;
		std::vector<std::vector<core::UavState> > trajectory;
	};

	std::vector<core::UavState> snapshot(
		const std::vector<std::unique_ptr<RuntimeUav> >& uavs)
	{
		std::vector<core::UavState> result;
		for (const std::unique_ptr<RuntimeUav>& uav : uavs)
		{
			result.push_back(uav->simulator.state());
		}
		return result;
	}

	double minimumSeparation(const std::vector<core::UavState>& states)
	{
		double result = std::numeric_limits<double>::infinity();
		for (std::size_t first = 0; first < states.size(); ++first)
		{
			for (std::size_t second = first + 1; second < states.size(); ++second)
			{
				result = std::min(result, distance(
					states[first].position, states[second].position));
			}
		}
		return result;
	}

	RecoveryMetrics runRecovery(
		avoidance::IAvoidancePlanner& planner,
		const std::string& planner_label,
		bool delay_aware,
		const std::string& output_directory,
		bool write_log)
	{
		const simulation::RecoveryScenario scenario =
			simulation::ScenarioFactory::createPostAvoidanceRecovery({1, 2});
		std::vector<std::unique_ptr<RuntimeUav> > uavs;
		for (const simulation::RecoveryScenarioUav& item : scenario.uavs)
		{
			uavs.push_back(std::unique_ptr<RuntimeUav>(new RuntimeUav(item)));
		}

		RecoveryMetrics metrics;
		metrics.planner = planner_label;
		std::ofstream log;
		if (write_log)
		{
			log.open(joinPath(
				output_directory,
				"recovery_head_on_" + planner_label + ".csv").c_str());
			if (!log)
			{
				metrics.io_ok = false;
				return metrics;
			}
			log << "time_s,uav_id,east_m,north_m,up_m,east_mps,north_mps,"
				"up_mps,preferred_east_mps,preferred_north_mps,"
				"preferred_up_mps,active,distance_to_goal_m,arrived\n";
			log << std::fixed << std::setprecision(9);
		}

		metrics.minimum_separation_m = minimumSeparation(snapshot(uavs));
		const std::size_t maximum_steps = static_cast<std::size_t>(
			std::ceil(kMaximumSimulationSeconds / kStepSeconds));
		bool avoidance_observed = false;
		std::size_t recovery_streak = 0;

		for (std::size_t step = 0;
			step < maximum_steps && metrics.arrival_count < uavs.size(); ++step)
		{
			const std::vector<core::UavState> states = snapshot(uavs);
			const core::TimestampMs now_ms = states[0].timestamp_ms;
			std::vector<core::Velocity3D> preferred;
			std::vector<core::AvoidanceCommand> commands(uavs.size());
			for (std::size_t index = 0; index < uavs.size(); ++index)
			{
				preferred.push_back(preferredVelocityToGoal(
					states[index].position,
					uavs[index]->definition.goal_position,
					speed(uavs[index]->definition.preferred_velocity)));
				if (uavs[index]->arrived)
				{
					commands[index].uav_id = states[index].uav_id;
					commands[index].timestamp_ms = now_ms;
					commands[index].active = false;
					commands[index].desired_velocity = core::Velocity3D();
				}
				else
				{
					commands[index] = planner.plan(planningContext(
						states, index, preferred[index], now_ms, delay_aware));
				}
				if (commands[index].active)
				{
					avoidance_observed = true;
					++metrics.active_uav_steps;
				}
				if (commands[index].uav_id != states[index].uav_id)
				{
					metrics.valid = false;
					metrics.failure_reason = "planner returned a mismatched UAV ID";
					break;
				}
				if (commands[index].timestamp_ms != now_ms)
				{
					metrics.valid = false;
					metrics.failure_reason = "planner returned a mismatched timestamp";
					break;
				}
				if (!finiteVelocity(commands[index].desired_velocity))
				{
					metrics.valid = false;
					metrics.failure_reason = "planner returned a non-finite velocity";
					break;
				}
				if (!uavs[index]->adapter.applyCommand(commands[index], now_ms))
				{
					metrics.valid = false;
					metrics.failure_reason = "adapter rejected a current valid command";
					break;
				}
			}
			if (!metrics.valid)
			{
				break;
			}

			bool recovery_step = avoidance_observed;
			for (std::size_t index = 0; index < uavs.size(); ++index)
			{
				if (commands[index].active || velocityDifference(
					commands[index].desired_velocity,
					preferred[index]) > kComparisonTolerance)
				{
					recovery_step = false;
				}
				// active is semantic metadata, not an execution gate. Every command
				// follows the same adapter step path.
				if (!uavs[index]->adapter.step())
				{
					metrics.valid = false;
					metrics.failure_reason = "adapter failed to advance simulation";
					break;
				}
			}
			if (!metrics.valid)
			{
				break;
			}

			const std::vector<core::UavState> next_states = snapshot(uavs);
			metrics.trajectory.push_back(next_states);
			metrics.minimum_separation_m = std::min(
				metrics.minimum_separation_m, minimumSeparation(next_states));
			for (std::size_t index = 0; index < uavs.size(); ++index)
			{
				if (!finiteState(next_states[index]))
				{
					metrics.valid = false;
					metrics.failure_reason = "simulator produced a non-finite state";
					break;
				}
				const double remaining = distance(
					next_states[index].position,
					uavs[index]->definition.goal_position);
				if (!uavs[index]->arrived && remaining <= kArrivalToleranceM)
				{
					uavs[index]->arrived = true;
					++metrics.arrival_count;
				}
				if (write_log)
				{
					log << static_cast<double>(next_states[index].timestamp_ms) / 1000.0
						<< ',' << next_states[index].uav_id << ','
						<< next_states[index].position.east_m << ','
						<< next_states[index].position.north_m << ','
						<< next_states[index].position.up_m << ','
						<< next_states[index].velocity.east_mps << ','
						<< next_states[index].velocity.north_mps << ','
						<< next_states[index].velocity.up_mps << ','
						<< preferred[index].east_mps << ','
						<< preferred[index].north_mps << ','
						<< preferred[index].up_mps << ','
						<< (commands[index].active ? 1 : 0) << ','
						<< remaining << ',' << (uavs[index]->arrived ? 1 : 0)
						<< '\n';
				}
			}
			if (!metrics.valid)
			{
				break;
			}

			recovery_streak = recovery_step ? recovery_streak + 1 : 0;
			if (!metrics.recovered && recovery_streak >= kRecoveryWindowSteps)
			{
				metrics.recovered = true;
				metrics.recovery_time_s =
					static_cast<double>(next_states[0].timestamp_ms) / 1000.0;
			}
			if (metrics.arrival_count == uavs.size())
			{
				metrics.completion_time_s =
					static_cast<double>(next_states[0].timestamp_ms) / 1000.0;
			}
		}
		return metrics;
	}

	bool near(double first, double second)
	{
		return std::abs(first - second) <= kComparisonTolerance;
	}

	bool sameState(const core::UavState& first, const core::UavState& second)
	{
		return first.uav_id == second.uav_id &&
			first.timestamp_ms == second.timestamp_ms &&
			near(first.position.east_m, second.position.east_m) &&
			near(first.position.north_m, second.position.north_m) &&
			near(first.position.up_m, second.position.up_m) &&
			near(first.velocity.east_mps, second.velocity.east_mps) &&
			near(first.velocity.north_mps, second.velocity.north_mps) &&
			near(first.velocity.up_mps, second.velocity.up_mps);
	}

	bool deterministic(const RecoveryMetrics& first, const RecoveryMetrics& second)
	{
		if (first.planner != second.planner ||
			!near(first.minimum_separation_m, second.minimum_separation_m) ||
			!near(first.recovery_time_s, second.recovery_time_s) ||
			!near(first.completion_time_s, second.completion_time_s) ||
			first.active_uav_steps != second.active_uav_steps ||
			first.arrival_count != second.arrival_count ||
			first.recovered != second.recovered ||
			first.valid != second.valid ||
			first.io_ok != second.io_ok ||
			first.failure_reason != second.failure_reason ||
			first.trajectory.size() != second.trajectory.size())
		{
			return false;
		}
		for (std::size_t step = 0; step < first.trajectory.size(); ++step)
		{
			if (first.trajectory[step].size() != second.trajectory[step].size())
			{
				return false;
			}
			for (std::size_t index = 0;
				index < first.trajectory[step].size(); ++index)
			{
				if (!sameState(
					first.trajectory[step][index],
					second.trajectory[step][index]))
				{
					return false;
				}
			}
		}
		return true;
	}

	void printMetrics(const RecoveryMetrics& metrics)
	{
		std::cout << std::fixed << std::setprecision(6)
			<< "scenario=post_avoidance_recovery"
			<< " planner=" << metrics.planner
			<< " minimum_separation_m=" << metrics.minimum_separation_m
			<< " recovery_time_s=" << metrics.recovery_time_s
			<< " completion_time_s=" << metrics.completion_time_s
			<< " arrival_rate=" << metrics.arrival_count << "/2"
			<< " active_uav_steps=" << metrics.active_uav_steps
			<< " recovered=" << (metrics.recovered ? "yes" : "no")
			<< " valid=" << (metrics.valid ? "yes" : "no");
		if (!metrics.failure_reason.empty())
		{
			std::cout << " failure=\"" << metrics.failure_reason << '"';
		}
		std::cout << std::endl;
	}

	void verify(const RecoveryMetrics& metrics)
	{
		require(metrics.io_ok, "trajectory CSV must be writable");
		if (!metrics.valid)
		{
			throw std::runtime_error(
				"commands and simulated states must remain valid: " +
				metrics.failure_reason);
		}
		require(metrics.active_uav_steps > 0, "avoidance must activate");
		require(metrics.minimum_separation_m + kComparisonTolerance >=
			kSafetyRadiusM, "minimum separation must remain safe");
		require(metrics.recovered, "preferred mission direction must recover");
		require(metrics.recovery_time_s >= 0.0,
			"recovery time must be recorded");
		require(metrics.arrival_count == 2, "arrival rate must be 100 percent");
		require(metrics.completion_time_s >= 0.0 &&
			metrics.completion_time_s <= kMaximumSimulationSeconds,
			"mission must complete within the time budget");
		require(metrics.recovery_time_s < metrics.completion_time_s,
			"recovery must precede mission completion");
	}

	avoidance::OrcaConfig orcaConfig()
	{
		avoidance::OrcaConfig config;
		config.safety_radius_m = kSafetyRadiusM;
		config.time_horizon_s = 8.0;
		config.collision_time_step_s = kStepSeconds;
		config.max_speed_mps = kSimulatorMaxSpeedMps;
		config.minimum_progress_ratio = 0.6;
		config.symmetry_break_lateral_speed_mps = 2.0;
		return config;
	}

	avoidance::DelayAwareOrcaConfig delayAwareConfig()
	{
		avoidance::DelayAwareOrcaConfig config;
		config.base_safety_radius_m = kSafetyRadiusM;
		config.time_horizon_s = 8.0;
		config.collision_time_step_s = kStepSeconds;
		config.max_speed_mps = kSimulatorMaxSpeedMps;
		config.minimum_progress_ratio = 0.6;
		config.symmetry_break_lateral_speed_mps = 2.0;
		return config;
	}
} // namespace

int main(int argc, char* argv[])
{
	try
	{
		const std::string output_directory = argc > 1 ? argv[1] : ".";
		avoidance::OrcaPlanner orca_first(orcaConfig());
		avoidance::OrcaPlanner orca_second(orcaConfig());
		const RecoveryMetrics orca = runRecovery(
			orca_first, "orca", false, output_directory, true);
		const RecoveryMetrics orca_repeat = runRecovery(
			orca_second, "orca", false, output_directory, false);
		printMetrics(orca);
		verify(orca);
		require(deterministic(orca, orca_repeat),
			"ORCA recovery trajectory must be deterministic");

		avoidance::DelayAwareOrcaPlanner delay_first(delayAwareConfig());
		avoidance::DelayAwareOrcaPlanner delay_second(delayAwareConfig());
		const RecoveryMetrics delay = runRecovery(
			delay_first, "delay_aware_orca", true, output_directory, true);
		const RecoveryMetrics delay_repeat = runRecovery(
			delay_second, "delay_aware_orca", true, output_directory, false);
		printMetrics(delay);
		verify(delay);
		require(deterministic(delay, delay_repeat),
			"Delay-aware ORCA recovery trajectory must be deterministic");
	}
	catch (const std::exception& error)
	{
		std::cerr << "[FAIL] recovery closed loop: " << error.what() << std::endl;
		return EXIT_FAILURE;
	}

	std::cout << "[PASS] recovery closed loop: ORCA and Delay-aware ORCA"
		<< std::endl;
	return EXIT_SUCCESS;
}
