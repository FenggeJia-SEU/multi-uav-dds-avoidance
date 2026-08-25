#include "multi_uav/avoidance/AvoidanceService.hpp"
#include "multi_uav/avoidance/DelayAwareOrcaPlanner.hpp"
#include "multi_uav/avoidance/StopOnConflictPlanner.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"
#include "multi_uav/detection/UavStateCache.hpp"

#include <iostream>
#include <string>
#include <vector>

namespace
{
	namespace avoidance = multi_uav::avoidance;
	namespace core = multi_uav::core;

	bool check(bool condition, const std::string& name)
	{
		if (!condition)
		{
			std::cerr << "FAILED: " << name << std::endl;
			return false;
		}

		return true;
	}

	core::Velocity3D velocity(double east, double north, double up)
	{
		core::Velocity3D result;
		result.east_mps = east;
		result.north_mps = north;
		result.up_mps = up;
		return result;
	}

	bool sameVelocity(
		const core::Velocity3D& lhs,
		const core::Velocity3D& rhs)
	{
		return lhs.east_mps == rhs.east_mps &&
			lhs.north_mps == rhs.north_mps &&
			lhs.up_mps == rhs.up_mps;
	}

	bool sameState(const core::UavState& lhs, const core::UavState& rhs)
	{
		return lhs.uav_id == rhs.uav_id &&
			lhs.timestamp_ms == rhs.timestamp_ms &&
			lhs.position.east_m == rhs.position.east_m &&
			lhs.position.north_m == rhs.position.north_m &&
			lhs.position.up_m == rhs.position.up_m &&
			sameVelocity(lhs.velocity, rhs.velocity);
	}

	core::UavState state(core::UavId id, core::TimestampMs timestamp_ms)
	{
		core::UavState result;
		result.uav_id = id;
		result.timestamp_ms = timestamp_ms;
		result.position.east_m = static_cast<double>(id) * 10.0;
		result.position.north_m = static_cast<double>(id) * -2.0;
		result.position.up_m = 5.0;
		result.velocity = velocity(1.0, 2.0, 3.0);
		return result;
	}

	avoidance::NeighborAvoidanceInput neighbor(
		core::UavId self_id,
		core::UavId peer_id,
		bool conflict,
		double state_age_s,
		double packet_loss_ratio,
		bool stale)
	{
		avoidance::NeighborAvoidanceInput result;
		result.state = state(peer_id, 2000 + peer_id);
		result.conflict.self_id = self_id;
		result.conflict.peer_id = peer_id;
		result.conflict.conflict = conflict;
		result.conflict.tcpa_s = 4.0 + peer_id;
		result.conflict.dcpa_3d_m = 2.0 + peer_id;
		result.conflict.horizontal_separation_m = 1.0 + peer_id;
		result.conflict.vertical_separation_m = 0.5 + peer_id;
		result.communication.available = true;
		result.communication.state_age_s = state_age_s;
		result.communication.packet_loss_ratio = packet_loss_ratio;
		result.communication.stale = stale;
		return result;
	}

	multi_uav::detection::PeerConflictEvaluation evaluation(
		core::UavId self_id,
		core::UavId peer_id,
		core::TimestampMs source_timestamp_ms,
		core::TimestampMs aligned_timestamp_ms,
		bool conflict)
	{
		multi_uav::detection::PeerConflictEvaluation result;
		result.peer_source_timestamp_ms = source_timestamp_ms;
		result.aligned_peer_state = state(peer_id, aligned_timestamp_ms);
		result.conflict_result.self_id = self_id;
		result.conflict_result.peer_id = peer_id;
		result.conflict_result.conflict = conflict;
		result.conflict_result.tcpa_s = 6.0 + peer_id;
		result.conflict_result.dcpa_3d_m = 3.0 + peer_id;
		result.conflict_result.horizontal_separation_m = 2.0 + peer_id;
		result.conflict_result.vertical_separation_m = 1.0 + peer_id;
		return result;
	}

	multi_uav::detection::ConflictDetectionReport report(
		core::UavId self_id,
		core::TimestampMs evaluation_timestamp_ms)
	{
		multi_uav::detection::ConflictDetectionReport result;
		result.evaluation_timestamp_ms = evaluation_timestamp_ms;
		result.self_state_status =
			multi_uav::detection::StateReadStatus::Fresh;
		result.has_aligned_self_state = true;
		result.self_source_timestamp_ms = evaluation_timestamp_ms;
		result.aligned_self_state = state(self_id, evaluation_timestamp_ms);
		return result;
	}

	class RecordingPlanner : public avoidance::IAvoidancePlanner
	{
	public:
		core::AvoidanceCommand plan(
			const avoidance::AvoidancePlanningContext& context) override
		{
			++call_count;
			last_context = context;
			return command_to_return;
		}

		const char* name() const override
		{
			return "Recording";
		}

		int call_count = 0;
		avoidance::AvoidancePlanningContext last_context;
		core::AvoidanceCommand command_to_return;
	};
}

int main()
{
	bool ok = true;

	{
		RecordingPlanner planner;
		planner.command_to_return.uav_id = 77;
		planner.command_to_return.timestamp_ms = 9001;
		planner.command_to_return.active = true;
		planner.command_to_return.desired_velocity = velocity(-1.0, 2.5, 0.25);

		avoidance::AvoidanceService service(planner);
		const core::UavState self_state = state(7, 1234);
		const core::Velocity3D preferred = velocity(4.0, -3.0, 0.5);
		std::vector<avoidance::NeighborAvoidanceInput> neighbors;
		neighbors.push_back(neighbor(7, 8, false, 0.25, 0.1, false));
		neighbors.push_back(neighbor(7, 9, true, 2.5, 0.4, true));

		const core::AvoidanceCommand command = service.plan(
			self_state,
			preferred,
			neighbors,
			5678);

		ok = check(planner.call_count == 1,
			"injected planner called exactly once") && ok;
		ok = check(planner.last_context.self_state.uav_id == 7 &&
			planner.last_context.self_state.timestamp_ms == 1234,
			"self state propagated") && ok;
		ok = check(sameVelocity(planner.last_context.preferred_velocity,
			preferred), "preferred velocity propagated") && ok;
		ok = check(planner.last_context.now_ms == 5678,
			"explicit time propagated") && ok;
		ok = check(planner.last_context.neighbors.size() == 2,
			"multiple neighbors propagated") && ok;
		ok = check(
			planner.last_context.neighbors[0].conflict.peer_id == 8 &&
			planner.last_context.neighbors[1].conflict.peer_id == 9 &&
			planner.last_context.neighbors[1].conflict.conflict,
			"state and conflict bindings propagated") && ok;
		ok = check(
			planner.last_context.neighbors[0].communication.available &&
			planner.last_context.neighbors[0].communication.state_age_s == 0.25 &&
			planner.last_context.neighbors[0].communication.packet_loss_ratio == 0.1 &&
			!planner.last_context.neighbors[0].communication.stale &&
			planner.last_context.neighbors[1].communication.stale,
			"communication quality propagated") && ok;
		ok = check(command.uav_id == 77 &&
			command.timestamp_ms == 9001 &&
			command.active &&
			sameVelocity(command.desired_velocity,
				planner.command_to_return.desired_velocity),
			"planner command returned unchanged") && ok;
	}

	{
		RecordingPlanner planner;
		avoidance::AvoidanceService service(planner);
		const std::vector<avoidance::NeighborAvoidanceInput> neighbors;

		service.plan(state(1, 100), velocity(2.0, 0.0, 0.0), neighbors, 200);

		ok = check(planner.last_context.neighbors.empty(),
			"empty neighbor list propagated") && ok;
	}

	{
		avoidance::StopOnConflictPlanner planner;
		avoidance::AvoidanceService service(planner);
		std::vector<avoidance::NeighborAvoidanceInput> neighbors;
		neighbors.push_back(neighbor(3, 4, true, 0.0, 0.0, false));
		const core::Velocity3D preferred = velocity(3.0, 1.0, -0.5);

		const core::AvoidanceCommand command = service.plan(
			state(3, 300), preferred, neighbors, 400);

		ok = check(command.uav_id == 3 && command.timestamp_ms == 400,
			"real planner receives identity and time") && ok;
		ok = check(command.active,
			"real planner receives conflict") && ok;
		ok = check(sameVelocity(command.desired_velocity,
			velocity(0.0, 0.0, 0.0)),
			"real planner command returned") && ok;
	}

	{
		RecordingPlanner planner;
		avoidance::AvoidanceService service(planner);
		const multi_uav::detection::ConflictDetectionReport input =
			report(11, 8000);
		const core::Velocity3D preferred = velocity(1.5, -0.5, 0.25);

		service.plan(input, preferred);

		ok = check(sameState(planner.last_context.self_state,
			input.aligned_self_state),
			"report aligned self state propagated") && ok;
		ok = check(planner.last_context.now_ms == 8000,
			"report evaluation time propagated") && ok;
		ok = check(planner.last_context.neighbors.empty(),
			"single UAV report has no neighbors") && ok;
	}

	{
		RecordingPlanner planner;
		avoidance::AvoidanceService service(planner);
		multi_uav::detection::ConflictDetectionReport input = report(21, 9000);
		input.peer_evaluations.push_back(
			evaluation(21, 22, 8500, 9000, false));
		input.peer_evaluations.push_back(
			evaluation(21, 23, 6500, 9000, true));

		service.plan(input, velocity(2.0, 1.0, 0.0));

		ok = check(planner.last_context.neighbors.size() == 2,
			"all peer evaluations converted") && ok;
		for (std::size_t index = 0;
			index < input.peer_evaluations.size(); ++index)
		{
			const multi_uav::detection::PeerConflictEvaluation& source =
				input.peer_evaluations[index];
			const avoidance::NeighborAvoidanceInput& converted =
				planner.last_context.neighbors[index];
			ok = check(sameState(converted.state,
				source.aligned_peer_state),
				"aligned peer state remains bound") && ok;
			ok = check(converted.conflict.self_id ==
					source.conflict_result.self_id &&
				converted.conflict.peer_id ==
					source.conflict_result.peer_id &&
				converted.conflict.conflict ==
					source.conflict_result.conflict &&
				converted.conflict.tcpa_s ==
					source.conflict_result.tcpa_s,
				"conflict result remains bound and unchanged") && ok;
		}
		ok = check(
			planner.last_context.neighbors[0].communication.available &&
			planner.last_context.neighbors[0].communication.state_age_s == 0.5 &&
			planner.last_context.neighbors[1].communication.state_age_s == 2.5,
			"state age uses evaluation and source timestamps") && ok;
		ok = check(
			input.peer_evaluations[1].aligned_peer_state.timestamp_ms == 9000 &&
			planner.last_context.neighbors[1].communication.state_age_s != 0.0,
			"aligned timestamp is not used for state age") && ok;
	}

	{
		multi_uav::detection::UavStateCache cache;
		cache.update(state(31, 1800));
		cache.update(state(32, 1500));
		multi_uav::detection::ConflictDetectionService detection_service;
		const multi_uav::detection::ConflictDetectionReport snapshot_report =
			detection_service.detectAll(cache, 31, 2000);
		const core::UavState expected_peer =
			snapshot_report.peer_evaluations.front().aligned_peer_state;

		core::UavState later_peer = state(32, 2100);
		later_peer.position.east_m = 9999.0;
		cache.update(later_peer);

		RecordingPlanner planner;
		avoidance::AvoidanceService service(planner);
		service.plan(snapshot_report, velocity(1.0, 0.0, 0.0));

		ok = check(sameState(planner.last_context.neighbors.front().state,
			expected_peer),
			"later cache update cannot change report handoff") && ok;
		ok = check(
			planner.last_context.neighbors.front().state.position.east_m !=
				later_peer.position.east_m,
			"service does not re-read cache") && ok;
	}

	{
		avoidance::DelayAwareOrcaConfig config;
		config.base_safety_radius_m = 2.0;
		config.time_horizon_s = 5.0;
		config.collision_time_step_s = 0.2;
		config.max_speed_mps = 4.0;
		config.k_velocity_s = 0.0;
		config.k_state_age_mps = 2.0;
		config.max_age_margin_m = 6.0;
		config.minimum_effective_radius_m = 1.0;
		config.maximum_effective_radius_m = 9.0;
		avoidance::DelayAwareOrcaPlanner planner(config);
		avoidance::AvoidanceService service(planner);

		multi_uav::detection::ConflictDetectionReport fresh = report(41, 10000);
		fresh.aligned_self_state.position.east_m = 0.0;
		fresh.aligned_self_state.position.north_m = 0.0;
		fresh.aligned_self_state.velocity = velocity(2.0, 0.0, 0.0);
		fresh.peer_evaluations.push_back(
			evaluation(41, 42, 10000, 10000, true));
		fresh.peer_evaluations[0].aligned_peer_state.position.east_m = 22.0;
		fresh.peer_evaluations[0].aligned_peer_state.position.north_m = 0.0;
		fresh.peer_evaluations[0].aligned_peer_state.velocity =
			velocity(-2.0, 0.0, 0.0);
		multi_uav::detection::ConflictDetectionReport aged = fresh;
		aged.peer_evaluations[0].peer_source_timestamp_ms = 7000;

		const core::Velocity3D preferred = velocity(2.0, 0.0, 0.0);
		const core::AvoidanceCommand fresh_command =
			service.plan(fresh, preferred);
		const core::AvoidanceCommand aged_command =
			service.plan(aged, preferred);

		ok = check(!fresh_command.active && aged_command.active,
			"Delay-aware ORCA receives report-derived state age") && ok;
		ok = check(!sameVelocity(fresh_command.desired_velocity,
			aged_command.desired_velocity),
			"report communication quality changes Delay-aware output") && ok;
	}

	const multi_uav::detection::StateReadStatus invalid_self_statuses[] =
	{
		multi_uav::detection::StateReadStatus::NotFound,
		multi_uav::detection::StateReadStatus::Stale,
		multi_uav::detection::StateReadStatus::FutureTimestamp
	};
	const char* const invalid_self_names[] =
	{
		"NotFound self state",
		"Stale self state",
		"FutureTimestamp self state"
	};

	for (std::size_t index = 0;
		index < sizeof(invalid_self_statuses) /
			sizeof(invalid_self_statuses[0]); ++index)
	{
		RecordingPlanner planner;
		avoidance::AvoidanceService service(planner);
		multi_uav::detection::ConflictDetectionReport input;
		input.evaluation_timestamp_ms = 12000;
		input.self_state_status = invalid_self_statuses[index];
		input.has_aligned_self_state = false;

		core::AvoidanceCommand output;
		output.uav_id = 99;
		output.timestamp_ms = 77;
		output.active = true;
		output.desired_velocity = velocity(1.0, 2.0, 3.0);
		const avoidance::AvoidanceServicePlanStatus status =
			service.tryPlan(input, velocity(4.0, 0.0, 0.0), output);

		ok = check(
			status == avoidance::AvoidanceServicePlanStatus::
				MissingAlignedSelfState,
			std::string(invalid_self_names[index]) +
				" returns failure status") && ok;
		ok = check(planner.call_count == 0,
			std::string(invalid_self_names[index]) +
				" does not invoke planner") && ok;
		ok = check(output.uav_id == 99 && output.timestamp_ms == 77 &&
			output.active && sameVelocity(output.desired_velocity,
				velocity(1.0, 2.0, 3.0)),
			std::string(invalid_self_names[index]) +
				" does not produce or overwrite a command") && ok;
		ok = check(output.uav_id != 0,
			std::string(invalid_self_names[index]) +
				" does not expose uav_id zero") && ok;
	}

	if (!ok)
	{
		return 1;
	}

	std::cout << "All AvoidanceService tests passed." << std::endl;
	return 0;
}
