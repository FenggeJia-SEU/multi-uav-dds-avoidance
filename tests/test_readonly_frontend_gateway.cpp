#include <cassert>
#include <iostream>
#include <vector>

#include "multi_uav/frontend/ReadonlyFrontendGateway.hpp"

#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"
#include "multi_uav/monitoring/system_monitor_node.hpp"


int main()
{
	using namespace multi_uav;


	monitoring::SystemStatusDataCollector collector;

	monitoring::SystemMonitorNode monitor;


	core::UavState state;

	state.uav_id = 1;
	state.timestamp_ms = 1000;

	state.position.east_m = 10.0;
	state.position.north_m = 20.0;
	state.position.up_m = 30.0;

	state.velocity.east_mps = 1.0;
	state.velocity.north_mps = 2.0;
	state.velocity.up_mps = 3.0;


	auto result = collector.recordState(state);

	assert(
		result ==
		monitoring::StateObservationResult::Accepted
	);


	std::vector<core::UavState> states;

	states.push_back(state);

	core::CollisionAlert alert;
	alert.self_id = 1;
	alert.peer_id = 2;
	alert.sequence_number = 1;
	alert.alert_timestamp_ms = 1500;
	alert.active = true;
	alert.risk_level = core::CollisionRiskLevel::WARNING;
	alert.tcpa_s = 4.0;
	alert.dcpa_3d_m = 6.0;

	monitor.processAlert(alert);


	core::AvoidanceCommand command;
	command.uav_id = 1;
	command.timestamp_ms = 1900;
	command.active = true;
	command.desired_velocity.east_mps = 2.0;
	command.desired_velocity.north_mps = 0.0;
	command.desired_velocity.up_mps = 0.0;

	monitor.processAvoidanceCommand(
		command,
		"ORCA",
		0,
		1.5);

	auto statuses =
		monitor.processStates(
			states,
			2000);


	assert(statuses.size() == 1);


	frontend::ReadonlyFrontendGateway gateway(
		collector,
		monitor);


	auto snapshot =
		gateway.snapshot(2000);


	assert(snapshot.uavs.size() == 1);


	assert(snapshot.uavs.front().state.uav_id == 1);


	assert(snapshot.uavs.front().avoidance_active);
	assert(snapshot.uavs.front().planner == "ORCA");


	assert(snapshot.alerts.size() == 1);
	assert(snapshot.alerts.front().self_id == 1);
	assert(snapshot.alerts.front().peer_id == 2);
	assert(snapshot.alerts.front().active);
	assert(
		snapshot.alerts.front().risk_level ==
		core::CollisionRiskLevel::WARNING);


	assert(
		snapshot.system_status.communication_health
		== false);


	assert(
		snapshot.system_status.dropped_state_count
		== 0);


	std::cout
		<< "test_readonly_frontend_gateway passed"
		<< std::endl;


	return 0;
}