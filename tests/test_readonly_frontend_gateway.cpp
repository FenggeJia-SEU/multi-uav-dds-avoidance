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