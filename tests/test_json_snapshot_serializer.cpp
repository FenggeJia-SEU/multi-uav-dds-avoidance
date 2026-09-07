#include <cassert>
#include <iostream>

#include "multi_uav/frontend/JsonSnapshotSerializer.hpp"


int main()
{
	using namespace multi_uav;


	frontend::FrontendSnapshot snapshot;

	snapshot.timestamp_ms = 1000;

	snapshot.system_status.communication_health = true;

	snapshot.system_status.dropped_state_count = 2;

	snapshot.system_status.compute_time_ms = 3.5;


	auto json =
		frontend::JsonSnapshotSerializer::serialize(
			snapshot);


	assert(
		json.find("\"timestamp_ms\":1000")
		!= std::string::npos);

	assert(
		json.find("\"schema_version\":\"1.0\"")
		!= std::string::npos);


	assert(
		json.find("\"system_status\"")
		!= std::string::npos);

	assert(
		json.find("\"uavs\":[]")
		!= std::string::npos);


	std::cout
		<< "test_json_snapshot_serializer passed"
		<< std::endl;


	return 0;
}