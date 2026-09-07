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

	snapshot.data_mode =
		frontend::FrontendDataMode::DEMO;


	monitoring::UAVStatus uav;

	uav.state.uav_id = 1;
	uav.state.timestamp_ms = 900;

	uav.state.position.east_m = 10.0;
	uav.state.position.north_m = 20.0;
	uav.state.position.up_m = 5.0;

	uav.state.velocity.east_mps = 1.0;
	uav.state.velocity.north_mps = 0.5;
	uav.state.velocity.up_mps = 0.0;

	uav.target_position.east_m = 11.0;
	uav.target_position.north_m = 20.5;
	uav.target_position.up_m = 5.0;

	uav.planner = "ORCA";
	uav.avoidance_active = true;

	uav.conflict =
		static_cast<uint8_t>(
			core::CollisionRiskLevel::WARNING);

	uav.risk_level =
		static_cast<uint8_t>(
			core::CollisionRiskLevel::WARNING);

	uav.tcpa_s = 4.0;
	uav.dcpa_m = 6.0;
	uav.state_age_ms = 100;

	snapshot.uavs.push_back(uav);


	core::CollisionAlert alert;

	alert.self_id = 1;
	alert.peer_id = 2;
	alert.sequence_number = 7;
	alert.alert_timestamp_ms = 950;
	alert.active = true;
	alert.risk_level =
		core::CollisionRiskLevel::WARNING;
	alert.tcpa_s = 4.0;
	alert.dcpa_3d_m = 6.0;
	alert.horizontal_separation_m = 5.0;
	alert.vertical_separation_m = 1.0;

	snapshot.alerts.push_back(alert);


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
		json.find("\"data_mode\":\"DEMO\"")
		!= std::string::npos);

	assert(
		json.find("\"uav_id\":1")
		!= std::string::npos);

	assert(
		json.find("\"position_enu_m\"")
		!= std::string::npos);

	assert(
		json.find("\"east_m\":10")
		!= std::string::npos);

	assert(
		json.find("\"velocity_enu_mps\"")
		!= std::string::npos);

	assert(
		json.find("\"target_enu_m\"")
		!= std::string::npos);

	assert(
		json.find("\"mission_mode\":\"UNKNOWN\"")
		!= std::string::npos);

	assert(
		json.find("\"planner\":\"ORCA\"")
		!= std::string::npos);

	assert(
		json.find("\"avoidance_active\":true")
		!= std::string::npos);

	assert(
		json.find("\"risk_level\":\"WARNING\"")
		!= std::string::npos);

	assert(
		json.find("\"minimum_separation_m\":null")
		!= std::string::npos);

	assert(
		json.find("\"communication_health\":\"UNKNOWN\"")
		!= std::string::npos);

	assert(
		json.find("\"alerts\":[{")
		!= std::string::npos);

	assert(
		json.find("\"self_uav_id\":1")
		!= std::string::npos);

	assert(
		json.find("\"peer_uav_id\":2")
		!= std::string::npos);

	assert(
		json.find("\"sequence_number\":7")
		!= std::string::npos);

	assert(
		json.find("\"dcpa_3d_m\":6")
		!= std::string::npos);

	assert(
		json.find("\"safety_envelope\":{\"available\":false}")
		!= std::string::npos);

	frontend::FrontendSnapshot unknown_snapshot;

	monitoring::UAVStatus unknown_uav;

	unknown_uav.state.uav_id = 2;

	unknown_uav.avoidance_active = true;

	unknown_uav.target_position.east_m = -999.0;
	unknown_uav.target_position.north_m = -999.0;
	unknown_uav.target_position.up_m = -999.0;

	unknown_uav.tcpa_s = -1.0;
	unknown_uav.dcpa_m = -1.0;
	unknown_uav.min_separation_m = -1.0;

	unknown_snapshot.uavs.push_back(unknown_uav);

	const auto unknown_json =
		frontend::JsonSnapshotSerializer::serialize(
			unknown_snapshot);

	assert(
		unknown_json.find("\"target_enu_m\":null")
		!= std::string::npos);

	assert(
		unknown_json.find("\"tcpa_s\":null")
		!= std::string::npos);

	assert(
		unknown_json.find("\"dcpa_m\":null")
		!= std::string::npos);

	assert(
		unknown_json.find("\"minimum_separation_m\":null")
		!= std::string::npos);

	assert(
		unknown_json.find("\"risk_level\":\"UNKNOWN\"")
		!= std::string::npos);

	frontend::FrontendSnapshot escaped_snapshot;

	monitoring::UAVStatus escaped_uav;
	escaped_uav.state.uav_id = 3;
	escaped_uav.planner = "ORCA\"TEST";

	escaped_snapshot.uavs.push_back(escaped_uav);

	const auto escaped_json =
		frontend::JsonSnapshotSerializer::serialize(
			escaped_snapshot);

	assert(
		escaped_json.find("\"planner\":\"ORCA\\\"TEST\"")
		!= std::string::npos);

	std::cout
		<< "test_json_snapshot_serializer passed"
		<< std::endl;


	return 0;
}