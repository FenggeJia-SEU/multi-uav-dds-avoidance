#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "multi_uav/visualization/VisualizationSnapshot.hpp"

namespace
{

void require(bool condition, const char* message)
{
    if (!condition)
    {
        std::cerr << "[FAIL] " << message << std::endl;
        std::exit(1);
    }
}

bool contains(const std::string& value, const std::string& expected)
{
    return value.find(expected) != std::string::npos;
}

} // namespace

int main()
{
    using namespace multi_uav;

    visualization::VisualizationSnapshotStore store;

    core::UavState state;
    state.uav_id = 3;
    state.timestamp_ms = 1000;
    state.position.east_m = 1.5;
    state.position.north_m = -2.0;
    state.position.up_m = 3.25;
    state.velocity.east_mps = 0.4;
    store.updateStates(std::vector<core::UavState>{state});

    core::AvoidanceCommand command;
    command.uav_id = 3;
    command.timestamp_ms = 1050;
    command.active = true;
    command.desired_velocity.north_mps = 0.8;
    store.updateCommands(std::vector<core::AvoidanceCommand>{command});

    core::CollisionAlert alert;
    alert.self_id = 3;
    alert.peer_id = 4;
    alert.sequence_number = 7;
    alert.alert_timestamp_ms = 1040;
    alert.active = true;
    alert.risk_level = core::CollisionRiskLevel::WARNING;
    alert.tcpa_s = 1.25;
    alert.dcpa_3d_m = 0.75;
    store.updateAlerts(std::vector<core::CollisionAlert>{alert});

    core::SystemStatus system_status;
    system_status.reporter_id = 9000;
    system_status.sequence_number = 2;
    system_status.timestamp_ms = 1100;
    system_status.health_level = core::SystemHealthLevel::DEGRADED;
    system_status.experiment_running = true;
    system_status.communication_healthy = false;
    system_status.active_uav_count = 2;
    store.updateSystemStatuses(
        std::vector<core::SystemStatus>{system_status});

    core::EnvironmentMapFeature map_feature;
    map_feature.source_id = 7001;
    map_feature.map_id = 1;
    map_feature.feature_id = 1;
    map_feature.revision = 2;
    map_feature.feature_count = 1;
    map_feature.type = core::EnvironmentFeatureType::ROAD_SEGMENT;
    map_feature.timestamp_ms = 1100;
    map_feature.center_east_m = 2.0;
    map_feature.center_north_m = -1.0;
    map_feature.length_m = 8.0;
    map_feature.width_m = 2.0;
    map_feature.height_m = 0.02;
    store.updateEnvironmentMapFeatures({map_feature});

    perception::PerceptionObstacle perception_obstacle;
    perception_obstacle.source_id = 3;
    perception_obstacle.detection_index = 0;
    perception_obstacle.frame_id = 9;
    perception_obstacle.capture_timestamp_ms = 1100;
    perception_obstacle.valid_until_ms = 1600;
    perception_obstacle.class_id = 1;
    perception_obstacle.confidence = 0.96;
    perception_obstacle.center_enu_m.east_m = 1.8;
    perception_obstacle.center_enu_m.north_m = -1.2;
    perception_obstacle.radius_m = 0.06;
    store.setPerceptionObstacles({perception_obstacle});

    prediction::TrajectoryWorldModel predictor;
    predictor.ingest(state);
    store.setTrajectoryWorldModel(predictor.predict(1200));

    const std::string fresh = store.toJson(
        1200,
        visualization::VisualizationDataMode::LIVE,
        300);
    require(contains(fresh, "\"schema_version\":\"1.0\""),
        "schema version is missing");
    require(contains(fresh, "\"data_mode\":\"LIVE\""),
        "live data mode is missing");
    require(contains(fresh, "\"uav_id\":3"),
        "UAV state is missing");
    require(contains(fresh, "\"status\":\"ONLINE\""),
        "fresh UAV was not marked online");
    require(contains(fresh, "\"latest_command\":{") &&
            contains(fresh, "\"desired_velocity_enu_mps\":"),
        "avoidance command is missing");
    require(contains(fresh, "\"risk_level\":\"WARNING\""),
        "active alert is missing");
    require(contains(fresh, "\"health_level\":\"DEGRADED\""),
        "system status is missing");
    require(contains(fresh, "\"environment_maps\":[{\"source_id\":7001") &&
            contains(fresh, "\"complete\":true") &&
            contains(fresh, "\"type\":\"ROAD_SEGMENT\""),
        "complete environment map is missing");
    require(contains(fresh, "\"perception_obstacles\":[{\"source_id\":3") &&
            contains(fresh, "\"frame_id\":9") &&
            contains(fresh, "\"radius_m\":0.06"),
        "projected perception obstacle is missing");
    require(contains(fresh, "\"trajectory_world_model\":{\"version\":1") &&
            contains(fresh, "\"model\":\"RECENT_MOTION_TREND_CA_V1\"") &&
            contains(fresh, "\"history_sample_count\":1") &&
            contains(fresh, "\"offset_ms\":7000"),
        "C++ trajectory world model is missing");
    require(contains(fresh,
        "\"safety_envelope\":{\"configured\":false,\"horizontal_m\":null"),
        "unconfigured safety envelope must not invent a distance");

    const std::string stale = store.toJson(
        1301,
        visualization::VisualizationDataMode::LIVE,
        300);
    require(contains(stale, "\"state_age_ms\":301"),
        "state age is incorrect");
    require(contains(stale, "\"status\":\"STALE\""),
        "expired UAV was not marked stale");
    const std::string expired_perception = store.toJson(
        1600,
        visualization::VisualizationDataMode::LIVE,
        300);
    require(contains(expired_perception, "\"perception_obstacles\":[]"),
        "expired perception obstacle remained in a later snapshot");

    core::CollisionAlert clear = alert;
    clear.sequence_number = 8;
    clear.active = false;
    clear.risk_level = core::CollisionRiskLevel::NONE;
    store.updateAlerts(std::vector<core::CollisionAlert>{clear});
    const std::string cleared = store.toJson(
        1301,
        visualization::VisualizationDataMode::REPLAY,
        300);
    require(contains(cleared, "\"alerts\":[]"),
        "clear alert did not remove the active pair");
    require(contains(cleared, "\"data_mode\":\"REPLAY\""),
        "replay data mode is missing");

    // Clearing an alert must preserve the sequence high-water mark.
    store.updateAlerts(std::vector<core::CollisionAlert>{alert});
    const std::string no_resurrection = store.toJson(
        1301,
        visualization::VisualizationDataMode::LIVE,
        300);
    require(contains(no_resurrection, "\"alerts\":[]"),
        "an old alert was able to resurrect after a clear");

    visualization::SafetyEnvelope envelope;
    envelope.configured = true;
    envelope.horizontal_m = 1.0;
    envelope.vertical_m = 0.5;
    envelope.source = "runtime CLI";
    store.setSafetyEnvelope(envelope);
    const std::string configured = store.toJson(
        1301,
        visualization::VisualizationDataMode::DEMO,
        300);
    require(contains(configured, "\"configured\":true"),
        "configured safety envelope is missing");
    require(contains(configured, "\"horizontal_m\":1"),
        "horizontal envelope is incorrect");
    require(contains(configured, "\"source\":\"runtime CLI\""),
        "safety envelope source is missing");

    std::cout << "VisualizationSnapshotTests passed" << std::endl;
    return 0;
}
