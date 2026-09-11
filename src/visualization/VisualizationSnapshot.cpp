#include "multi_uav/visualization/VisualizationSnapshot.hpp"

#include <cmath>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>

namespace multi_uav
{
namespace visualization
{
namespace
{

const char* riskLevelName(core::CollisionRiskLevel level)
{
    switch (level)
    {
    case core::CollisionRiskLevel::NONE:
        return "NONE";
    case core::CollisionRiskLevel::WARNING:
        return "WARNING";
    case core::CollisionRiskLevel::CRITICAL:
        return "CRITICAL";
    default:
        return "UNKNOWN";
    }
}

const char* healthLevelName(core::SystemHealthLevel level)
{
    switch (level)
    {
    case core::SystemHealthLevel::HEALTHY:
        return "HEALTHY";
    case core::SystemHealthLevel::DEGRADED:
        return "DEGRADED";
    case core::SystemHealthLevel::CRITICAL:
        return "CRITICAL";
    case core::SystemHealthLevel::UNKNOWN:
    default:
        return "UNKNOWN";
    }
}

std::string escapeJson(const std::string& value)
{
    std::ostringstream output;
    for (unsigned char character : value)
    {
        switch (character)
        {
        case '\"': output << "\\\""; break;
        case '\\': output << "\\\\"; break;
        case '\b': output << "\\b"; break;
        case '\f': output << "\\f"; break;
        case '\n': output << "\\n"; break;
        case '\r': output << "\\r"; break;
        case '\t': output << "\\t"; break;
        default:
            if (character < 0x20)
            {
                output << "\\u"
                       << std::hex << std::setw(4) << std::setfill('0')
                       << static_cast<unsigned int>(character)
                       << std::dec << std::setw(0);
            }
            else
            {
                output << static_cast<char>(character);
            }
        }
    }
    return output.str();
}

void writeNumber(std::ostringstream& output, double value)
{
    if (!std::isfinite(value))
    {
        output << "null";
        return;
    }
    output << std::setprecision(15) << value;
}

bool finitePosition(const core::Position3D& value)
{
    return std::isfinite(value.east_m) &&
        std::isfinite(value.north_m) &&
        std::isfinite(value.up_m);
}

bool finiteVelocity(const core::Velocity3D& value)
{
    return std::isfinite(value.east_mps) &&
        std::isfinite(value.north_mps) &&
        std::isfinite(value.up_mps);
}

void writePosition(std::ostringstream& output, const core::Position3D& position)
{
    output << "{\"east\":";
    writeNumber(output, position.east_m);
    output << ",\"north\":";
    writeNumber(output, position.north_m);
    output << ",\"up\":";
    writeNumber(output, position.up_m);
    output << "}";
}

void writeVelocity(std::ostringstream& output, const core::Velocity3D& velocity)
{
    output << "{\"east\":";
    writeNumber(output, velocity.east_mps);
    output << ",\"north\":";
    writeNumber(output, velocity.north_mps);
    output << ",\"up\":";
    writeNumber(output, velocity.up_mps);
    output << "}";
}

void writeTrajectoryWorldModel(
    std::ostringstream& output,
    const prediction::TrajectoryWorldModelSnapshot& model)
{
    output << "{\"version\":" << model.version
           << ",\"model\":\"" << escapeJson(model.model)
           << "\",\"generated_at_ms\":" << model.generated_at_ms
           << ",\"history_window_ms\":" << model.history_window_ms
           << ",\"horizon_ms\":" << model.horizon_ms
           << ",\"step_ms\":" << model.step_ms
           << ",\"tracks\":[";
    bool first_track = true;
    for (const auto& track : model.tracks)
    {
        if (!first_track) output << ',';
        first_track = false;
        output << "{\"uav_id\":" << track.uav_id
               << ",\"source_timestamp_ms\":" << track.source_timestamp_ms
               << ",\"history_sample_count\":" << track.history_sample_count
               << ",\"history_span_ms\":" << track.history_span_ms
               << ",\"estimated_velocity_enu_mps\":";
        writeVelocity(output, track.estimated_velocity_enu_mps);
        output << ",\"estimated_acceleration_enu_mps2\":";
        writeVelocity(output, track.estimated_acceleration_enu_mps2);
        output << ",\"fit_rmse_m\":";
        writeNumber(output, track.fit_rmse_m);
        output << ",\"points\":[";
        bool first_point = true;
        for (const auto& point : track.points)
        {
            if (!first_point) output << ',';
            first_point = false;
            output << "{\"offset_ms\":" << point.offset_ms
                   << ",\"position_enu_m\":";
            writePosition(output, point.position_enu_m);
            output << '}';
        }
        output << "]}";
    }
    output << "]}";
}

void writeDuration(std::ostringstream& output, std::int64_t value)
{
    if (value < 0) output << "null";
    else output << value;
}

void writeQos(std::ostringstream& output, const communication::EndpointQosProfile& qos,
              bool writer)
{
    output << "{\"reliability\":\"" << escapeJson(qos.reliability)
           << "\",\"durability\":\"" << escapeJson(qos.durability)
           << "\",\"history\":\"" << escapeJson(qos.history)
           << "\",\"history_depth\":" << qos.history_depth << ",\"deadline_ms\":";
    writeDuration(output, qos.deadline_ms);
    // Lifespan is a Writer policy; do not invent a Reader policy.
    if (writer) {
        output << ",\"lifespan_ms\":";
        writeDuration(output, qos.lifespan_ms);
    }
    output << ",\"liveliness\":\"" << escapeJson(qos.liveliness) << "\",\"lease_ms\":";
    writeDuration(output, qos.lease_ms);
    output << "}";
}

void writeDiagnostics(std::ostringstream& output,
                      const communication::CommunicationDiagnosticsSnapshot& dds)
{
    output << "{\"available\":" << (dds.available ? "true" : "false")
           << ",\"domain_id\":" << dds.domain_id
           << ",\"observer_id\":" << dds.observer_id
           << ",\"observed_at_ms\":" << dds.observed_at_ms
           << ",\"observer_uptime_ms\":" << dds.observer_uptime_ms
           << ",\"topics\":[";
    bool first = true;
    for (const auto& topic : dds.topics) {
        if (!first) output << ",";
        first = false;
        output << "{\"name\":\"" << communication::communicationTopicName(topic.topic)
               << "\",\"samples_total\":" << topic.samples_total
               << ",\"last_received_ms\":";
        if (topic.samples_total) output << topic.last_received_ms; else output << "null";
        output << ",\"last_source_timestamp_ms\":";
        if (topic.samples_total) output << topic.last_source_timestamp_ms; else output << "null";
        output << ",\"last_receive_age_ms\":";
        if (topic.samples_total) output << topic.last_receive_age_ms; else output << "null";
        output << ",\"reader_qos\":";
        if (topic.qos_configured) writeQos(output, topic.reader_qos, false); else output << "null";
        output << ",\"writer_qos\":";
        if (topic.qos_configured) writeQos(output, topic.writer_qos, true); else output << "null";
        output << ",\"qos_events_supported\":" << (topic.qos_events_supported ? "true" : "false")
               << ",\"deadline_missed_total\":";
        if (topic.qos_events_supported) output << topic.deadline_missed_total; else output << "null";
        output << ",\"liveliness_changes_total\":";
        if (topic.qos_events_supported) output << topic.liveliness_changes_total; else output << "null";
        output << ",\"liveliness_alive\":";
        if (topic.liveliness_known) output << (topic.liveliness_alive ? "true" : "false"); else output << "null";
        output << ",\"alive_writers\":";
        if (topic.liveliness_known) output << topic.alive_writers; else output << "null";
        output << ",\"not_alive_writers\":";
        if (topic.liveliness_known) output << topic.not_alive_writers; else output << "null";
        output << "}";
    }
    output << "],\"events\":[";
    first = true;
    for (const auto& event : dds.events) {
        if (!first) output << ",";
        first = false;
        output << "{\"id\":" << event.id << ",\"topic\":\""
               << communication::communicationTopicName(event.topic)
               << "\",\"kind\":\"" << escapeJson(event.kind)
               << "\",\"observed_at_ms\":" << event.observed_at_ms
               << ",\"count\":" << event.count << ",\"alive\":";
        if (event.kind == "LIVELINESS_CHANGED") output << (event.alive ? "true" : "false");
        else output << "null";
        output << "}";
    }
    output << "]}";
}

core::TimestampMs stateAge(
    core::TimestampMs now_ms,
    core::TimestampMs state_timestamp_ms)
{
    return now_ms >= state_timestamp_ms
        ? now_ms - state_timestamp_ms
        : 0;
}

bool validTrajectoryWorldModel(
    const prediction::TrajectoryWorldModelSnapshot& model)
{
    if (model.version != 1 ||
        model.model != "RECENT_MOTION_TREND_CA_V1" ||
        model.generated_at_ms == 0 || model.history_window_ms == 0 ||
        model.horizon_ms < 2000 || model.horizon_ms > 10000 ||
        model.step_ms < 20 || model.step_ms > model.horizon_ms ||
        model.horizon_ms % model.step_ms != 0 || model.tracks.size() > 16)
        return false;
    std::set<core::UavId> identifiers;
    const std::size_t expected_points = static_cast<std::size_t>(
        model.horizon_ms / model.step_ms) + 1;
    for (const auto& track : model.tracks)
    {
        if (track.uav_id == 0 || !identifiers.insert(track.uav_id).second ||
            track.source_timestamp_ms == 0 ||
            track.source_timestamp_ms > model.generated_at_ms ||
            track.history_sample_count == 0 ||
            track.history_sample_count > 1024 ||
            track.history_span_ms > model.history_window_ms ||
            !finiteVelocity(track.estimated_velocity_enu_mps) ||
            !finiteVelocity(track.estimated_acceleration_enu_mps2) ||
            !std::isfinite(track.fit_rmse_m) || track.fit_rmse_m < 0.0 ||
            track.points.size() != expected_points)
            return false;
        for (std::size_t index = 0; index < track.points.size(); ++index)
        {
            const auto& point = track.points[index];
            if (point.offset_ms !=
                    static_cast<core::TimestampMs>(index) * model.step_ms ||
                !finitePosition(point.position_enu_m))
                return false;
        }
    }
    return true;
}

} // namespace

const char* visualizationDataModeName(VisualizationDataMode mode)
{
    switch (mode)
    {
    case VisualizationDataMode::LIVE:
        return "LIVE";
    case VisualizationDataMode::REPLAY:
        return "REPLAY";
    case VisualizationDataMode::DEMO:
        return "DEMO";
    default:
        return "UNKNOWN";
    }
}

void VisualizationSnapshotStore::setCommunicationDiagnostics(
    const communication::CommunicationDiagnosticsSnapshot& diagnostics)
{
    std::lock_guard<std::mutex> lock(mutex_);
    diagnostics_ = diagnostics;
    has_diagnostics_ = true;
}

void VisualizationSnapshotStore::updateStates(
    const std::vector<core::UavState>& states)
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& state : states)
    {
        if (state.uav_id == 0)
        {
            continue;
        }

        const auto existing = states_.find(state.uav_id);
        if (existing == states_.end() ||
            state.timestamp_ms > existing->second.timestamp_ms)
        {
            states_[state.uav_id] = state;
        }
    }
}

void VisualizationSnapshotStore::updateAlerts(
    const std::vector<core::CollisionAlert>& alerts)
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& alert : alerts)
    {
        const bool valid_risk =
            alert.risk_level == core::CollisionRiskLevel::NONE ||
            alert.risk_level == core::CollisionRiskLevel::WARNING ||
            alert.risk_level == core::CollisionRiskLevel::CRITICAL;
        const bool valid_semantics =
            (alert.active &&
                alert.risk_level != core::CollisionRiskLevel::NONE) ||
            (!alert.active &&
                alert.risk_level == core::CollisionRiskLevel::NONE);
        if (alert.self_id == 0 || alert.peer_id == 0 ||
            alert.self_id == alert.peer_id || alert.sequence_number == 0 ||
            !valid_risk || !valid_semantics)
        {
            continue;
        }

        const AlertKey key(alert.self_id, alert.peer_id);
        const auto last_sequence = alert_sequences_.find(key);
        if (last_sequence != alert_sequences_.end() &&
            alert.sequence_number <= last_sequence->second)
        {
            continue;
        }
        alert_sequences_[key] = alert.sequence_number;

        if (alert.active)
        {
            alerts_[key] = alert;
        }
        else
        {
            alerts_.erase(key);
        }
    }
}

void VisualizationSnapshotStore::updateCommands(
    const std::vector<core::AvoidanceCommand>& commands)
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& command : commands)
    {
        if (command.uav_id == 0)
        {
            continue;
        }

        const auto existing = commands_.find(command.uav_id);
        if (existing == commands_.end() ||
            command.timestamp_ms > existing->second.timestamp_ms)
        {
            commands_[command.uav_id] = command;
        }
    }
}

void VisualizationSnapshotStore::updateSystemStatuses(
    const std::vector<core::SystemStatus>& statuses)
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& status : statuses)
    {
        if (status.reporter_id == 0)
        {
            continue;
        }

        const auto existing = system_statuses_.find(status.reporter_id);
        if (existing == system_statuses_.end() ||
            status.sequence_number > existing->second.sequence_number)
        {
            system_statuses_[status.reporter_id] = status;
        }
    }
}

void VisualizationSnapshotStore::updateEnvironmentMapFeatures(
    const std::vector<core::EnvironmentMapFeature>& features)
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& feature : features)
    {
        if (!core::validEnvironmentMapFeature(feature)) continue;

        const EnvironmentMapKey key(feature.source_id, feature.map_id);
        EnvironmentMapState& state = environment_maps_[key];
        if (feature.revision < state.revision) continue;
        if (feature.revision > state.revision)
        {
            state = EnvironmentMapState();
            state.revision = feature.revision;
            state.feature_count = feature.feature_count;
            state.timestamp_ms = feature.timestamp_ms;
        }
        if (feature.feature_count != state.feature_count ||
            !state.received_feature_ids.insert(feature.feature_id).second)
        {
            continue;
        }
        if (feature.active)
        {
            state.active_features[feature.feature_id] = feature;
        }
        else
        {
            state.active_features.erase(feature.feature_id);
        }
    }
}

void VisualizationSnapshotStore::setPerceptionObstacles(
    const std::vector<perception::PerceptionObstacle>& obstacles)
{
    std::lock_guard<std::mutex> lock(mutex_);
    perception_obstacles_.clear();
    for (const auto& obstacle : obstacles)
    {
        const bool finite = std::isfinite(obstacle.confidence) &&
            std::isfinite(obstacle.center_enu_m.east_m) &&
            std::isfinite(obstacle.center_enu_m.north_m) &&
            std::isfinite(obstacle.center_enu_m.up_m) &&
            std::isfinite(obstacle.radius_m);
        if (!finite || obstacle.source_id == 0 || obstacle.frame_id == 0 ||
            obstacle.valid_until_ms <= obstacle.capture_timestamp_ms ||
            obstacle.confidence < 0.0 || obstacle.confidence > 1.0 ||
            obstacle.radius_m <= 0.0)
            continue;
        perception_obstacles_[std::make_pair(
            obstacle.source_id, obstacle.detection_index)] = obstacle;
    }
}

void VisualizationSnapshotStore::setTrajectoryWorldModel(
    const prediction::TrajectoryWorldModelSnapshot& world_model)
{
    std::lock_guard<std::mutex> lock(mutex_);
    has_trajectory_world_model_ = validTrajectoryWorldModel(world_model);
    if (has_trajectory_world_model_)
        trajectory_world_model_ = world_model;
    else
        trajectory_world_model_ = prediction::TrajectoryWorldModelSnapshot();
}

void VisualizationSnapshotStore::setSafetyEnvelope(
    const SafetyEnvelope& envelope)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (envelope.configured &&
        std::isfinite(envelope.horizontal_m) &&
        std::isfinite(envelope.vertical_m) &&
        envelope.horizontal_m > 0.0 && envelope.vertical_m > 0.0)
    {
        safety_envelope_ = envelope;
    }
    else
    {
        safety_envelope_ = SafetyEnvelope();
    }
}

std::string VisualizationSnapshotStore::toJson(
    core::TimestampMs now_ms,
    VisualizationDataMode mode,
    core::TimestampMs stale_after_ms) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    std::ostringstream output;
    output << "{\"schema_version\":\"1.0\""
           << ",\"timestamp_ms\":" << now_ms
           << ",\"data_mode\":\"" << visualizationDataModeName(mode)
           << "\",\"uavs\":[";

    bool first = true;
    for (const auto& entry : states_)
    {
        if (!first)
        {
            output << ',';
        }
        first = false;

        const core::UavState& state = entry.second;
        const core::TimestampMs age_ms = stateAge(now_ms, state.timestamp_ms);
        const bool stale = state.timestamp_ms > now_ms ||
            age_ms > stale_after_ms;

        output << "{\"uav_id\":" << state.uav_id
               << ",\"state_timestamp_ms\":" << state.timestamp_ms
               << ",\"state_age_ms\":" << age_ms
               << ",\"status\":\"" << (stale ? "STALE" : "ONLINE")
               << "\",\"position_enu_m\":";
        writePosition(output, state.position);
        output << ",\"velocity_enu_mps\":";
        writeVelocity(output, state.velocity);

        const auto command = commands_.find(state.uav_id);
        output << ",\"latest_command\":";
        if (command == commands_.end())
        {
            output << "null";
        }
        else
        {
            output << "{\"timestamp_ms\":"
                   << command->second.timestamp_ms
                   << ",\"active\":"
                   << (command->second.active ? "true" : "false")
                   << ",\"desired_velocity_enu_mps\":";
            writeVelocity(output, command->second.desired_velocity);
            output << '}';
        }
        output << '}';
    }

    output << "],\"alerts\":[";
    first = true;
    for (const auto& entry : alerts_)
    {
        const core::CollisionAlert& alert = entry.second;
        if (!first)
        {
            output << ',';
        }
        first = false;
        output << "{\"self_id\":" << alert.self_id
               << ",\"peer_id\":" << alert.peer_id
               << ",\"sequence_number\":" << alert.sequence_number
               << ",\"alert_timestamp_ms\":"
               << alert.alert_timestamp_ms
               << ",\"active\":true"
               << ",\"risk_level\":\""
               << riskLevelName(alert.risk_level) << "\""
               << ",\"tcpa_s\":";
        writeNumber(output, alert.tcpa_s);
        output << ",\"dcpa_3d_m\":";
        writeNumber(output, alert.dcpa_3d_m);
        output << ",\"horizontal_separation_m\":";
        writeNumber(output, alert.horizontal_separation_m);
        output << ",\"vertical_separation_m\":";
        writeNumber(output, alert.vertical_separation_m);
        output << '}';
    }

    output << "],\"system_status\":[";
    first = true;
    for (const auto& entry : system_statuses_)
    {
        const core::SystemStatus& status = entry.second;
        if (!first)
        {
            output << ',';
        }
        first = false;
        output << "{\"reporter_id\":" << status.reporter_id
               << ",\"sequence_number\":" << status.sequence_number
               << ",\"timestamp_ms\":" << status.timestamp_ms
               << ",\"health_level\":\""
               << healthLevelName(status.health_level) << "\""
               << ",\"experiment_running\":"
               << (status.experiment_running ? "true" : "false")
               << ",\"communication_healthy\":"
               << (status.communication_healthy ? "true" : "false")
               << ",\"active_uav_count\":" << status.active_uav_count
               << ",\"stale_uav_count\":" << status.stale_uav_count
               << ",\"dropped_state_count\":"
               << status.dropped_state_count
               << ",\"max_state_age_ms\":"
               << status.max_state_age_ms
               << ",\"max_compute_time_ms\":";
        writeNumber(output, status.max_compute_time_ms);
        output << '}';
    }

    output << "],\"environment_maps\":[";
    first = true;
    for (const auto& map_entry : environment_maps_)
    {
        if (!first) output << ',';
        first = false;
        const EnvironmentMapState& map = map_entry.second;
        output << "{\"source_id\":" << map_entry.first.first
               << ",\"map_id\":" << map_entry.first.second
               << ",\"revision\":" << map.revision
               << ",\"timestamp_ms\":" << map.timestamp_ms
               << ",\"feature_count\":" << map.feature_count
               << ",\"received_feature_count\":" << map.received_feature_ids.size()
               << ",\"complete\":"
               << (map.received_feature_ids.size() == map.feature_count ? "true" : "false")
               << ",\"features\":[";
        bool first_feature = true;
        for (const auto& feature_entry : map.active_features)
        {
            if (!first_feature) output << ',';
            first_feature = false;
            const core::EnvironmentMapFeature& feature = feature_entry.second;
            output << "{\"feature_id\":" << feature.feature_id
                   << ",\"type\":\"" << core::environmentFeatureTypeName(feature.type) << "\""
                   << ",\"center_enu_m\":{\"east\":";
            writeNumber(output, feature.center_east_m);
            output << ",\"north\":";
            writeNumber(output, feature.center_north_m);
            output << ",\"up\":";
            writeNumber(output, feature.base_up_m);
            output << "},\"heading_rad\":";
            writeNumber(output, feature.heading_rad);
            output << ",\"length_m\":";
            writeNumber(output, feature.length_m);
            output << ",\"width_m\":";
            writeNumber(output, feature.width_m);
            output << ",\"height_m\":";
            writeNumber(output, feature.height_m);
            output << '}';
        }
        output << "]}";
    }

    output << "],\"perception_obstacles\":[";
    first = true;
    for (const auto& entry : perception_obstacles_)
    {
        const perception::PerceptionObstacle& obstacle = entry.second;
        if (!perception::freshPerceptionObstacle(obstacle, now_ms)) continue;
        if (!first) output << ',';
        first = false;
        output << "{\"source_id\":" << obstacle.source_id
               << ",\"detection_index\":" << obstacle.detection_index
               << ",\"frame_id\":" << obstacle.frame_id
               << ",\"capture_timestamp_ms\":"
               << obstacle.capture_timestamp_ms
               << ",\"valid_until_ms\":" << obstacle.valid_until_ms
               << ",\"class_id\":" << obstacle.class_id
               << ",\"confidence\":";
        writeNumber(output, obstacle.confidence);
        output << ",\"center_enu_m\":{"
               << "\"east\":";
        writeNumber(output, obstacle.center_enu_m.east_m);
        output << ",\"north\":";
        writeNumber(output, obstacle.center_enu_m.north_m);
        output << ",\"up\":";
        writeNumber(output, obstacle.center_enu_m.up_m);
        output << "},\"radius_m\":";
        writeNumber(output, obstacle.radius_m);
        output << '}';
    }

    output << "],\"safety_envelope\":{\"configured\":"
           << (safety_envelope_.configured ? "true" : "false")
           << ",\"horizontal_m\":";
    if (safety_envelope_.configured)
    {
        writeNumber(output, safety_envelope_.horizontal_m);
    }
    else
    {
        output << "null";
    }
    output << ",\"vertical_m\":";
    if (safety_envelope_.configured)
    {
        writeNumber(output, safety_envelope_.vertical_m);
    }
    else
    {
        output << "null";
    }
    output << ",\"source\":\"" << escapeJson(safety_envelope_.source)
           << "\"}";
    if (has_trajectory_world_model_)
    {
        output << ",\"trajectory_world_model\":";
        writeTrajectoryWorldModel(output, trajectory_world_model_);
    }
    if (has_diagnostics_) {
        output << ",\"dds\":";
        writeDiagnostics(output, diagnostics_);
    }
    output << "}";
    return output.str();
}

} // namespace visualization
} // namespace multi_uav
