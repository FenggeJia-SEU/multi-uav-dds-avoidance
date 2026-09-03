#include "multi_uav/visualization/VisualizationSnapshot.hpp"

#include <cmath>
#include <iomanip>
#include <limits>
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

core::TimestampMs stateAge(
    core::TimestampMs now_ms,
    core::TimestampMs state_timestamp_ms)
{
    return now_ms >= state_timestamp_ms
        ? now_ms - state_timestamp_ms
        : 0;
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
           << "\"}}";
    return output.str();
}

} // namespace visualization
} // namespace multi_uav
