#pragma once

#include <cstdint>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "multi_uav/core/Types.hpp"
#include "multi_uav/core/EnvironmentMap.hpp"
#include "multi_uav/communication/CommunicationDiagnostics.hpp"
#include "multi_uav/perception/PerceptionObstacleFusion.hpp"
#include "multi_uav/prediction/TrajectoryWorldModel.hpp"

namespace multi_uav
{
namespace visualization
{

enum class VisualizationDataMode
{
    LIVE,
    REPLAY,
    DEMO
};

struct SafetyEnvelope
{
    bool configured = false;
    double horizontal_m = 0.0;
    double vertical_m = 0.0;
    std::string source = "NOT_CONFIGURED";
};

/**
 * Read-only projection of DDS monitoring data for the browser gateway.
 *
 * The store owns no DDS writer and exposes no control operation. Updates are
 * keyed so each snapshot contains at most one current record per entity.
 */
class VisualizationSnapshotStore
{
public:
    void updateStates(const std::vector<core::UavState>& states);
    void updateAlerts(const std::vector<core::CollisionAlert>& alerts);
    void updateCommands(const std::vector<core::AvoidanceCommand>& commands);
    void updateSystemStatuses(const std::vector<core::SystemStatus>& statuses);
    void updateEnvironmentMapFeatures(
        const std::vector<core::EnvironmentMapFeature>& features);
    void setPerceptionObstacles(
        const std::vector<perception::PerceptionObstacle>& obstacles);
    void setTrajectoryWorldModel(
        const prediction::TrajectoryWorldModelSnapshot& world_model);

    void setCommunicationDiagnostics(const communication::CommunicationDiagnosticsSnapshot& diagnostics);

    void setSafetyEnvelope(const SafetyEnvelope& envelope);

    std::string toJson(
        core::TimestampMs now_ms,
        VisualizationDataMode mode,
        core::TimestampMs stale_after_ms) const;

private:
    using AlertKey = std::pair<core::UavId, core::UavId>;
    using EnvironmentMapKey = std::pair<core::UavId, std::uint32_t>;

    struct EnvironmentMapState
    {
        std::uint32_t revision = 0;
        std::uint32_t feature_count = 0;
        core::TimestampMs timestamp_ms = 0;
        std::set<std::uint32_t> received_feature_ids;
        std::map<std::uint32_t, core::EnvironmentMapFeature> active_features;
    };

    mutable std::mutex mutex_;
    std::map<core::UavId, core::UavState> states_;
    std::map<AlertKey, core::CollisionAlert> alerts_;
    std::map<AlertKey, std::uint64_t> alert_sequences_;
    std::map<core::UavId, core::AvoidanceCommand> commands_;
    std::map<std::uint32_t, core::SystemStatus> system_statuses_;
    std::map<EnvironmentMapKey, EnvironmentMapState> environment_maps_;
    std::map<std::pair<core::UavId, std::uint32_t>,
        perception::PerceptionObstacle> perception_obstacles_;
    bool has_trajectory_world_model_ = false;
    prediction::TrajectoryWorldModelSnapshot trajectory_world_model_;
    SafetyEnvelope safety_envelope_;
    bool has_diagnostics_ = false;
    communication::CommunicationDiagnosticsSnapshot diagnostics_;
};

const char* visualizationDataModeName(VisualizationDataMode mode);

} // namespace visualization
} // namespace multi_uav
