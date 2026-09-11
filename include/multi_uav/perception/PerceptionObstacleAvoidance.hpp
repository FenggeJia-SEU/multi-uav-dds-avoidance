#pragma once

#include <vector>

#include "multi_uav/perception/PerceptionObstacleFusion.hpp"

namespace multi_uav
{
namespace perception
{

struct PerceptionObstacleAvoidanceConfig
{
    double clearance_m = 0.11;
    double prediction_horizon_s = 1.6;
    double heading_step_rad = 0.17453292519943295; // 10 degrees.
    double maximum_heading_change_rad = 1.3962634015954636; // 80 degrees.
    double minimum_horizontal_speed_mps = 0.02;
};

struct PerceptionObstacleAvoidanceResult
{
    core::Velocity3D desired_velocity;
    bool active = false;
    bool stopped = false;
    core::UavId source_id = 0;
    std::uint32_t detection_index = 0;
};

/**
 * Applies a deterministic planar velocity constraint after the existing
 * UAV/formation planner. It preserves vertical velocity and never accesses
 * DDS, a map, a clock or a flight controller.
 */
class PerceptionObstacleAvoidance
{
public:
    explicit PerceptionObstacleAvoidance(
        const PerceptionObstacleAvoidanceConfig& config =
            PerceptionObstacleAvoidanceConfig());

    PerceptionObstacleAvoidanceResult adjust(
        const core::UavState& self,
        const core::Velocity3D& preferred_velocity,
        const std::vector<PerceptionObstacle>& obstacles,
        core::TimestampMs now_ms) const;

    core::AvoidanceCommand adjustCommand(
        const core::UavState& self,
        const core::AvoidanceCommand& command,
        const std::vector<PerceptionObstacle>& obstacles,
        core::TimestampMs now_ms) const;

    const PerceptionObstacleAvoidanceConfig& config() const;

private:
    static PerceptionObstacleAvoidanceConfig validateConfig(
        const PerceptionObstacleAvoidanceConfig& config);

    PerceptionObstacleAvoidanceConfig config_;
};

} // namespace perception
} // namespace multi_uav
