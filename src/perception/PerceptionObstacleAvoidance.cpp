#include "multi_uav/perception/PerceptionObstacleAvoidance.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace multi_uav
{
namespace perception
{
namespace
{

double clampValue(double value, double lower, double upper)
{
    return std::max(lower, std::min(upper, value));
}

core::Velocity3D rotateHorizontal(
    const core::Velocity3D& value,
    double angle)
{
    core::Velocity3D result = value;
    const double sine = std::sin(angle);
    const double cosine = std::cos(angle);
    result.east_mps = cosine * value.east_mps - sine * value.north_mps;
    result.north_mps = sine * value.east_mps + cosine * value.north_mps;
    return result;
}

bool segmentSafe(
    const core::UavState& self,
    const core::Velocity3D& velocity,
    const std::vector<PerceptionObstacle>& obstacles,
    core::TimestampMs now_ms,
    double clearance,
    double horizon,
    const PerceptionObstacle** blocking)
{
    const double speed_squared = velocity.east_mps * velocity.east_mps +
        velocity.north_mps * velocity.north_mps;
    for (const auto& obstacle : obstacles)
    {
        if (!freshPerceptionObstacle(obstacle, now_ms)) continue;
        const double east = obstacle.center_enu_m.east_m - self.position.east_m;
        const double north = obstacle.center_enu_m.north_m - self.position.north_m;
        const double radius = obstacle.radius_m + clearance;
        const double current_squared = east * east + north * north;
        if (current_squared < radius * radius)
        {
            // Once inside an exclusion disk, a velocity directed outwards is
            // always preferable to freezing in place.
            if (velocity.east_mps * east + velocity.north_mps * north < 0.0)
                continue;
            if (blocking != nullptr) *blocking = &obstacle;
            return false;
        }
        if (speed_squared <= 1e-12) continue;
        const double closest_time = clampValue(
            (east * velocity.east_mps + north * velocity.north_mps) /
                speed_squared,
            0.0, horizon);
        const double closest_east = east - velocity.east_mps * closest_time;
        const double closest_north = north - velocity.north_mps * closest_time;
        if (closest_time > 0.0 &&
            closest_east * closest_east + closest_north * closest_north <
                radius * radius)
        {
            if (blocking != nullptr) *blocking = &obstacle;
            return false;
        }
    }
    return true;
}

} // namespace

PerceptionObstacleAvoidanceConfig PerceptionObstacleAvoidance::validateConfig(
    const PerceptionObstacleAvoidanceConfig& config)
{
    const bool finite = std::isfinite(config.clearance_m) &&
        std::isfinite(config.prediction_horizon_s) &&
        std::isfinite(config.heading_step_rad) &&
        std::isfinite(config.maximum_heading_change_rad) &&
        std::isfinite(config.minimum_horizontal_speed_mps);
    if (!finite || config.clearance_m <= 0.0 ||
        config.prediction_horizon_s <= 0.0 ||
        config.heading_step_rad <= 0.0 ||
        config.maximum_heading_change_rad < config.heading_step_rad ||
        config.maximum_heading_change_rad > 3.14159265358979323846 ||
        config.minimum_horizontal_speed_mps < 0.0)
        throw std::invalid_argument("invalid perception obstacle avoidance configuration");
    return config;
}

PerceptionObstacleAvoidance::PerceptionObstacleAvoidance(
    const PerceptionObstacleAvoidanceConfig& config)
    : config_(validateConfig(config))
{
}

PerceptionObstacleAvoidanceResult PerceptionObstacleAvoidance::adjust(
    const core::UavState& self,
    const core::Velocity3D& preferred_velocity,
    const std::vector<PerceptionObstacle>& obstacles,
    core::TimestampMs now_ms) const
{
    PerceptionObstacleAvoidanceResult result;
    result.desired_velocity = preferred_velocity;
    const double speed = std::hypot(
        preferred_velocity.east_mps, preferred_velocity.north_mps);
    if (speed < config_.minimum_horizontal_speed_mps) return result;

    const PerceptionObstacle* blocking = nullptr;
    if (segmentSafe(self, preferred_velocity, obstacles, now_ms,
        config_.clearance_m, config_.prediction_horizon_s, &blocking))
        return result;

    result.active = true;
    if (blocking != nullptr)
    {
        result.source_id = blocking->source_id;
        result.detection_index = blocking->detection_index;
    }
    const double relative_east = blocking == nullptr ? 0.0 :
        blocking->center_enu_m.east_m - self.position.east_m;
    const double relative_north = blocking == nullptr ? 0.0 :
        blocking->center_enu_m.north_m - self.position.north_m;
    const double cross = preferred_velocity.east_mps * relative_north -
        preferred_velocity.north_mps * relative_east;
    const double first_sign = std::abs(cross) > 1e-9
        ? (cross > 0.0 ? -1.0 : 1.0)
        : (((self.uav_id + result.source_id + result.detection_index) % 2u) == 0u
            ? 1.0 : -1.0);

    for (double angle = config_.heading_step_rad;
         angle <= config_.maximum_heading_change_rad + 1e-9;
         angle += config_.heading_step_rad)
    {
        for (int side = 0; side < 2; ++side)
        {
            const double sign = side == 0 ? first_sign : -first_sign;
            const core::Velocity3D candidate = rotateHorizontal(
                preferred_velocity, sign * angle);
            if (segmentSafe(self, candidate, obstacles, now_ms,
                config_.clearance_m, config_.prediction_horizon_s, nullptr))
            {
                result.desired_velocity = candidate;
                return result;
            }
        }
    }

    // Close-range recovery: finite heading scans can fail after noisy frames
    // place the vehicle inside the clearance disc. Follow the forward-most
    // tangent with a small outward component instead of freezing in front of
    // the obstacle. The final safety predicate still has authority.
    if (blocking != nullptr)
    {
        const double distance = std::hypot(relative_east, relative_north);
        if (distance > 1e-9)
        {
            const double away_east = -relative_east / distance;
            const double away_north = -relative_north / distance;
            double tangent_east = -relative_north / distance;
            double tangent_north = relative_east / distance;
            if (tangent_east * preferred_velocity.east_mps +
                    tangent_north * preferred_velocity.north_mps < 0.0)
            {
                tangent_east = -tangent_east;
                tangent_north = -tangent_north;
            }
            const double outward_weight = 0.35;
            const double combined_east = tangent_east +
                outward_weight * away_east;
            const double combined_north = tangent_north +
                outward_weight * away_north;
            const double combined_norm = std::hypot(
                combined_east, combined_north);
            core::Velocity3D candidate = preferred_velocity;
            candidate.east_mps = speed * combined_east / combined_norm;
            candidate.north_mps = speed * combined_north / combined_norm;
            if (segmentSafe(self, candidate, obstacles, now_ms,
                config_.clearance_m, config_.prediction_horizon_s, nullptr))
            {
                result.desired_velocity = candidate;
                return result;
            }

            candidate.east_mps = speed * away_east;
            candidate.north_mps = speed * away_north;
            if (segmentSafe(self, candidate, obstacles, now_ms,
                config_.clearance_m, config_.prediction_horizon_s, nullptr))
            {
                result.desired_velocity = candidate;
                return result;
            }
        }
    }

    result.desired_velocity.east_mps = 0.0;
    result.desired_velocity.north_mps = 0.0;
    result.stopped = true;
    return result;
}

core::AvoidanceCommand PerceptionObstacleAvoidance::adjustCommand(
    const core::UavState& self,
    const core::AvoidanceCommand& command,
    const std::vector<PerceptionObstacle>& obstacles,
    core::TimestampMs now_ms) const
{
    core::AvoidanceCommand result = command;
    const PerceptionObstacleAvoidanceResult adjustment = adjust(
        self, command.desired_velocity, obstacles, now_ms);
    result.timestamp_ms = now_ms;
    result.desired_velocity = adjustment.desired_velocity;
    result.active = command.active || adjustment.active;
    return result;
}

const PerceptionObstacleAvoidanceConfig&
PerceptionObstacleAvoidance::config() const
{
    return config_;
}

} // namespace perception
} // namespace multi_uav
