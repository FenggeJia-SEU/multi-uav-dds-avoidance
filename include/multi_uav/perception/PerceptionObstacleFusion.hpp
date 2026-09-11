#pragma once

#include <cstdint>
#include <map>
#include <vector>

#include "multi_uav/core/ObjectDetection.hpp"
#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
namespace perception
{

/**
 * One short-lived ground obstacle projected from an OBJECT_DETECTION sample.
 *
 * Positions use the shared ENU convention. The horizontal radius is the
 * detected footprint before the avoidance clearance is added.
 */
struct PerceptionObstacle
{
    core::UavId source_id = 0;
    std::uint32_t detection_index = 0;
    std::uint64_t frame_id = 0;
    core::TimestampMs capture_timestamp_ms = 0;
    core::TimestampMs valid_until_ms = 0;
    std::uint32_t class_id = 0;
    double confidence = 0.0;
    core::Position3D center_enu_m;
    double radius_m = 0.0;
};

inline bool freshPerceptionObstacle(
    const PerceptionObstacle& obstacle,
    core::TimestampMs now_ms)
{
    return obstacle.source_id != 0 && obstacle.frame_id != 0 &&
        std::isfinite(obstacle.confidence) &&
        std::isfinite(obstacle.center_enu_m.east_m) &&
        std::isfinite(obstacle.center_enu_m.north_m) &&
        std::isfinite(obstacle.center_enu_m.up_m) &&
        std::isfinite(obstacle.radius_m) &&
        obstacle.capture_timestamp_ms <= now_ms &&
        now_ms < obstacle.valid_until_ms &&
        obstacle.radius_m > 0.0;
}

/**
 * Calibrated nadir-camera model.
 *
 * At yaw 0 the top of the image is physical North (+north) and the right of
 * the image is physical East (+east). camera_yaw_rad rotates the image top
 * clockwise from North. This conversion is intentionally outside planners.
 */
struct NadirCameraProjectionConfig
{
    double horizontal_fov_rad = 1.0471975511965976; // 60 degrees.
    double vertical_fov_rad = 0.7853981633974483;   // 45 degrees.
    double camera_yaw_rad = 0.0;
    double ground_up_m = 0.0;
    double minimum_confidence = 0.5;
    double minimum_radius_m = 0.04;
    double maximum_radius_m = 1.0;
    core::TimestampMs maximum_pose_age_ms = 600;
};

enum class PerceptionFusionStatus
{
    ACCEPTED,
    EMPTY_FRAME,
    INVALID_FRAME,
    MISSING_OBSERVER_POSE,
    STALE_OBSERVER_POSE,
    OUT_OF_ORDER_FRAME
};

struct PerceptionFusionUpdate
{
    PerceptionFusionStatus status = PerceptionFusionStatus::INVALID_FRAME;
    core::UavId source_id = 0;
    std::uint64_t frame_id = 0;
    std::size_t obstacle_count = 0;
};

/**
 * Reprojects complete latest-per-source frames and retains them only until the
 * DDS detection lease expires. Detection source IDs deliberately match their
 * observer UAV IDs; a production camera adapter must use that identity.
 */
class PerceptionObstacleFusion
{
public:
    explicit PerceptionObstacleFusion(
        const NadirCameraProjectionConfig& config =
            NadirCameraProjectionConfig());

    std::vector<PerceptionFusionUpdate> ingest(
        const std::vector<core::ObjectDetection>& detections,
        const std::vector<core::UavState>& observer_states,
        core::TimestampMs now_ms);

    std::vector<PerceptionObstacle> activeObstacles(
        core::TimestampMs now_ms) const;

    void reset();
    const NadirCameraProjectionConfig& config() const;

private:
    struct SourceState
    {
        std::uint64_t frame_id = 0;
        std::vector<PerceptionObstacle> obstacles;
    };

    static NadirCameraProjectionConfig validateConfig(
        const NadirCameraProjectionConfig& config);

    NadirCameraProjectionConfig config_;
    std::map<core::UavId, SourceState> sources_;
};

} // namespace perception
} // namespace multi_uav
