#include "multi_uav/perception/PerceptionObstacleFusion.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace multi_uav
{
namespace perception
{
namespace
{

bool finitePosition(const core::Position3D& value)
{
    return std::isfinite(value.east_m) &&
        std::isfinite(value.north_m) && std::isfinite(value.up_m);
}

bool sameFrame(const std::vector<core::ObjectDetection>& frame)
{
    if (frame.empty()) return false;
    const core::ObjectDetection& first = frame.front();
    const std::size_t expected = first.detection_count == 0
        ? 1u : static_cast<std::size_t>(first.detection_count);
    if (frame.size() != expected) return false;
    std::vector<bool> indices(expected, false);
    for (const auto& value : frame)
    {
        if (!core::validObjectDetection(value) ||
            value.source_id != first.source_id ||
            value.frame_id != first.frame_id ||
            value.detection_count != first.detection_count ||
            value.capture_timestamp_ms != first.capture_timestamp_ms ||
            value.valid_until_ms != first.valid_until_ms ||
            value.detection_index >= expected || indices[value.detection_index])
            return false;
        indices[value.detection_index] = true;
    }
    return true;
}

} // namespace

NadirCameraProjectionConfig PerceptionObstacleFusion::validateConfig(
    const NadirCameraProjectionConfig& config)
{
    const bool finite = std::isfinite(config.horizontal_fov_rad) &&
        std::isfinite(config.vertical_fov_rad) &&
        std::isfinite(config.camera_yaw_rad) &&
        std::isfinite(config.ground_up_m) &&
        std::isfinite(config.minimum_confidence) &&
        std::isfinite(config.minimum_radius_m) &&
        std::isfinite(config.maximum_radius_m);
    if (!finite || config.horizontal_fov_rad <= 0.0 ||
        config.horizontal_fov_rad >= 3.14159265358979323846 ||
        config.vertical_fov_rad <= 0.0 ||
        config.vertical_fov_rad >= 3.14159265358979323846 ||
        config.minimum_confidence < 0.0 || config.minimum_confidence > 1.0 ||
        config.minimum_radius_m <= 0.0 ||
        config.maximum_radius_m < config.minimum_radius_m ||
        config.maximum_pose_age_ms == 0)
        throw std::invalid_argument("invalid nadir camera projection configuration");
    return config;
}

PerceptionObstacleFusion::PerceptionObstacleFusion(
    const NadirCameraProjectionConfig& config)
    : config_(validateConfig(config))
{
}

std::vector<PerceptionFusionUpdate> PerceptionObstacleFusion::ingest(
    const std::vector<core::ObjectDetection>& detections,
    const std::vector<core::UavState>& observer_states,
    core::TimestampMs now_ms)
{
    std::map<core::UavId, std::vector<core::ObjectDetection>> frames;
    for (const auto& detection : detections)
        frames[detection.source_id].push_back(detection);

    std::map<core::UavId, core::UavState> observers;
    for (const auto& state : observer_states)
    {
        if (state.uav_id == 0 || !finitePosition(state.position)) continue;
        const auto found = observers.find(state.uav_id);
        if (found == observers.end() ||
            state.timestamp_ms > found->second.timestamp_ms)
            observers[state.uav_id] = state;
    }

    std::vector<PerceptionFusionUpdate> updates;
    for (const auto& entry : frames)
    {
        PerceptionFusionUpdate update;
        update.source_id = entry.first;
        if (!entry.second.empty()) update.frame_id = entry.second.front().frame_id;
        if (!sameFrame(entry.second))
        {
            update.status = PerceptionFusionStatus::INVALID_FRAME;
            updates.push_back(update);
            continue;
        }
        const core::ObjectDetection& first = entry.second.front();
        auto source_found = sources_.find(first.source_id);
        if (source_found == sources_.end())
        {
            if (sources_.size() >= core::kMaxObjectDetectionSources)
            {
                update.status = PerceptionFusionStatus::INVALID_FRAME;
                updates.push_back(update);
                continue;
            }
            source_found = sources_.emplace(
                first.source_id, SourceState()).first;
        }
        SourceState& source = source_found->second;
        if (first.frame_id <= source.frame_id)
        {
            update.status = PerceptionFusionStatus::OUT_OF_ORDER_FRAME;
            updates.push_back(update);
            continue;
        }
        source.frame_id = first.frame_id;
        if (core::isEmptyObjectDetectionFrame(first))
        {
            source.obstacles.clear();
            update.status = PerceptionFusionStatus::EMPTY_FRAME;
            updates.push_back(update);
            continue;
        }
        const auto observer = observers.find(first.source_id);
        if (observer == observers.end())
        {
            update.status = PerceptionFusionStatus::MISSING_OBSERVER_POSE;
            updates.push_back(update);
            continue;
        }
        if (observer->second.timestamp_ms > now_ms ||
            now_ms - observer->second.timestamp_ms > config_.maximum_pose_age_ms ||
            observer->second.position.up_m <= config_.ground_up_m)
        {
            update.status = PerceptionFusionStatus::STALE_OBSERVER_POSE;
            updates.push_back(update);
            continue;
        }

        const double height = observer->second.position.up_m - config_.ground_up_m;
        const double horizontal_scale =
            2.0 * height * std::tan(config_.horizontal_fov_rad * 0.5);
        const double vertical_scale =
            2.0 * height * std::tan(config_.vertical_fov_rad * 0.5);
        const double sine = std::sin(config_.camera_yaw_rad);
        const double cosine = std::cos(config_.camera_yaw_rad);
        std::vector<PerceptionObstacle> projected;
        for (const auto& detection : entry.second)
        {
            if (!core::freshObjectDetection(detection, now_ms) ||
                detection.confidence < config_.minimum_confidence)
                continue;
            const double image_right_m =
                (detection.center_x_norm - 0.5) * horizontal_scale;
            const double image_forward_m =
                (0.5 - detection.center_y_norm) * vertical_scale;
            PerceptionObstacle obstacle;
            obstacle.source_id = detection.source_id;
            obstacle.detection_index = detection.detection_index;
            obstacle.frame_id = detection.frame_id;
            obstacle.capture_timestamp_ms = detection.capture_timestamp_ms;
            obstacle.valid_until_ms = detection.valid_until_ms;
            obstacle.class_id = detection.class_id;
            obstacle.confidence = detection.confidence;
            obstacle.center_enu_m.east_m = observer->second.position.east_m +
                cosine * image_right_m + sine * image_forward_m;
            obstacle.center_enu_m.north_m = observer->second.position.north_m -
                sine * image_right_m + cosine * image_forward_m;
            obstacle.center_enu_m.up_m = config_.ground_up_m;

            double size_depth = height;
            if (detection.range_m > 0.0)
            {
                const double normalized_right = image_right_m / height;
                const double normalized_forward = image_forward_m / height;
                size_depth = detection.range_m /
                    std::sqrt(1.0 + normalized_right * normalized_right +
                        normalized_forward * normalized_forward);
            }
            const double width_m = detection.width_norm * 2.0 * size_depth *
                std::tan(config_.horizontal_fov_rad * 0.5);
            const double depth_m = detection.height_norm * 2.0 * size_depth *
                std::tan(config_.vertical_fov_rad * 0.5);
            obstacle.radius_m = std::max(config_.minimum_radius_m,
                std::min(config_.maximum_radius_m,
                    0.5 * std::max(width_m, depth_m)));
            projected.push_back(obstacle);
        }
        source.obstacles.swap(projected);
        update.status = PerceptionFusionStatus::ACCEPTED;
        update.obstacle_count = source.obstacles.size();
        updates.push_back(update);
    }
    return updates;
}

std::vector<PerceptionObstacle> PerceptionObstacleFusion::activeObstacles(
    core::TimestampMs now_ms) const
{
    std::vector<PerceptionObstacle> result;
    for (const auto& source : sources_)
        for (const auto& obstacle : source.second.obstacles)
            if (freshPerceptionObstacle(obstacle, now_ms))
                result.push_back(obstacle);
    return result;
}

void PerceptionObstacleFusion::reset()
{
    sources_.clear();
}

const NadirCameraProjectionConfig& PerceptionObstacleFusion::config() const
{
    return config_;
}

} // namespace perception
} // namespace multi_uav
