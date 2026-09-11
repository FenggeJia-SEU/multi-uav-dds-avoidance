#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
namespace core
{

constexpr std::uint32_t kMaxObjectDetectionsPerFrame = 128;
constexpr std::size_t kMaxObjectDetectionSources = 64;
constexpr TimestampMs kMaxObjectDetectionLifetimeMs = 5000;

// Stable cross-platform semantic IDs used by the sand-table detector, the
// Windows DDS bridge and the dashboard. Class 1 remains the only class that
// represents a flight-level obstacle. Surveyed ground objects are inspected
// from above and therefore do not enter horizontal avoidance.
constexpr std::uint32_t kObjectDetectionClassObstacle = 1;
constexpr std::uint32_t kObjectDetectionClassOilTank = 2;
constexpr std::uint32_t kObjectDetectionClassTree = 3;
constexpr std::uint32_t kObjectDetectionClassBuilding = 4;
constexpr std::uint32_t kObjectDetectionClassFire = 5;

inline bool isAvoidanceObjectDetectionClass(std::uint32_t class_id)
{
    return class_id == kObjectDetectionClassObstacle;
}

inline bool isInspectionObjectDetectionClass(std::uint32_t class_id)
{
    return class_id == kObjectDetectionClassOilTank ||
        class_id == kObjectDetectionClassTree ||
        class_id == kObjectDetectionClassBuilding;
}

inline bool isFireObjectDetectionClass(std::uint32_t class_id)
{
    return class_id == kObjectDetectionClassFire;
}

/**
 * One image-plane detection in a camera frame.
 *
 * OBJECT_DETECTION deliberately carries normalized image coordinates instead
 * of ENU obstacle geometry. A later perception-fusion layer owns camera
 * calibration, vehicle pose and projection into the environment map. An empty
 * frame is represented by one sample with detection_count == 0 and
 * detection_index == 0, allowing consumers to distinguish "nothing detected"
 * from "no camera data".
 */
struct ObjectDetection
{
    UavId source_id = 0;
    std::uint32_t detection_index = 0;
    std::uint64_t frame_id = 0;
    std::uint32_t detection_count = 0;
    TimestampMs capture_timestamp_ms = 0;
    TimestampMs valid_until_ms = 0;
    std::uint32_t class_id = 0;
    double confidence = 0.0;
    double center_x_norm = 0.0;
    double center_y_norm = 0.0;
    double width_norm = 0.0;
    double height_norm = 0.0;
    // -1 means that the detector has no metric range estimate.
    double range_m = -1.0;
};

inline bool isEmptyObjectDetectionFrame(const ObjectDetection& detection)
{
    return detection.detection_count == 0;
}

inline bool validObjectDetection(const ObjectDetection& detection)
{
    if (detection.source_id == 0 || detection.frame_id == 0 ||
        detection.capture_timestamp_ms == 0 ||
        detection.valid_until_ms <= detection.capture_timestamp_ms ||
        detection.valid_until_ms - detection.capture_timestamp_ms >
            kMaxObjectDetectionLifetimeMs ||
        detection.detection_count > kMaxObjectDetectionsPerFrame)
    {
        return false;
    }

    const bool finite = std::isfinite(detection.confidence) &&
        std::isfinite(detection.center_x_norm) &&
        std::isfinite(detection.center_y_norm) &&
        std::isfinite(detection.width_norm) &&
        std::isfinite(detection.height_norm) &&
        std::isfinite(detection.range_m);
    if (!finite)
    {
        return false;
    }

    if (isEmptyObjectDetectionFrame(detection))
    {
        return detection.detection_index == 0 && detection.class_id == 0 &&
            detection.confidence == 0.0 && detection.center_x_norm == 0.0 &&
            detection.center_y_norm == 0.0 && detection.width_norm == 0.0 &&
            detection.height_norm == 0.0 && detection.range_m == -1.0;
    }

    if (detection.detection_index >= detection.detection_count ||
        detection.confidence < 0.0 || detection.confidence > 1.0 ||
        detection.center_x_norm < 0.0 || detection.center_x_norm > 1.0 ||
        detection.center_y_norm < 0.0 || detection.center_y_norm > 1.0 ||
        detection.width_norm <= 0.0 || detection.width_norm > 1.0 ||
        detection.height_norm <= 0.0 || detection.height_norm > 1.0 ||
        detection.range_m < -1.0 || detection.range_m > 100000.0)
    {
        return false;
    }

    const double half_width = detection.width_norm * 0.5;
    const double half_height = detection.height_norm * 0.5;
    return detection.center_x_norm - half_width >= 0.0 &&
        detection.center_x_norm + half_width <= 1.0 &&
        detection.center_y_norm - half_height >= 0.0 &&
        detection.center_y_norm + half_height <= 1.0;
}

inline bool freshObjectDetection(const ObjectDetection& detection,
                                 TimestampMs now_ms)
{
    return validObjectDetection(detection) &&
        detection.capture_timestamp_ms <= now_ms &&
        now_ms < detection.valid_until_ms;
}

} // namespace core
} // namespace multi_uav
