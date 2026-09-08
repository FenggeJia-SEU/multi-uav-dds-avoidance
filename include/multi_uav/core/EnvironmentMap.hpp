#pragma once

#include <cmath>
#include <cstdint>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
namespace core
{

constexpr std::uint32_t kMaxEnvironmentMapFeatures = 256;

enum class EnvironmentFeatureType : std::uint32_t
{
    ROAD_SEGMENT = 1,
    OBSTACLE = 2,
    INSPECTION_REGION = 3
};

/**
 * One immutable feature in a versioned, fixed-ENU environment map.
 *
 * ROAD_SEGMENT and INSPECTION_REGION are thin oriented rectangles.
 * OBSTACLE uses the same footprint plus height_m. A map update increments
 * revision and republishes every feature in that revision. active=false is a
 * tombstone for a previously published feature key.
 */
struct EnvironmentMapFeature
{
    UavId source_id = 0;
    std::uint32_t map_id = 0;
    std::uint32_t feature_id = 0;
    std::uint32_t revision = 0;
    std::uint32_t feature_count = 0;
    EnvironmentFeatureType type = EnvironmentFeatureType::ROAD_SEGMENT;
    TimestampMs timestamp_ms = 0;
    bool active = true;
    double center_east_m = 0.0;
    double center_north_m = 0.0;
    double base_up_m = 0.0;
    double heading_rad = 0.0;
    double length_m = 0.0;
    double width_m = 0.0;
    double height_m = 0.0;
};

inline bool validEnvironmentFeatureType(EnvironmentFeatureType type)
{
    return type == EnvironmentFeatureType::ROAD_SEGMENT ||
        type == EnvironmentFeatureType::OBSTACLE ||
        type == EnvironmentFeatureType::INSPECTION_REGION;
}

inline bool validEnvironmentMapFeature(const EnvironmentMapFeature& feature)
{
    const bool finite_geometry =
        std::isfinite(feature.center_east_m) &&
        std::isfinite(feature.center_north_m) &&
        std::isfinite(feature.base_up_m) &&
        std::isfinite(feature.heading_rad) &&
        std::isfinite(feature.length_m) &&
        std::isfinite(feature.width_m) &&
        std::isfinite(feature.height_m);

    if (feature.source_id == 0 || feature.map_id == 0 ||
        feature.feature_id == 0 || feature.revision == 0 ||
        feature.feature_count == 0 ||
        feature.feature_count > kMaxEnvironmentMapFeatures ||
        feature.timestamp_ms == 0 ||
        !validEnvironmentFeatureType(feature.type) || !finite_geometry)
    {
        return false;
    }

    if (std::abs(feature.center_east_m) > 1000000.0 ||
        std::abs(feature.center_north_m) > 1000000.0 ||
        std::abs(feature.base_up_m) > 100000.0 ||
        std::abs(feature.heading_rad) > 6.283185307179586 ||
        feature.length_m <= 0.0 || feature.length_m > 1000000.0 ||
        feature.width_m <= 0.0 || feature.width_m > 1000000.0 ||
        feature.height_m < 0.0 || feature.height_m > 100000.0)
    {
        return false;
    }

    return feature.type != EnvironmentFeatureType::OBSTACLE ||
        feature.height_m > 0.0;
}

inline const char* environmentFeatureTypeName(EnvironmentFeatureType type)
{
    switch (type)
    {
    case EnvironmentFeatureType::ROAD_SEGMENT:
        return "ROAD_SEGMENT";
    case EnvironmentFeatureType::OBSTACLE:
        return "OBSTACLE";
    case EnvironmentFeatureType::INSPECTION_REGION:
        return "INSPECTION_REGION";
    default:
        return "UNKNOWN";
    }
}

} // namespace core
} // namespace multi_uav
