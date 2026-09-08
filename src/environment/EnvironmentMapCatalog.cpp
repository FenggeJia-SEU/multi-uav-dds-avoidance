#include "multi_uav/environment/EnvironmentMapCatalog.hpp"

#include <stdexcept>

namespace multi_uav
{
namespace environment
{
namespace
{

core::EnvironmentMapFeature feature(
    core::UavId source_id,
    std::uint32_t map_id,
    std::uint32_t revision,
    core::TimestampMs timestamp_ms,
    std::uint32_t feature_id,
    core::EnvironmentFeatureType type,
    double east,
    double north,
    double heading,
    double length,
    double width,
    double height)
{
    core::EnvironmentMapFeature result;
    result.source_id = source_id;
    result.map_id = map_id;
    result.feature_id = feature_id;
    result.revision = revision;
    result.type = type;
    result.timestamp_ms = timestamp_ms;
    result.center_east_m = east;
    result.center_north_m = north;
    result.base_up_m = 0.0;
    result.heading_rad = heading;
    result.length_m = length;
    result.width_m = width;
    result.height_m = height;
    return result;
}

} // namespace

std::vector<core::EnvironmentMapFeature> makeDefaultSandTableMap(
    core::UavId source_id,
    std::uint32_t map_id,
    std::uint32_t revision,
    core::TimestampMs timestamp_ms)
{
    if (source_id == 0 || map_id == 0 || revision == 0 || timestamp_ms == 0)
    {
        throw std::invalid_argument("environment map identity and timestamp must be non-zero");
    }

    const double half_pi = 1.5707963267948966;
    std::vector<core::EnvironmentMapFeature> result;
    result.reserve(12);

    // Five connected roads form a compact patrol network in fixed ENU.
    result.push_back(feature(source_id, map_id, revision, timestamp_ms, 1,
        core::EnvironmentFeatureType::ROAD_SEGMENT, 0.0, 0.0, 0.0, 24.0, 3.0, 0.02));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms, 2,
        core::EnvironmentFeatureType::ROAD_SEGMENT, -7.0, 0.0, half_pi, 14.0, 2.6, 0.02));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms, 3,
        core::EnvironmentFeatureType::ROAD_SEGMENT, 7.0, 0.0, half_pi, 14.0, 2.6, 0.02));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms, 4,
        core::EnvironmentFeatureType::ROAD_SEGMENT, 0.0, 5.0, 0.0, 16.5, 2.4, 0.02));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms, 5,
        core::EnvironmentFeatureType::ROAD_SEGMENT, 0.0, -5.0, 0.0, 16.5, 2.4, 0.02));

    // Artificial low buildings; dimensions can later be replaced from a photo survey.
    result.push_back(feature(source_id, map_id, revision, timestamp_ms, 6,
        core::EnvironmentFeatureType::OBSTACLE, -3.6, 2.6, 0.18, 2.8, 2.0, 1.4));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms, 7,
        core::EnvironmentFeatureType::OBSTACLE, 3.4, 2.7, -0.12, 2.4, 2.2, 1.8));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms, 8,
        core::EnvironmentFeatureType::OBSTACLE, -3.2, -2.7, -0.22, 2.2, 1.7, 1.2));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms, 9,
        core::EnvironmentFeatureType::OBSTACLE, 3.8, -2.6, 0.26, 2.8, 1.8, 1.6));

    // Inspection regions are overlays, not solid obstacles.
    result.push_back(feature(source_id, map_id, revision, timestamp_ms, 10,
        core::EnvironmentFeatureType::INSPECTION_REGION, -7.0, 5.0, 0.0, 4.4, 2.0, 0.03));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms, 11,
        core::EnvironmentFeatureType::INSPECTION_REGION, 7.0, -5.0, 0.0, 4.4, 2.0, 0.03));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms, 12,
        core::EnvironmentFeatureType::INSPECTION_REGION, 7.0, 5.0, 0.0, 3.8, 1.8, 0.03));

    const std::uint32_t feature_count = static_cast<std::uint32_t>(result.size());
    for (auto& item : result)
    {
        item.feature_count = feature_count;
        if (!core::validEnvironmentMapFeature(item))
        {
            throw std::logic_error("default environment map contains an invalid feature");
        }
    }
    return result;
}

} // namespace environment
} // namespace multi_uav
