#include "multi_uav/environment/EnvironmentMapCatalog.hpp"
#include "multi_uav/environment/SandTableRoadNetwork.hpp"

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

std::vector<core::EnvironmentMapFeature> makeSurveyedSandTableMap(
    core::UavId source_id,
    std::uint32_t map_id,
    std::uint32_t revision,
    core::TimestampMs timestamp_ms)
{
    if (source_id == 0 || map_id == 0 ||
        revision < kSurveyedSandTableRevision || timestamp_ms == 0)
    {
        throw std::invalid_argument(
            "surveyed environment map identity, R2 revision and timestamp are required");
    }

    const double half_pi = 1.5707963267948966;
    const double half_east = kSandTableEastWestSpanM / 2.0;
    const double half_north = kSandTableNorthSouthSpanM / 2.0;
    std::vector<core::EnvironmentMapFeature> result;
    result.reserve(16);

    // Measured main-road rectangle. The ENU origin is the rectangle centre;
    // east is right and north is toward the blue north arrow in the overview.
    result.push_back(feature(source_id, map_id, revision, timestamp_ms,
        kSouthMainRoadFeatureId, core::EnvironmentFeatureType::ROAD_SEGMENT,
        0.0, -half_north, 0.0, kSandTableEastWestSpanM,
        kSandTableEastWestRoadWidthM, 0.02));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms,
        kEastMainRoadFeatureId, core::EnvironmentFeatureType::ROAD_SEGMENT,
        half_east, 0.0, half_pi, kSandTableNorthSouthSpanM,
        kSandTableNorthSouthRoadWidthM, 0.02));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms,
        kNorthMainRoadFeatureId, core::EnvironmentFeatureType::ROAD_SEGMENT,
        0.0, half_north, 0.0, kSandTableEastWestSpanM,
        kSandTableEastWestRoadWidthM, 0.02));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms,
        kWestMainRoadFeatureId, core::EnvironmentFeatureType::ROAD_SEGMENT,
        -half_east, 0.0, half_pi, kSandTableNorthSouthSpanM,
        kSandTableNorthSouthRoadWidthM, 0.02));

    // The 1.11 m x 0.97 m annotations are the dimensions of each tank
    // compound. The 0.26 m annotation is the width of both roads in the cross.
    // East-west connects the outer roads; north-south ends at two tree rows.
    result.push_back(feature(source_id, map_id, revision, timestamp_ms,
        kInternalEastWestRoadFeatureId, core::EnvironmentFeatureType::ROAD_SEGMENT,
        0.0, 0.0, 0.0, kInternalEastWestRoadLengthM,
        kSandTableInternalRoadWidthM, 0.02));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms,
        kInternalNorthSouthRoadFeatureId,
        core::EnvironmentFeatureType::ROAD_SEGMENT, 0.0, 0.0, half_pi,
        kInternalNorthSouthRoadLengthM, kSandTableInternalRoadWidthM, 0.02));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms,
        kNorthInternalRoadClosureFeatureId, core::EnvironmentFeatureType::OBSTACLE,
        0.0, kInternalRoadClosureNorthM, 0.0, 0.34, 0.08, 0.08));
    result.push_back(feature(source_id, map_id, revision, timestamp_ms,
        kSouthInternalRoadClosureFeatureId, core::EnvironmentFeatureType::OBSTACLE,
        0.0, -kInternalRoadClosureNorthM, 0.0, 0.34, 0.08, 0.08));

    // Four photographed oil-tank compounds. Their centres and footprints are
    // photo-aligned visual estimates, not survey-grade navigation constraints.
    const double tank_east = kTankCompoundCenterEastM;
    const double tank_north = kTankCompoundCenterNorthM;
    const double tank_centres[][2] = {
        {-tank_east, tank_north}, {tank_east, tank_north},
        {-tank_east, -tank_north}, {tank_east, -tank_north},
    };
    for (std::uint32_t index = 0; index < 4; ++index)
    {
        result.push_back(feature(source_id, map_id, revision, timestamp_ms,
            9 + index, core::EnvironmentFeatureType::OBSTACLE,
            tank_centres[index][0], tank_centres[index][1], 0.0,
            kTankCompoundEastWestLengthM,
            kTankCompoundNorthSouthLengthM, 0.18));
    }
    for (std::uint32_t index = 0; index < 4; ++index)
    {
        result.push_back(feature(source_id, map_id, revision, timestamp_ms,
            13 + index, core::EnvironmentFeatureType::INSPECTION_REGION,
            tank_centres[index][0], tank_centres[index][1], 0.0,
            kTankCompoundEastWestLengthM + 0.08,
            kTankCompoundNorthSouthLengthM + 0.08, 0.03));
    }

    const std::uint32_t feature_count = static_cast<std::uint32_t>(result.size());
    for (auto& item : result)
    {
        item.feature_count = feature_count;
        if (!core::validEnvironmentMapFeature(item))
            throw std::logic_error("surveyed environment map contains an invalid feature");
    }
    return result;
}

std::vector<core::EnvironmentMapFeature> makeDefaultSandTableMap(
    core::UavId source_id,
    std::uint32_t map_id,
    std::uint32_t revision,
    core::TimestampMs timestamp_ms)
{
    return makeSurveyedSandTableMap(source_id, map_id, revision, timestamp_ms);
}

std::vector<core::EnvironmentMapFeature> makeSurveyedSandTableMapWithFireIncident(
    core::UavId source_id,
    std::uint32_t map_id,
    std::uint32_t revision,
    core::TimestampMs timestamp_ms,
    std::uint64_t incident_seed)
{
    std::vector<core::EnvironmentMapFeature> result =
        makeSurveyedSandTableMap(source_id, map_id, revision, timestamp_ms);
    const std::uint32_t fire_target_id =
        selectSurveyedSandTableFireTarget(incident_seed);
    const std::vector<SandTableInspectionTarget> targets =
        makeSurveyedSandTableInspectionTargets();
    for (const auto& target : targets)
    {
        if (target.target_id != fire_target_id) continue;
        result.push_back(feature(source_id, map_id, revision, timestamp_ms,
            kSandTableFireIncidentFeatureId,
            core::EnvironmentFeatureType::INSPECTION_REGION,
            target.center.east_m, target.center.north_m, 0.0,
            target.diameter_m, target.diameter_m, 0.02));
        const std::uint32_t feature_count =
            static_cast<std::uint32_t>(result.size());
        for (auto& item : result)
        {
            item.feature_count = feature_count;
            if (!core::validEnvironmentMapFeature(item))
                throw std::logic_error("fire incident map contains an invalid feature");
        }
        return result;
    }
    throw std::logic_error("selected fire target is missing from the inspection catalog");
}

} // namespace environment
} // namespace multi_uav
