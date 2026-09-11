#pragma once

#include <cstdint>
#include <vector>

#include "multi_uav/core/EnvironmentMap.hpp"

namespace multi_uav
{
namespace environment
{

/** Returns the R2 map derived from the supplied measured sand-table photos. */
std::vector<core::EnvironmentMapFeature> makeSurveyedSandTableMap(
    core::UavId source_id,
    std::uint32_t map_id,
    std::uint32_t revision,
    core::TimestampMs timestamp_ms);

/**
 * Adds one seeded fire marker to the map for the observer display.
 *
 * This is scenario ground truth, not an onboard detection. Flight behavior
 * must continue to depend on OBJECT_DETECTION class 5.
 */
std::vector<core::EnvironmentMapFeature> makeSurveyedSandTableMapWithFireIncident(
    core::UavId source_id,
    std::uint32_t map_id,
    std::uint32_t revision,
    core::TimestampMs timestamp_ms,
    std::uint64_t incident_seed);

/** Source-compatible alias for callers introduced with the R1 artificial map. */
std::vector<core::EnvironmentMapFeature> makeDefaultSandTableMap(
    core::UavId source_id,
    std::uint32_t map_id,
    std::uint32_t revision,
    core::TimestampMs timestamp_ms);

} // namespace environment
} // namespace multi_uav
