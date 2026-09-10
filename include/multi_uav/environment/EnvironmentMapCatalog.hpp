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

/** Source-compatible alias for callers introduced with the R1 artificial map. */
std::vector<core::EnvironmentMapFeature> makeDefaultSandTableMap(
    core::UavId source_id,
    std::uint32_t map_id,
    std::uint32_t revision,
    core::TimestampMs timestamp_ms);

} // namespace environment
} // namespace multi_uav
