#pragma once

#include <cstdint>
#include <vector>

#include "multi_uav/core/EnvironmentMap.hpp"

namespace multi_uav
{
namespace environment
{

/** Returns the deterministic artificial sand-table map used before surveying. */
std::vector<core::EnvironmentMapFeature> makeDefaultSandTableMap(
    core::UavId source_id,
    std::uint32_t map_id,
    std::uint32_t revision,
    core::TimestampMs timestamp_ms);

} // namespace environment
} // namespace multi_uav
