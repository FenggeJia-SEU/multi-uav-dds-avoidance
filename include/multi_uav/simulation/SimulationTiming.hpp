#pragma once

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
namespace simulation
{

/** Shared business-time contract for deterministic simulation. */
struct SimulationTiming final
{
    static constexpr core::TimestampMs stepPeriodMs()
    {
        return 100;
    }

    static constexpr core::TimestampMs maxAvoidanceCommandAgeMs()
    {
        return 3 * stepPeriodMs();
    }
};

static_assert(
    SimulationTiming::maxAvoidanceCommandAgeMs() == 300,
    "The simulation command-age contract must remain 300 ms");

} // namespace simulation
} // namespace multi_uav
