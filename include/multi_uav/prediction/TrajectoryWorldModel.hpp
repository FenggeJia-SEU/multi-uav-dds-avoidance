#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
namespace prediction
{

struct TrajectoryWorldModelConfig
{
    std::size_t maximum_tracks = 16;
    std::size_t history_capacity = 32;
    core::TimestampMs history_window_ms = 3000;
    core::TimestampMs stale_after_ms = 300;
    core::TimestampMs minimum_trend_span_ms = 200;
    core::TimestampMs horizon_ms = 7000;
    core::TimestampMs step_ms = 250;
    double maximum_acceleration_mps2 = 4.0;
};

struct TrajectoryPredictionPoint
{
    core::TimestampMs offset_ms = 0;
    core::Position3D position_enu_m;
};

struct TrajectoryTrackPrediction
{
    core::UavId uav_id = 0;
    core::TimestampMs source_timestamp_ms = 0;
    std::size_t history_sample_count = 0;
    core::TimestampMs history_span_ms = 0;
    core::Velocity3D estimated_velocity_enu_mps;
    core::Velocity3D estimated_acceleration_enu_mps2;
    double fit_rmse_m = 0.0;
    std::vector<TrajectoryPredictionPoint> points;
};

struct TrajectoryWorldModelSnapshot
{
    std::uint32_t version = 1;
    std::string model = "RECENT_MOTION_TREND_CA_V1";
    core::TimestampMs generated_at_ms = 0;
    core::TimestampMs history_window_ms = 0;
    core::TimestampMs horizon_ms = 0;
    core::TimestampMs step_ms = 0;
    std::vector<TrajectoryTrackPrediction> tracks;
};

/**
 * Bounded, transport-neutral short-horizon motion model.
 *
 * The model consumes received UAV_STATE history. It never owns a DDS entity and
 * never emits a command. The same implementation can therefore be reused by a
 * read-only observer now and by a reviewed avoidance coordinator later.
 */
class TrajectoryWorldModel
{
public:
    explicit TrajectoryWorldModel(
        const TrajectoryWorldModelConfig& config =
            TrajectoryWorldModelConfig());

    void ingest(const core::UavState& state);
    void ingest(const std::vector<core::UavState>& states);

    TrajectoryWorldModelSnapshot predict(core::TimestampMs now_ms) const;

    void reset();
    std::size_t trackedVehicleCount() const;

private:
    using History = std::deque<core::UavState>;

    TrajectoryWorldModelConfig config_;
    std::map<core::UavId, History> histories_;
};

} // namespace prediction
} // namespace multi_uav
