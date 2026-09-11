#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "multi_uav/prediction/TrajectoryWorldModel.hpp"

namespace
{

void require(bool condition, const char* message)
{
    if (!condition)
    {
        std::cerr << "[FAIL] " << message << std::endl;
        std::exit(1);
    }
}

void requireNear(double actual, double expected, double tolerance,
                 const char* message)
{
    require(std::fabs(actual - expected) <= tolerance, message);
}

multi_uav::core::UavState state(
    multi_uav::core::UavId id,
    multi_uav::core::TimestampMs timestamp_ms,
    double east_m,
    double east_mps)
{
    multi_uav::core::UavState value;
    value.uav_id = id;
    value.timestamp_ms = timestamp_ms;
    value.position.east_m = east_m;
    value.position.up_m = 5.0;
    value.velocity.east_mps = east_mps;
    return value;
}

} // namespace

int main()
{
    using namespace multi_uav;

    prediction::TrajectoryWorldModel model;
    model.ingest({
        state(1, 1000, 0.0, 2.0),
        state(1, 1250, 0.5, 2.0),
        state(1, 1500, 1.0, 2.0),
        state(2, 1500, 10.0, -1.0),
    });
    prediction::TrajectoryWorldModelSnapshot snapshot = model.predict(1500);
    require(snapshot.version == 1 &&
            snapshot.model == "RECENT_MOTION_TREND_CA_V1",
        "world-model identity is incorrect");
    require(snapshot.horizon_ms == 7000 && snapshot.step_ms == 250,
        "world-model time grid is incorrect");
    require(snapshot.tracks.size() == 2,
        "fresh tracks were not predicted");
    const prediction::TrajectoryTrackPrediction& constant = snapshot.tracks[0];
    require(constant.history_sample_count == 3 &&
            constant.history_span_ms == 500,
        "history evidence is incorrect");
    requireNear(constant.estimated_velocity_enu_mps.east_mps, 2.0, 1.0e-9,
        "constant velocity estimate is incorrect");
    requireNear(constant.estimated_acceleration_enu_mps2.east_mps, 0.0, 1.0e-9,
        "constant velocity produced acceleration");
    requireNear(constant.points[8].position_enu_m.east_m, 5.0, 1.0e-9,
        "two-second constant-velocity forecast is incorrect");
    requireNear(constant.fit_rmse_m, 0.0, 1.0e-9,
        "perfect history produced fit error");

    prediction::TrajectoryWorldModel accelerating;
    accelerating.ingest({
        state(3, 2000, 0.0, 0.0),
        state(3, 2250, 0.03125, 0.25),
        state(3, 2500, 0.125, 0.50),
        state(3, 2750, 0.28125, 0.75),
        state(3, 3000, 0.50, 1.00),
    });
    snapshot = accelerating.predict(3000);
    require(snapshot.tracks.size() == 1,
        "accelerating track was not predicted");
    const prediction::TrajectoryTrackPrediction& trend = snapshot.tracks[0];
    requireNear(trend.estimated_acceleration_enu_mps2.east_mps, 1.0, 1.0e-9,
        "acceleration trend estimate is incorrect");
    require(trend.points[8].position_enu_m.east_m > 4.0,
        "history acceleration did not curve the forecast");

    // Duplicates and out-of-order samples must not rewrite history.
    accelerating.ingest(state(3, 3000, 100.0, 100.0));
    accelerating.ingest(state(3, 2999, 100.0, 100.0));
    snapshot = accelerating.predict(3000);
    requireNear(snapshot.tracks[0].points[0].position_enu_m.east_m, 0.5, 1.0e-9,
        "duplicate or out-of-order data rewrote the latest state");

    require(accelerating.predict(3300).tracks.size() == 1,
        "freshness boundary was rejected");
    require(accelerating.predict(3301).tracks.empty(),
        "stale track remained available");
    require(accelerating.predict(2999).tracks.empty(),
        "future-dated track remained available");

    prediction::TrajectoryWorldModelConfig bounded_config;
    bounded_config.maximum_tracks = 1;
    bounded_config.history_capacity = 3;
    prediction::TrajectoryWorldModel bounded(bounded_config);
    for (std::uint64_t index = 0; index < 6; ++index)
        bounded.ingest(state(10, 1000 + index * 100, index * 0.1, 1.0));
    bounded.ingest(state(11, 1500, 0.0, 0.0));
    snapshot = bounded.predict(1500);
    require(snapshot.tracks.size() == 1 &&
            snapshot.tracks[0].uav_id == 10 &&
            snapshot.tracks[0].history_sample_count == 3,
        "bounded history or track limit is incorrect");
    bounded.ingest(state(11, 1801, 0.0, 0.0));
    snapshot = bounded.predict(1801);
    require(snapshot.tracks.size() == 1 && snapshot.tracks[0].uav_id == 11,
        "a stale bounded track prevented a new vehicle from entering");

    core::UavState invalid = state(12, 1500, 0.0, 0.0);
    invalid.position.east_m = std::nan("");
    bounded.ingest(invalid);
    require(bounded.trackedVehicleCount() == 1,
        "invalid numeric state entered the model");

    bool invalid_config_rejected = false;
    try
    {
        prediction::TrajectoryWorldModelConfig invalid_config;
        invalid_config.step_ms = 0;
        prediction::TrajectoryWorldModel invalid_model(invalid_config);
    }
    catch (const std::invalid_argument&)
    {
        invalid_config_rejected = true;
    }
    require(invalid_config_rejected, "invalid configuration was accepted");

    accelerating.reset();
    require(accelerating.trackedVehicleCount() == 0,
        "reset did not clear model state");

    std::cout << "TrajectoryWorldModelTests passed" << std::endl;
    return 0;
}
