#include "multi_uav/prediction/TrajectoryWorldModel.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace multi_uav
{
namespace prediction
{
namespace
{

bool finitePosition(const core::Position3D& value)
{
    return std::isfinite(value.east_m) &&
        std::isfinite(value.north_m) &&
        std::isfinite(value.up_m);
}

bool finiteVelocity(const core::Velocity3D& value)
{
    return std::isfinite(value.east_mps) &&
        std::isfinite(value.north_mps) &&
        std::isfinite(value.up_mps);
}

bool validState(const core::UavState& state)
{
    const double position_limit = 1000000.0;
    const double velocity_limit = 1000.0;
    return state.uav_id != 0 && state.timestamp_ms != 0 &&
        finitePosition(state.position) && finiteVelocity(state.velocity) &&
        std::fabs(state.position.east_m) <= position_limit &&
        std::fabs(state.position.north_m) <= position_limit &&
        std::fabs(state.position.up_m) <= position_limit &&
        std::fabs(state.velocity.east_mps) <= velocity_limit &&
        std::fabs(state.velocity.north_mps) <= velocity_limit &&
        std::fabs(state.velocity.up_mps) <= velocity_limit;
}

double positionAxis(const core::Position3D& value, int axis)
{
    if (axis == 0) return value.east_m;
    if (axis == 1) return value.north_m;
    return value.up_m;
}

double velocityAxis(const core::Velocity3D& value, int axis)
{
    if (axis == 0) return value.east_mps;
    if (axis == 1) return value.north_mps;
    return value.up_mps;
}

void setVelocityAxis(core::Velocity3D& value, int axis, double component)
{
    if (axis == 0) value.east_mps = component;
    else if (axis == 1) value.north_mps = component;
    else value.up_mps = component;
}

void setPositionAxis(core::Position3D& value, int axis, double component)
{
    if (axis == 0) value.east_m = component;
    else if (axis == 1) value.north_m = component;
    else value.up_m = component;
}

struct LinearFit
{
    double intercept = 0.0;
    double slope = 0.0;
};

template <typename Value>
LinearFit fitAxis(
    const std::deque<core::UavState>& history,
    core::TimestampMs reference_ms,
    int axis,
    Value value)
{
    LinearFit fit;
    if (history.empty()) return fit;

    double sum_t = 0.0;
    double sum_y = 0.0;
    for (const auto& sample : history)
    {
        const double t = -static_cast<double>(reference_ms - sample.timestamp_ms)
            / 1000.0;
        sum_t += t;
        sum_y += value(sample, axis);
    }
    const double count = static_cast<double>(history.size());
    const double mean_t = sum_t / count;
    const double mean_y = sum_y / count;
    double numerator = 0.0;
    double denominator = 0.0;
    for (const auto& sample : history)
    {
        const double t = -static_cast<double>(reference_ms - sample.timestamp_ms)
            / 1000.0;
        numerator += (t - mean_t) * (value(sample, axis) - mean_y);
        denominator += (t - mean_t) * (t - mean_t);
    }
    fit.slope = denominator > 1.0e-9 ? numerator / denominator : 0.0;
    fit.intercept = mean_y - fit.slope * mean_t;
    return fit;
}

double statePositionAxis(const core::UavState& state, int axis)
{
    return positionAxis(state.position, axis);
}

double stateVelocityAxis(const core::UavState& state, int axis)
{
    return velocityAxis(state.velocity, axis);
}

void clampAcceleration(core::Velocity3D& acceleration, double maximum)
{
    const double magnitude = std::sqrt(
        acceleration.east_mps * acceleration.east_mps +
        acceleration.north_mps * acceleration.north_mps +
        acceleration.up_mps * acceleration.up_mps);
    if (magnitude <= maximum || magnitude <= 1.0e-12) return;
    const double scale = maximum / magnitude;
    acceleration.east_mps *= scale;
    acceleration.north_mps *= scale;
    acceleration.up_mps *= scale;
}

TrajectoryTrackPrediction predictTrack(
    const std::deque<core::UavState>& history,
    const TrajectoryWorldModelConfig& config)
{
    const core::UavState& latest = history.back();
    TrajectoryTrackPrediction result;
    result.uav_id = latest.uav_id;
    result.source_timestamp_ms = latest.timestamp_ms;
    result.history_sample_count = history.size();
    result.history_span_ms = history.size() > 1
        ? latest.timestamp_ms - history.front().timestamp_ms
        : 0;
    result.estimated_velocity_enu_mps = latest.velocity;

    core::Position3D fitted_position_at_latest = latest.position;
    if (history.size() >= 2 &&
        result.history_span_ms >= config.minimum_trend_span_ms)
    {
        for (int axis = 0; axis < 3; ++axis)
        {
            const LinearFit position_fit = fitAxis(
                history, latest.timestamp_ms, axis, statePositionAxis);
            const LinearFit velocity_fit = fitAxis(
                history, latest.timestamp_ms, axis, stateVelocityAxis);
            // Position history damps noisy telemetry velocity, while the latest
            // measured velocity keeps the estimate responsive after a manoeuvre.
            const double estimated_velocity =
                0.25 * position_fit.slope +
                0.45 * velocity_fit.intercept +
                0.30 * velocityAxis(latest.velocity, axis);
            setVelocityAxis(
                result.estimated_velocity_enu_mps, axis, estimated_velocity);
            setPositionAxis(
                fitted_position_at_latest, axis, position_fit.intercept);
            if (history.size() >= 3)
            {
                setVelocityAxis(
                    result.estimated_acceleration_enu_mps2,
                    axis,
                    velocity_fit.slope);
            }
        }
        clampAcceleration(
            result.estimated_acceleration_enu_mps2,
            config.maximum_acceleration_mps2);

        double squared_error_sum = 0.0;
        for (const auto& sample : history)
        {
            const double t = -static_cast<double>(
                latest.timestamp_ms - sample.timestamp_ms) / 1000.0;
            double sample_squared_error = 0.0;
            for (int axis = 0; axis < 3; ++axis)
            {
                const LinearFit position_fit = fitAxis(
                    history, latest.timestamp_ms, axis, statePositionAxis);
                const double error = positionAxis(sample.position, axis) -
                    (position_fit.intercept + position_fit.slope * t);
                sample_squared_error += error * error;
            }
            squared_error_sum += sample_squared_error;
        }
        result.fit_rmse_m = std::sqrt(
            squared_error_sum / static_cast<double>(history.size()));
    }

    const std::size_t point_count = static_cast<std::size_t>(
        config.horizon_ms / config.step_ms) + 1;
    result.points.reserve(point_count);
    for (std::size_t index = 0; index < point_count; ++index)
    {
        TrajectoryPredictionPoint point;
        point.offset_ms = static_cast<core::TimestampMs>(index) * config.step_ms;
        const double seconds = static_cast<double>(point.offset_ms) / 1000.0;
        point.position_enu_m.east_m = latest.position.east_m +
            result.estimated_velocity_enu_mps.east_mps * seconds +
            0.5 * result.estimated_acceleration_enu_mps2.east_mps *
                seconds * seconds;
        point.position_enu_m.north_m = latest.position.north_m +
            result.estimated_velocity_enu_mps.north_mps * seconds +
            0.5 * result.estimated_acceleration_enu_mps2.north_mps *
                seconds * seconds;
        point.position_enu_m.up_m = latest.position.up_m +
            result.estimated_velocity_enu_mps.up_mps * seconds +
            0.5 * result.estimated_acceleration_enu_mps2.up_mps *
                seconds * seconds;
        result.points.push_back(point);
    }
    return result;
}

} // namespace

TrajectoryWorldModel::TrajectoryWorldModel(
    const TrajectoryWorldModelConfig& config)
    : config_(config)
{
    if (config_.maximum_tracks == 0 || config_.maximum_tracks > 16 ||
        config_.history_capacity < 2 || config_.history_capacity > 1024 ||
        config_.history_window_ms == 0 || config_.stale_after_ms == 0 ||
        config_.minimum_trend_span_ms > config_.history_window_ms ||
        config_.horizon_ms < 2000 || config_.horizon_ms > 10000 ||
        config_.step_ms < 20 || config_.step_ms > config_.horizon_ms ||
        config_.horizon_ms % config_.step_ms != 0 ||
        !std::isfinite(config_.maximum_acceleration_mps2) ||
        config_.maximum_acceleration_mps2 <= 0.0)
    {
        throw std::invalid_argument("invalid trajectory world model configuration");
    }
}

void TrajectoryWorldModel::ingest(const core::UavState& state)
{
    if (!validState(state)) return;
    auto found = histories_.find(state.uav_id);
    if (found == histories_.end())
    {
        if (histories_.size() >= config_.maximum_tracks)
        {
            auto oldest = histories_.end();
            for (auto candidate = histories_.begin();
                 candidate != histories_.end(); ++candidate)
            {
                if (candidate->second.empty()) continue;
                if (oldest == histories_.end() ||
                    candidate->second.back().timestamp_ms <
                        oldest->second.back().timestamp_ms)
                    oldest = candidate;
            }
            if (oldest == histories_.end() ||
                state.timestamp_ms <= oldest->second.back().timestamp_ms ||
                state.timestamp_ms - oldest->second.back().timestamp_ms <=
                    config_.stale_after_ms)
                return;
            histories_.erase(oldest);
        }
        found = histories_.insert(std::make_pair(state.uav_id, History())).first;
    }
    History& history = found->second;
    if (!history.empty() && state.timestamp_ms <= history.back().timestamp_ms)
        return;
    history.push_back(state);
    while (history.size() > config_.history_capacity)
        history.pop_front();
    while (!history.empty() &&
        state.timestamp_ms - history.front().timestamp_ms >
            config_.history_window_ms)
        history.pop_front();
}

void TrajectoryWorldModel::ingest(const std::vector<core::UavState>& states)
{
    for (const auto& state : states) ingest(state);
}

TrajectoryWorldModelSnapshot TrajectoryWorldModel::predict(
    core::TimestampMs now_ms) const
{
    TrajectoryWorldModelSnapshot snapshot;
    snapshot.generated_at_ms = now_ms;
    snapshot.history_window_ms = config_.history_window_ms;
    snapshot.horizon_ms = config_.horizon_ms;
    snapshot.step_ms = config_.step_ms;
    for (const auto& entry : histories_)
    {
        if (entry.second.empty()) continue;
        const core::TimestampMs latest_ms = entry.second.back().timestamp_ms;
        if (latest_ms > now_ms || now_ms - latest_ms > config_.stale_after_ms)
            continue;
        snapshot.tracks.push_back(predictTrack(entry.second, config_));
    }
    return snapshot;
}

void TrajectoryWorldModel::reset()
{
    histories_.clear();
}

std::size_t TrajectoryWorldModel::trackedVehicleCount() const
{
    return histories_.size();
}

} // namespace prediction
} // namespace multi_uav
