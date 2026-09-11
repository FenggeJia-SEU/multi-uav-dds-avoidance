#include "multi_uav/avoidance/PredictionAssistedAvoidancePlanner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace multi_uav
{
namespace avoidance
{
namespace
{

struct ForecastRisk
{
    const prediction::TrajectoryTrackPrediction* peer = nullptr;
    core::TimestampMs first_offset_ms = 0;
};

double horizontalSpeed(const core::Velocity3D& value)
{
    return std::sqrt(value.east_mps * value.east_mps +
        value.north_mps * value.north_mps);
}

double horizontalDistance(
    const core::Position3D& first,
    const core::Position3D& second)
{
    const double east = first.east_m - second.east_m;
    const double north = first.north_m - second.north_m;
    return std::sqrt(east * east + north * north);
}

const prediction::TrajectoryTrackPrediction* findTrack(
    const prediction::TrajectoryWorldModelSnapshot& snapshot,
    core::UavId id)
{
    for (const auto& track : snapshot.tracks)
        if (track.uav_id == id) return &track;
    return nullptr;
}

const prediction::TrajectoryPredictionPoint* findPoint(
    const prediction::TrajectoryTrackPrediction& track,
    core::TimestampMs offset_ms)
{
    for (const auto& point : track.points)
        if (point.offset_ms == offset_ms) return &point;
    return nullptr;
}

bool usableTrack(
    const prediction::TrajectoryTrackPrediction& track,
    const PredictionAssistedAvoidanceConfig& config)
{
    return track.history_sample_count >= config.minimum_history_samples &&
        track.history_span_ms >= config.minimum_history_span_ms &&
        std::isfinite(track.fit_rmse_m) &&
        track.fit_rmse_m <= config.maximum_fit_rmse_m;
}

double predictedMinimumSeparation(
    const AvoidancePlanningContext& context,
    const core::AvoidanceCommand& command,
    const std::vector<ForecastRisk>& risks,
    const PredictionAssistedAvoidanceConfig& config)
{
    double minimum = std::numeric_limits<double>::infinity();
    for (const auto& risk : risks)
    {
        for (const auto& point : risk.peer->points)
        {
            if (point.offset_ms < config.minimum_prediction_offset_ms ||
                point.offset_ms > config.maximum_prediction_offset_ms)
                continue;
            const double seconds =
                static_cast<double>(point.offset_ms) / 1000.0;
            core::Position3D self = context.self_state.position;
            self.east_m += command.desired_velocity.east_mps * seconds;
            self.north_m += command.desired_velocity.north_mps * seconds;
            self.up_m += command.desired_velocity.up_mps * seconds;
            if (std::fabs(self.up_m - point.position_enu_m.up_m) >
                config.trigger_vertical_separation_m)
                continue;
            minimum = std::min(
                minimum,
                horizontalDistance(self, point.position_enu_m));
        }
    }
    return std::isfinite(minimum) ? minimum :
        std::numeric_limits<double>::max();
}

double forwardProgress(
    const core::Velocity3D& preferred,
    const core::AvoidanceCommand& command)
{
    const double magnitude = horizontalSpeed(preferred);
    if (magnitude <= 1.0e-9) return 0.0;
    return (preferred.east_mps * command.desired_velocity.east_mps +
        preferred.north_mps * command.desired_velocity.north_mps) /
        magnitude;
}

bool betterCandidate(
    double score,
    double progress,
    double best_score,
    double best_progress,
    double minimum_improvement)
{
    if (score > best_score + minimum_improvement) return true;
    return std::fabs(score - best_score) <= minimum_improvement &&
        progress > best_progress + 1.0e-9;
}

} // namespace

PredictionAssistedAvoidanceConfig
PredictionAssistedAvoidancePlanner::validateConfig(
    const PredictionAssistedAvoidanceConfig& config)
{
    if (!std::isfinite(config.trigger_horizontal_separation_m) ||
        !std::isfinite(config.trigger_vertical_separation_m) ||
        !std::isfinite(config.maximum_fit_rmse_m) ||
        !std::isfinite(config.lateral_bias_mps) ||
        !std::isfinite(config.minimum_score_improvement_m) ||
        config.trigger_horizontal_separation_m <= 0.0 ||
        config.trigger_vertical_separation_m <= 0.0 ||
        config.minimum_prediction_offset_ms == 0 ||
        config.maximum_prediction_offset_ms <
            config.minimum_prediction_offset_ms ||
        config.maximum_prediction_offset_ms > config.world_model.horizon_ms ||
        config.minimum_history_samples < 2 ||
        config.minimum_history_samples > config.world_model.history_capacity ||
        config.minimum_history_span_ms <
            config.world_model.minimum_trend_span_ms ||
        config.minimum_history_span_ms > config.world_model.history_window_ms ||
        config.maximum_fit_rmse_m < 0.0 ||
        config.lateral_bias_mps <= 0.0 ||
        config.minimum_score_improvement_m < 0.0)
        throw std::invalid_argument(
            "invalid prediction-assisted avoidance configuration");
    return config;
}

PredictionAssistedAvoidancePlanner::PredictionAssistedAvoidancePlanner(
    IAvoidancePlanner& baseline,
    const PredictionAssistedAvoidanceConfig& config)
    : baseline_(&baseline),
      config_(validateConfig(config)),
      world_model_(config_.world_model)
{
}

PredictionAssistedAvoidancePlanner::PredictionAssistedAvoidancePlanner(
    std::unique_ptr<IAvoidancePlanner> baseline,
    const PredictionAssistedAvoidanceConfig& config)
    : owned_baseline_(std::move(baseline)),
      baseline_(owned_baseline_.get()),
      config_(validateConfig(config)),
      world_model_(config_.world_model)
{
    if (!baseline_)
        throw std::invalid_argument("prediction baseline planner is null");
}

core::AvoidanceCommand PredictionAssistedAvoidancePlanner::plan(
    const AvoidancePlanningContext& context)
{
    if (!baseline_)
        throw std::logic_error("prediction baseline planner is unavailable");
    last_report_ = PredictionAssistedAvoidanceReport();
    const core::AvoidanceCommand baseline_command = baseline_->plan(context);

    world_model_.ingest(context.self_state);
    for (const auto& neighbor : context.neighbors)
        world_model_.ingest(neighbor.state);
    const prediction::TrajectoryWorldModelSnapshot snapshot =
        world_model_.predict(context.now_ms);
    const prediction::TrajectoryTrackPrediction* self =
        findTrack(snapshot, context.self_state.uav_id);
    if (!self || !usableTrack(*self, config_)) return baseline_command;

    std::vector<ForecastRisk> risks;
    for (const auto& neighbor : context.neighbors)
    {
        const prediction::TrajectoryTrackPrediction* peer =
            findTrack(snapshot, neighbor.state.uav_id);
        if (!peer || !usableTrack(*peer, config_)) continue;
        ++last_report_.evaluated_peer_tracks;
        core::TimestampMs first_offset = 0;
        for (const auto& self_point : self->points)
        {
            if (self_point.offset_ms < config_.minimum_prediction_offset_ms ||
                self_point.offset_ms > config_.maximum_prediction_offset_ms)
                continue;
            const prediction::TrajectoryPredictionPoint* peer_point =
                findPoint(*peer, self_point.offset_ms);
            if (!peer_point) continue;
            if (std::fabs(self_point.position_enu_m.up_m -
                    peer_point->position_enu_m.up_m) <=
                    config_.trigger_vertical_separation_m &&
                horizontalDistance(
                    self_point.position_enu_m,
                    peer_point->position_enu_m) <=
                    config_.trigger_horizontal_separation_m)
            {
                first_offset = self_point.offset_ms;
                break;
            }
        }
        if (first_offset != 0)
        {
            ForecastRisk risk;
            risk.peer = peer;
            risk.first_offset_ms = first_offset;
            risks.push_back(risk);
            if (last_report_.earliest_conflict_offset_ms == 0 ||
                first_offset < last_report_.earliest_conflict_offset_ms)
                last_report_.earliest_conflict_offset_ms = first_offset;
        }
    }
    last_report_.model_ready = last_report_.evaluated_peer_tracks > 0;
    last_report_.predicted_conflicts = risks.size();
    last_report_.predicted_conflict = !risks.empty();
    if (risks.empty() || horizontalSpeed(context.preferred_velocity) <= 1.0e-9)
        return baseline_command;

    const double speed = horizontalSpeed(context.preferred_velocity);
    const double left_east = -context.preferred_velocity.north_mps / speed;
    const double left_north = context.preferred_velocity.east_mps / speed;
    const double urgency = std::max(0.25, 1.0 -
        static_cast<double>(last_report_.earliest_conflict_offset_ms) /
        static_cast<double>(config_.maximum_prediction_offset_ms));
    const double bias = config_.lateral_bias_mps * urgency;

    core::AvoidanceCommand selected = baseline_command;
    double selected_score = predictedMinimumSeparation(
        context, selected, risks, config_);
    double selected_progress = forwardProgress(
        context.preferred_velocity, selected);
    last_report_.baseline_minimum_separation_m = selected_score;

    for (int side = 1; side >= -1; side -= 2)
    {
        AvoidancePlanningContext candidate_context = context;
        candidate_context.preferred_velocity.east_mps +=
            static_cast<double>(side) * left_east * bias;
        candidate_context.preferred_velocity.north_mps +=
            static_cast<double>(side) * left_north * bias;
        const core::AvoidanceCommand candidate = baseline_->plan(candidate_context);
        const double score = predictedMinimumSeparation(
            context, candidate, risks, config_);
        const double progress = forwardProgress(
            context.preferred_velocity, candidate);
        if (betterCandidate(
                score, progress, selected_score, selected_progress,
                config_.minimum_score_improvement_m))
        {
            selected = candidate;
            selected_score = score;
            selected_progress = progress;
        }
    }
    last_report_.selected_minimum_separation_m = selected_score;
    last_report_.intervention =
        std::fabs(selected.desired_velocity.east_mps -
            baseline_command.desired_velocity.east_mps) > 1.0e-9 ||
        std::fabs(selected.desired_velocity.north_mps -
            baseline_command.desired_velocity.north_mps) > 1.0e-9 ||
        std::fabs(selected.desired_velocity.up_mps -
            baseline_command.desired_velocity.up_mps) > 1.0e-9;
    if (last_report_.intervention) selected.active = true;
    return selected;
}

const char* PredictionAssistedAvoidancePlanner::name() const
{
    return "PredictionAssistedORCA";
}

const PredictionAssistedAvoidanceConfig&
PredictionAssistedAvoidancePlanner::config() const
{
    return config_;
}

const PredictionAssistedAvoidanceReport&
PredictionAssistedAvoidancePlanner::lastReport() const
{
    return last_report_;
}

const IAvoidancePlanner&
PredictionAssistedAvoidancePlanner::baselinePlanner() const
{
    if (!baseline_)
        throw std::logic_error("prediction baseline planner is unavailable");
    return *baseline_;
}

void PredictionAssistedAvoidancePlanner::reset()
{
    world_model_.reset();
    last_report_ = PredictionAssistedAvoidanceReport();
}

} // namespace avoidance
} // namespace multi_uav
