#pragma once

#include <cstddef>
#include <memory>

#include "multi_uav/avoidance/IAvoidancePlanner.hpp"
#include "multi_uav/prediction/TrajectoryWorldModel.hpp"

namespace multi_uav
{
namespace avoidance
{

/**
 * Configuration for the reviewed prediction-assistance layer.
 *
 * The wrapped planner remains responsible for the current-state safety
 * constraints. Prediction only selects an earlier lateral preferred velocity;
 * the selected command is always re-solved by that same wrapped planner.
 */
struct PredictionAssistedAvoidanceConfig
{
    prediction::TrajectoryWorldModelConfig world_model;
    double trigger_horizontal_separation_m = 4.5;
    double trigger_vertical_separation_m = 1.0;
    core::TimestampMs minimum_prediction_offset_ms = 500;
    core::TimestampMs maximum_prediction_offset_ms = 4000;
    std::size_t minimum_history_samples = 3;
    core::TimestampMs minimum_history_span_ms = 200;
    double maximum_fit_rmse_m = 1.0;
    double lateral_bias_mps = 1.2;
    double minimum_score_improvement_m = 0.05;
};

struct PredictionAssistedAvoidanceReport
{
    bool model_ready = false;
    bool predicted_conflict = false;
    bool intervention = false;
    std::size_t evaluated_peer_tracks = 0;
    std::size_t predicted_conflicts = 0;
    core::TimestampMs earliest_conflict_offset_ms = 0;
    double baseline_minimum_separation_m = 0.0;
    double selected_minimum_separation_m = 0.0;
};

/**
 * Stateful, transport-neutral assistance around an existing planner.
 *
 * It consumes only the fresh states already admitted to one planning context.
 * If history is insufficient, stale, inconsistent or does not predict a
 * conflict, the returned command is byte-for-byte the wrapped baseline result.
 * It owns no DDS entity and never publishes a command itself.
 */
class PredictionAssistedAvoidancePlanner final : public IAvoidancePlanner
{
public:
    PredictionAssistedAvoidancePlanner(
        IAvoidancePlanner& baseline,
        const PredictionAssistedAvoidanceConfig& config =
            PredictionAssistedAvoidanceConfig());

    PredictionAssistedAvoidancePlanner(
        std::unique_ptr<IAvoidancePlanner> baseline,
        const PredictionAssistedAvoidanceConfig& config =
            PredictionAssistedAvoidanceConfig());

    core::AvoidanceCommand plan(
        const AvoidancePlanningContext& context) override;

    const char* name() const override;

    const PredictionAssistedAvoidanceConfig& config() const;
    const PredictionAssistedAvoidanceReport& lastReport() const;
    const IAvoidancePlanner& baselinePlanner() const;
    void reset();

private:
    static PredictionAssistedAvoidanceConfig validateConfig(
        const PredictionAssistedAvoidanceConfig& config);

    std::unique_ptr<IAvoidancePlanner> owned_baseline_;
    IAvoidancePlanner* baseline_;
    PredictionAssistedAvoidanceConfig config_;
    prediction::TrajectoryWorldModel world_model_;
    PredictionAssistedAvoidanceReport last_report_;
};

} // namespace avoidance
} // namespace multi_uav
