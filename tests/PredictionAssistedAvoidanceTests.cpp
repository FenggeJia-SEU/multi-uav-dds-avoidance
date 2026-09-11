#include "multi_uav/avoidance/PredictionAssistedAvoidancePlanner.hpp"

#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <utility>

namespace
{
namespace avoidance = multi_uav::avoidance;
namespace core = multi_uav::core;

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

class PassThroughPlanner final : public avoidance::IAvoidancePlanner
{
public:
    core::AvoidanceCommand plan(
        const avoidance::AvoidancePlanningContext& context) override
    {
        ++calls;
        core::AvoidanceCommand command;
        command.uav_id = context.self_state.uav_id;
        command.timestamp_ms = context.now_ms;
        command.desired_velocity = context.preferred_velocity;
        return command;
    }

    const char* name() const override { return "PassThrough"; }
    unsigned calls = 0;
};

core::UavState state(
    core::UavId id,
    core::TimestampMs timestamp,
    double east,
    double north,
    double velocity_east,
    double velocity_north,
    double up = 5.0)
{
    core::UavState result;
    result.uav_id = id;
    result.timestamp_ms = timestamp;
    result.position.east_m = east;
    result.position.north_m = north;
    result.position.up_m = up;
    result.velocity.east_mps = velocity_east;
    result.velocity.north_mps = velocity_north;
    return result;
}

avoidance::AvoidancePlanningContext context(
    core::TimestampMs timestamp,
    double self_east,
    double peer_east,
    double peer_up = 5.0)
{
    avoidance::AvoidancePlanningContext result;
    result.now_ms = timestamp;
    result.self_state = state(1, timestamp, self_east, 0.0, 1.0, 0.0);
    result.preferred_velocity.east_mps = 1.0;
    avoidance::NeighborAvoidanceInput neighbor;
    neighbor.state = state(2, timestamp, peer_east, 0.0, -1.0, 0.0, peer_up);
    neighbor.communication.available = true;
    result.neighbors.push_back(neighbor);
    return result;
}

bool sameCommand(
    const core::AvoidanceCommand& first,
    const core::AvoidanceCommand& second)
{
    return first.uav_id == second.uav_id &&
        first.timestamp_ms == second.timestamp_ms &&
        first.active == second.active &&
        first.desired_velocity.east_mps == second.desired_velocity.east_mps &&
        first.desired_velocity.north_mps == second.desired_velocity.north_mps &&
        first.desired_velocity.up_mps == second.desired_velocity.up_mps;
}

} // namespace

int main()
{
    try
    {
        PassThroughPlanner baseline;
        avoidance::PredictionAssistedAvoidancePlanner planner(baseline);
        const avoidance::AvoidancePlanningContext first_context =
            context(1000, -5.0, 5.0);
        const core::AvoidanceCommand expected = baseline.plan(first_context);
        const core::AvoidanceCommand first = planner.plan(first_context);
        require(sameCommand(first, expected),
            "insufficient history changed the baseline command");
        require(!planner.lastReport().model_ready &&
                !planner.lastReport().intervention,
            "insufficient history was reported as ready");

        planner.plan(context(1100, -4.9, 4.9));
        const core::AvoidanceCommand assisted =
            planner.plan(context(1200, -4.8, 4.8));
        const avoidance::PredictionAssistedAvoidanceReport report =
            planner.lastReport();
        require(report.model_ready && report.predicted_conflict,
            "history-backed conflict was not predicted");
        require(report.evaluated_peer_tracks == 1 &&
                report.predicted_conflicts == 1,
            "prediction evidence counts are incorrect");
        require(report.earliest_conflict_offset_ms >= 500 &&
                report.earliest_conflict_offset_ms <= 4000,
            "prediction lead time is outside the reviewed window");
        require(report.intervention && assisted.active,
            "prediction did not select an early intervention");
        require(std::fabs(assisted.desired_velocity.north_mps) > 0.1,
            "prediction did not add a horizontal lateral preference");
        require(std::fabs(assisted.desired_velocity.up_mps) < 1.0e-12,
            "prediction assistance changed altitude");
        require(report.selected_minimum_separation_m >
                report.baseline_minimum_separation_m,
            "selected command did not improve forecast separation");

        PassThroughPlanner vertically_separated_baseline;
        avoidance::PredictionAssistedAvoidancePlanner vertically_separated(
            vertically_separated_baseline);
        core::AvoidanceCommand vertical_result;
        for (core::TimestampMs now = 1000; now <= 1200; now += 100)
            vertical_result = vertically_separated.plan(
                context(now, -5.0 + (now - 1000) / 1000.0,
                    5.0 - (now - 1000) / 1000.0, 20.0));
        require(vertically_separated.lastReport().model_ready &&
                !vertically_separated.lastReport().predicted_conflict &&
                !vertically_separated.lastReport().intervention,
            "vertically separated track triggered horizontal assistance");
        require(std::fabs(vertical_result.desired_velocity.north_mps) < 1.0e-12,
            "non-conflict changed the baseline command");

        planner.reset();
        require(!planner.lastReport().model_ready,
            "reset retained prediction evidence");
        const core::AvoidanceCommand after_reset =
            planner.plan(context(2000, -5.0, 5.0));
        require(std::fabs(after_reset.desired_velocity.north_mps) < 1.0e-12,
            "reset retained motion history");

        bool rejected = false;
        try
        {
            avoidance::PredictionAssistedAvoidanceConfig invalid;
            invalid.maximum_prediction_offset_ms =
                invalid.world_model.horizon_ms + 1;
            avoidance::PredictionAssistedAvoidancePlanner invalid_planner(
                baseline, invalid);
        }
        catch (const std::invalid_argument&)
        {
            rejected = true;
        }
        require(rejected, "invalid prediction configuration was accepted");

        rejected = false;
        try
        {
            std::unique_ptr<avoidance::IAvoidancePlanner> empty;
            avoidance::PredictionAssistedAvoidancePlanner invalid_planner(
                std::move(empty));
        }
        catch (const std::invalid_argument&)
        {
            rejected = true;
        }
        require(rejected, "null owned baseline was accepted");

        std::cout << "Prediction-assisted avoidance tests passed." << std::endl;
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "[FAIL] " << error.what() << std::endl;
        return 1;
    }
}
