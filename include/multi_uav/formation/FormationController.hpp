#pragma once
#include "multi_uav/core/FormationCommand.hpp"

namespace multi_uav { namespace formation {
enum class FormationShape { TRIANGLE, LINE, COLUMN };
// follower_index starts at 0. TRIANGLE alternates left/right behind the leader;
// LINE alternates north/south; COLUMN follows to the west. Minimum spacing 0.5m.
core::Position3D formationOffset(FormationShape shape, unsigned follower_index, double spacing_m);
struct FormationControllerConfig {
    core::UavId follower_id = 0;
    core::UavId leader_id = 0;
    double position_gain = 0.9;
    double max_speed_mps = 3.0;
    core::TimestampMs max_state_age_ms = 300;
};
enum class FormationTrackingStatus { WAITING, DISABLED, COMMAND_EXPIRED, INVALID_SELF,
    LEADER_UNAVAILABLE, CLOCK_ROLLBACK, TRACKING, INVALID_RESULT };
struct FormationControlResult {
    FormationTrackingStatus status = FormationTrackingStatus::WAITING;
    core::Position3D target;
    core::Velocity3D preferred_velocity;
    double error_m = 0.0;
    bool tracking() const { return status == FormationTrackingStatus::TRACKING; }
};
// Pure preferred-velocity generator. Never arms, changes mission state or bypasses avoidance.
class FormationController {
public:
    explicit FormationController(const FormationControllerConfig& config);
    bool acceptCommand(const core::FormationCommand& command, core::TimestampMs now);
    FormationControlResult update(const core::UavState& self, const core::UavState* leader,
                                 core::TimestampMs now);
    // Explicit session reset only; normal ticks retain dedup and expired/disabled state.
    void reset();
private:
    bool advanceClock(core::TimestampMs now);
    FormationControllerConfig config_;
    core::FormationCommand command_;
    bool has_command_ = false;
    bool has_time_ = false;
    core::TimestampMs last_now_ = 0;
    std::uint64_t last_sequence_ = 0;
    core::TimestampMs last_timestamp_ = 0;
};
}} // namespace multi_uav::formation
