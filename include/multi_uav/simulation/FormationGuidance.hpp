#pragma once

#include <string>
#include <vector>
#include "multi_uav/core/Types.hpp"
#include "multi_uav/formation/FormationAvoidanceCoordinator.hpp"

namespace multi_uav { namespace simulation {

// Software experiment only. Slot 0 is the leader flight-path target. Follower
// slots are replaced each tick with targets derived from measured leader state.
// The script advances by 100 ms only when the entire fleet has fresh DDS state.
struct FormationReference {
    std::string shape = "TRIANGLE";
    bool transitioning = false;
    core::Position3D anchor;
    std::vector<core::Position3D> slots;
    std::vector<core::Velocity3D> velocities;
};
bool isFormationScenario(const std::string& scenario);
FormationReference formationReference(const std::string& scenario, core::TimestampMs script_ms);
core::Velocity3D formationPreferredVelocity(const core::UavState& state,
    const core::Position3D& target, const core::Velocity3D& feed_forward);

// Error is sampled against the current reference using controller DDS samples.
// Missing data clears instantaneous errors and resets the stable dwell timer.
class FormationObserver {
public:
    void observe(const FormationReference& reference, const std::vector<core::UavState>& states,
                 bool complete, bool avoidance_intervention, core::TimestampMs now);
    std::string json(const FormationReference& reference,
        core::TimestampMs script_ms,
        const std::vector<formation::FormationAvoidanceResult>& fusion_results) const;
    bool available() const { return available_; }
    double maxError() const { return maximum_; }
    unsigned recoveryCount() const { return recoveries_; }
private:
    bool available_ = false, intervention_ = false, recovering_ = false, dwelling_ = false;
    core::TimestampMs recovery_start_ = 0, stable_start_ = 0, last_recovery_ = 0;
    unsigned recoveries_ = 0;
    std::uint64_t samples_ = 0;
    double squared_sum_ = 0, peak_ = 0, rms_ = 0, maximum_ = 0;
    std::vector<double> errors_;
    std::string state_ = "WAITING";
};

}} // namespace multi_uav::simulation
