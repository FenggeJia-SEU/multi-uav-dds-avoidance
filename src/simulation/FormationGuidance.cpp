#include "multi_uav/simulation/FormationGuidance.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace multi_uav { namespace simulation {
namespace {
core::Position3D point(double e, double n, double u = 5.0) {
    core::Position3D p; p.east_m = e; p.north_m = n; p.up_m = u; return p;
}
double norm(double e, double n, double u) { return std::sqrt(e*e+n*n+u*u); }
void vectorJson(std::ostream& out, const core::Position3D& p) {
    out << "{\"east\":" << p.east_m << ",\"north\":" << p.north_m << ",\"up\":" << p.up_m << '}';
}
}
bool isFormationScenario(const std::string& scenario) {
    return scenario == "formation-switch" || scenario == "formation-recovery";
}

FormationReference formationReference(const std::string& scenario, core::TimestampMs script_ms) {
    if (!isFormationScenario(scenario)) throw std::invalid_argument("not a formation scenario");
    FormationReference f;
    const double t = std::min(35.0, script_ms / 1000.0);
    f.anchor = point(-14.0 + 0.8*t, 0.0);
    std::vector<core::Position3D> from = {point(0,0,0), point(-5,5,0), point(-5,-5,0)};
    std::vector<core::Position3D> to = from;
    double blend = 0, derivative = 0;
    if (scenario == "formation-switch" && t >= 8) {
        f.shape = "LINE";
        to = {point(0,0,0), point(0,6,0), point(0,-6,0)};
        double start = 8;
        if (t >= 20) {
            f.shape = "COLUMN"; start = 20; from = to;
            to = {point(0,0,0), point(-6,0,0), point(-12,0,0)};
        }
        const double s = std::min(1.0, (t-start)/6.0);
        // Smoothstep: bounded, continuous position and velocity, no teleport.
        blend = s*s*(3-2*s); derivative = 6*s*(1-s)/6.0;
        f.transitioning = s < 1;
    }
    for (std::size_t i=0; i<3; ++i) {
        const double de = to[i].east_m-from[i].east_m, dn = to[i].north_m-from[i].north_m;
        f.slots.push_back(point(f.anchor.east_m+from[i].east_m+blend*de, from[i].north_m+blend*dn));
        core::Velocity3D v;
        v.east_mps = (script_ms < 35000 ? 0.8 : 0.0)+derivative*de;
        v.north_mps = derivative*dn;
        f.velocities.push_back(v);
    }
    return f;
}

core::Velocity3D formationPreferredVelocity(const core::UavState& s,
    const core::Position3D& target, const core::Velocity3D& ff) {
    core::Velocity3D v;
    v.east_mps = ff.east_mps+0.9*(target.east_m-s.position.east_m);
    v.north_mps = ff.north_mps+0.9*(target.north_m-s.position.north_m);
    v.up_mps = ff.up_mps+0.9*(target.up_m-s.position.up_m);
    const double scale = std::max(1.0, norm(v.east_mps,v.north_mps,v.up_mps)/3.0);
    v.east_mps /= scale; v.north_mps /= scale; v.up_mps /= scale;
    return v;
}

void FormationObserver::observe(const FormationReference& f, const std::vector<core::UavState>& states,
    bool complete, bool intervention, core::TimestampMs now) {
    available_ = complete && states.size() >= 3;
    intervention_ = available_ && intervention;
    errors_.clear(); rms_ = maximum_ = 0;
    if (!available_) { state_ = "HOLDING"; dwelling_ = false; return; }
    double squared = 0;
    for (std::size_t i=0; i<3; ++i) {
        const auto& p = states[i].position;
        const auto& q = f.slots[i];
        const double error = norm(p.east_m-q.east_m,p.north_m-q.north_m,p.up_m-q.up_m);
        errors_.push_back(error); squared += error*error; maximum_ = std::max(maximum_, error);
    }
    rms_ = std::sqrt(squared/3); squared_sum_ += squared; samples_ += 3;
    peak_ = std::max(peak_, maximum_);
    if (intervention_) { recovering_ = true; recovery_start_ = now; dwelling_ = false; }
    const bool stable = !intervention_ && !f.transitioning && maximum_ <= 0.5;
    if (!stable) dwelling_ = false;
    else if (!dwelling_) { dwelling_ = true; stable_start_ = now; }
    if (recovering_ && dwelling_ && now-stable_start_ >= 2000) {
        last_recovery_ = now-recovery_start_; ++recoveries_; recovering_ = false;
    }
    state_ = intervention_ ? "AVOIDING" : f.transitioning ? "SWITCHING" : recovering_ ? "RECOVERING"
        : stable ? "STABLE" : "TRACKING";
}

std::string FormationObserver::json(const FormationReference& f,
        core::TimestampMs script_ms,
        const std::vector<formation::FormationAvoidanceResult>& fusion) const {
    std::ostringstream out; out.imbue(std::locale::classic()); out << std::setprecision(12);
    out << "{\"version\":2,\"control_source\":\"MEASURED_LEADER\",\"leader_uav_id\":64001"
        << ",\"script_time_ms\":" << script_ms << ",\"shape\":\"" << f.shape
        << "\",\"transitioning\":" << (f.transitioning ? "true" : "false")
        << ",\"tracking_state\":\"" << state_ << "\",\"available\":" << (available_ ? "true" : "false")
        << ",\"avoidance_intervention\":" << (intervention_ ? "true" : "false")
        << ",\"reference_enu_m\":"; vectorJson(out, f.anchor);
    out << ",\"slots\":[";
    for (std::size_t i=0; i<3; ++i) {
        if (i) out << ',';
        const formation::FormationAvoidanceResult empty;
        const auto& member = fusion.size() == 3 ? fusion[i] : empty;
        out << "{\"uav_id\":" << 64001+i
            << ",\"role\":\"" << (i == 0 ? "LEADER" : "FOLLOWER")
            << "\",\"fusion_state\":\"" << formation::formationAvoidanceModeName(member.mode)
            << "\",\"command_available\":" << (member.has_command ? "true" : "false")
            << ",\"avoidance_intervention\":" << (member.avoidance_intervention ? "true" : "false")
            << ",\"target_enu_m\":"; vectorJson(out, f.slots[i]);
        out << ",\"error_m\":";
        if (available_) out << errors_[i]; else out << "null";
        out << '}';
    }
    out << "],\"rms_error_m\":"; if (available_) out << rms_; else out << "null";
    out << ",\"max_error_m\":"; if (available_) out << maximum_; else out << "null";
    out << ",\"sample_count\":" << samples_ << ",\"overall_rms_m\":";
    if (samples_) out << std::sqrt(squared_sum_/samples_); else out << "null";
    out << ",\"peak_error_m\":"; if (samples_) out << peak_; else out << "null";
    out << ",\"recovery_count\":" << recoveries_ << ",\"last_recovery_ms\":";
    if (recoveries_) out << last_recovery_; else out << "null";
    out << ",\"recovery_pending\":" << (recovering_ ? "true" : "false") << '}';
    return out.str();
}
}} // namespace multi_uav::simulation
