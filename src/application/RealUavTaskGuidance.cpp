#include "multi_uav/application/RealUavTaskGuidance.hpp"

#include "multi_uav/detection/UavStateValidation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace multi_uav
{
namespace application
{
namespace
{

bool finitePosition(const core::Position3D& value)
{
	return std::isfinite(value.east_m) && std::isfinite(value.north_m) &&
		std::isfinite(value.up_m);
}

bool freshSelf(const core::UavState& state,
	const RealUavTaskGuidanceConfig& config, core::TimestampMs now_ms)
{
	return state.uav_id == config.target_uav_id &&
		state.timestamp_ms <= now_ms &&
		now_ms - state.timestamp_ms <= config.max_state_age_ms &&
		detection::hasFiniteKinematics(state);
}

double length(double east, double north, double up)
{
	return std::sqrt(east * east + north * north + up * up);
}

RealUavGuidanceStatus mapFormationStatus(
	formation::FormationTrackingStatus status)
{
	switch (status)
	{
	case formation::FormationTrackingStatus::TRACKING:
		return RealUavGuidanceStatus::FormationTracking;
	case formation::FormationTrackingStatus::DISABLED:
		return RealUavGuidanceStatus::FormationDisabled;
	case formation::FormationTrackingStatus::COMMAND_EXPIRED:
		return RealUavGuidanceStatus::FormationCommandExpired;
	case formation::FormationTrackingStatus::INVALID_SELF:
		return RealUavGuidanceStatus::InvalidSelfState;
	case formation::FormationTrackingStatus::LEADER_UNAVAILABLE:
		return RealUavGuidanceStatus::FormationLeaderUnavailable;
	case formation::FormationTrackingStatus::CLOCK_ROLLBACK:
		return RealUavGuidanceStatus::ClockRollback;
	case formation::FormationTrackingStatus::INVALID_RESULT:
		return RealUavGuidanceStatus::InvalidResult;
	case formation::FormationTrackingStatus::WAITING:
	default:
		return RealUavGuidanceStatus::FormationWaiting;
	}
}

} // namespace

const char* realUavGuidanceModeName(RealUavGuidanceMode mode)
{
	switch (mode)
	{
	case RealUavGuidanceMode::PassThrough: return "pass-through";
	case RealUavGuidanceMode::RelativeGoal: return "relative-goal";
	case RealUavGuidanceMode::FormationFollower: return "formation";
	default: return "unknown";
	}
}

const char* realUavGuidanceStatusName(RealUavGuidanceStatus status)
{
	switch (status)
	{
	case RealUavGuidanceStatus::PassThrough: return "pass_through";
	case RealUavGuidanceStatus::MissionHold: return "mission_hold";
	case RealUavGuidanceStatus::InvalidSelfState: return "invalid_self_state";
	case RealUavGuidanceStatus::GoalTracking: return "goal_tracking";
	case RealUavGuidanceStatus::GoalReached: return "goal_reached";
	case RealUavGuidanceStatus::FormationTracking: return "formation_tracking";
	case RealUavGuidanceStatus::FormationWaiting: return "formation_waiting";
	case RealUavGuidanceStatus::FormationDisabled: return "formation_disabled";
	case RealUavGuidanceStatus::FormationCommandExpired: return "formation_expired";
	case RealUavGuidanceStatus::FormationLeaderUnavailable: return "leader_unavailable";
	case RealUavGuidanceStatus::ClockRollback: return "clock_rollback";
	case RealUavGuidanceStatus::InvalidResult: return "invalid_result";
	default: return "unknown";
	}
}

RealUavTaskGuidance::RealUavTaskGuidance(
	const RealUavTaskGuidanceConfig& config)
	: config_(config)
{
	if (config_.target_uav_id == 0 || config_.max_state_age_ms == 0 ||
		!std::isfinite(config_.position_gain) || config_.position_gain <= 0.0 ||
		config_.position_gain > 100.0 ||
		!std::isfinite(config_.max_speed_mps) || config_.max_speed_mps <= 0.0 ||
		config_.max_speed_mps > 100.0 ||
		!std::isfinite(config_.arrival_tolerance_m) ||
		config_.arrival_tolerance_m <= 0.0 ||
		config_.arrival_tolerance_m > 10.0 ||
		!finitePosition(config_.relative_goal))
	{
		throw std::invalid_argument("invalid real-UAV task guidance configuration");
	}

	if (config_.mode == RealUavGuidanceMode::FormationFollower)
	{
		if (config_.formation_leader_id == 0 ||
			config_.formation_leader_id == config_.target_uav_id)
		{
			throw std::invalid_argument("invalid real-UAV formation leader");
		}
		formation::FormationControllerConfig formation_config;
		formation_config.follower_id = config_.target_uav_id;
		formation_config.leader_id = config_.formation_leader_id;
		formation_config.position_gain = config_.position_gain;
		formation_config.max_speed_mps = config_.max_speed_mps;
		formation_config.max_state_age_ms = config_.max_state_age_ms;
		formation_controller_.reset(
			new formation::FormationController(formation_config));
	}
}

bool RealUavTaskGuidance::acceptFormationCommand(
	const core::FormationCommand& command, core::TimestampMs now_ms)
{
	return formation_controller_ != nullptr &&
		formation_controller_->acceptCommand(command, now_ms);
}

RealUavTaskGuidanceResult RealUavTaskGuidance::update(
	const core::UavState& self_state, const core::UavState* leader_state,
	MissionExecutionState mission_state, std::uint64_t mission_id,
	core::TimestampMs now_ms)
{
	RealUavTaskGuidanceResult result;
	if (has_time_ && now_ms < last_now_ms_)
	{
		has_home_ = false;
		result.status = RealUavGuidanceStatus::ClockRollback;
		last_now_ms_ = now_ms;
		return result;
	}
	has_time_ = true;
	last_now_ms_ = now_ms;

	if (mission_id != mission_id_)
	{
		mission_id_ = mission_id;
		has_home_ = false;
	}

	if (mission_state == MissionExecutionState::Idle ||
		mission_state == MissionExecutionState::Paused ||
		mission_state == MissionExecutionState::Aborted)
	{
		result.status = RealUavGuidanceStatus::MissionHold;
		return result;
	}
	if (!freshSelf(self_state, config_, now_ms))
	{
		result.status = RealUavGuidanceStatus::InvalidSelfState;
		return result;
	}

	if (config_.mode == RealUavGuidanceMode::PassThrough)
	{
		result.status = RealUavGuidanceStatus::PassThrough;
		result.preferred_velocity = self_state.velocity;
		result.command_ready = true;
		return result;
	}
	if (config_.mode == RealUavGuidanceMode::RelativeGoal)
	{
		return updateRelativeGoal(self_state, mission_state, now_ms);
	}
	return updateFormation(self_state, leader_state, now_ms);
}

RealUavTaskGuidanceResult RealUavTaskGuidance::updateRelativeGoal(
	const core::UavState& self_state, MissionExecutionState mission_state,
	core::TimestampMs)
{
	RealUavTaskGuidanceResult result;
	if (!has_home_)
	{
		home_position_ = self_state.position;
		has_home_ = true;
	}

	result.target_position = home_position_;
	if (mission_state != MissionExecutionState::ReturningHome)
	{
		result.target_position.east_m += config_.relative_goal.east_m;
		result.target_position.north_m += config_.relative_goal.north_m;
		result.target_position.up_m += config_.relative_goal.up_m;
	}
	result.target_valid = true;

	const double east = result.target_position.east_m - self_state.position.east_m;
	const double north = result.target_position.north_m - self_state.position.north_m;
	const double up = result.target_position.up_m - self_state.position.up_m;
	result.error_m = length(east, north, up);
	result.command_ready = true;
	if (!std::isfinite(result.error_m))
	{
		result.command_ready = false;
		result.target_valid = false;
		result.status = RealUavGuidanceStatus::InvalidResult;
		return result;
	}
	if (result.error_m <= config_.arrival_tolerance_m)
	{
		result.status = RealUavGuidanceStatus::GoalReached;
		return result;
	}

	result.preferred_velocity.east_mps = config_.position_gain * east;
	result.preferred_velocity.north_mps = config_.position_gain * north;
	result.preferred_velocity.up_mps = config_.position_gain * up;
	const double speed = length(
		result.preferred_velocity.east_mps,
		result.preferred_velocity.north_mps,
		result.preferred_velocity.up_mps);
	if (!std::isfinite(speed))
	{
		result = RealUavTaskGuidanceResult();
		result.status = RealUavGuidanceStatus::InvalidResult;
		return result;
	}
	if (speed > config_.max_speed_mps)
	{
		const double scale = config_.max_speed_mps / speed;
		result.preferred_velocity.east_mps *= scale;
		result.preferred_velocity.north_mps *= scale;
		result.preferred_velocity.up_mps *= scale;
	}
	result.status = RealUavGuidanceStatus::GoalTracking;
	return result;
}

RealUavTaskGuidanceResult RealUavTaskGuidance::updateFormation(
	const core::UavState& self_state, const core::UavState* leader_state,
	core::TimestampMs now_ms)
{
	RealUavTaskGuidanceResult result;
	if (formation_controller_ == nullptr)
	{
		result.status = RealUavGuidanceStatus::InvalidResult;
		return result;
	}
	const formation::FormationControlResult formation_result =
		formation_controller_->update(self_state, leader_state, now_ms);
	result.status = mapFormationStatus(formation_result.status);
	result.target_position = formation_result.target;
	result.target_valid = formation_result.tracking();
	result.error_m = formation_result.error_m;
	result.preferred_velocity = formation_result.preferred_velocity;
	result.command_ready = formation_result.tracking();
	return result;
}

void RealUavTaskGuidance::reset()
{
	has_time_ = false;
	last_now_ms_ = 0;
	mission_id_ = 0;
	has_home_ = false;
	home_position_ = core::Position3D();
	if (formation_controller_ != nullptr)
	{
		formation_controller_->reset();
	}
}

const RealUavTaskGuidanceConfig& RealUavTaskGuidance::config() const
{
	return config_;
}

} // namespace application
} // namespace multi_uav
