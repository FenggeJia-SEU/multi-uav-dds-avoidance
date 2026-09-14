#pragma once

#include <cstdint>
#include <memory>

#include "multi_uav/application/MissionCommandApplication.hpp"
#include "multi_uav/core/Types.hpp"
#include "multi_uav/formation/FormationController.hpp"

namespace multi_uav
{
namespace application
{

enum class RealUavGuidanceMode : std::uint8_t
{
	PassThrough = 0,
	RelativeGoal,
	FormationFollower
};

enum class RealUavGuidanceStatus : std::uint8_t
{
	PassThrough = 0,
	MissionHold,
	InvalidSelfState,
	GoalTracking,
	GoalReached,
	FormationTracking,
	FormationWaiting,
	FormationDisabled,
	FormationCommandExpired,
	FormationLeaderUnavailable,
	ClockRollback,
	InvalidResult
};

const char* realUavGuidanceModeName(RealUavGuidanceMode mode);
const char* realUavGuidanceStatusName(RealUavGuidanceStatus status);

struct RealUavTaskGuidanceConfig
{
	core::UavId target_uav_id = 0;
	RealUavGuidanceMode mode = RealUavGuidanceMode::PassThrough;
	core::TimestampMs max_state_age_ms = 300;
	double position_gain = 0.8;
	double max_speed_mps = 0.5;
	double arrival_tolerance_m = 0.15;
	// Captured from the first fresh self state of each mission. This avoids
	// hard-coding a UWB origin into a deployable relative flight task.
	core::Position3D relative_goal;
	core::UavId formation_leader_id = 0;
};

struct RealUavTaskGuidanceResult
{
	RealUavGuidanceStatus status = RealUavGuidanceStatus::MissionHold;
	core::Velocity3D preferred_velocity;
	core::Position3D target_position;
	double error_m = 0.0;
	bool command_ready = false;
	bool target_valid = false;
};

/**
 * Transport-neutral real-flight task guidance.
 *
 * The class never opens DDS, UDP or ROS 2 endpoints. RelativeGoal captures the
 * mission start position and flies one bounded displacement. FormationFollower
 * delegates measured-leader tracking to the existing FormationController.
 * Mission states always take priority over either guidance mode.
 */
class RealUavTaskGuidance final
{
public:
	explicit RealUavTaskGuidance(const RealUavTaskGuidanceConfig& config);

	bool acceptFormationCommand(
		const core::FormationCommand& command,
		core::TimestampMs now_ms);

	RealUavTaskGuidanceResult update(
		const core::UavState& self_state,
		const core::UavState* leader_state,
		MissionExecutionState mission_state,
		std::uint64_t mission_id,
		core::TimestampMs now_ms);

	void reset();
	const RealUavTaskGuidanceConfig& config() const;

private:
	RealUavTaskGuidanceResult updateRelativeGoal(
		const core::UavState& self_state,
		MissionExecutionState mission_state,
		core::TimestampMs now_ms);
	RealUavTaskGuidanceResult updateFormation(
		const core::UavState& self_state,
		const core::UavState* leader_state,
		core::TimestampMs now_ms);

	RealUavTaskGuidanceConfig config_;
	std::unique_ptr<formation::FormationController> formation_controller_;
	bool has_time_ = false;
	core::TimestampMs last_now_ms_ = 0;
	std::uint64_t mission_id_ = 0;
	bool has_home_ = false;
	core::Position3D home_position_;
};

} // namespace application
} // namespace multi_uav
