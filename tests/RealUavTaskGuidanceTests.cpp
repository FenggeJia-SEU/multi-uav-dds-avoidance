#include "multi_uav/application/RealUavTaskGuidance.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace
{
namespace app = multi_uav::application;
namespace core = multi_uav::core;

void check(bool condition, const char* message)
{
	if (!condition)
	{
		throw std::runtime_error(message);
	}
}

core::UavState state(core::UavId id, core::TimestampMs time,
	double east, double north, double up)
{
	core::UavState value;
	value.uav_id = id;
	value.timestamp_ms = time;
	value.position.east_m = east;
	value.position.north_m = north;
	value.position.up_m = up;
	return value;
}

void relativeGoalLifecycle()
{
	app::RealUavTaskGuidanceConfig config;
	config.target_uav_id = 1;
	config.mode = app::RealUavGuidanceMode::RelativeGoal;
	config.relative_goal.north_m = 1.0;
	config.max_speed_mps = 0.25;
	app::RealUavTaskGuidance guidance(config);
	core::UavState self = state(1, 1000, 2.0, 3.0, 0.8);

	auto result = guidance.update(self, nullptr,
		app::MissionExecutionState::Idle, 0, 1000);
	check(result.status == app::RealUavGuidanceStatus::MissionHold &&
		!result.command_ready, "idle mission moved");

	result = guidance.update(self, nullptr,
		app::MissionExecutionState::Running, 77, 1000);
	check(result.status == app::RealUavGuidanceStatus::GoalTracking &&
		result.command_ready && result.target_valid,
		"relative goal did not start");
	check(std::fabs(result.target_position.north_m - 4.0) < 1.0e-9 &&
		std::fabs(result.preferred_velocity.north_mps - 0.25) < 1.0e-9,
		"relative goal or speed cap is wrong");

	self.timestamp_ms = 1100;
	self.position.north_m = 3.9;
	result = guidance.update(self, nullptr,
		app::MissionExecutionState::Running, 77, 1100);
	check(result.status == app::RealUavGuidanceStatus::GoalReached &&
		result.command_ready && result.preferred_velocity.north_mps == 0.0,
		"arrival did not produce an explicit hold");

	self.timestamp_ms = 1200;
	self.position.north_m = 4.0;
	result = guidance.update(self, nullptr,
		app::MissionExecutionState::ReturningHome, 77, 1200);
	check(result.status == app::RealUavGuidanceStatus::GoalTracking &&
		result.target_position.north_m == 3.0 &&
		result.preferred_velocity.north_mps < 0.0,
		"return-home did not reuse the captured mission start");
}

void formationLifecycle()
{
	app::RealUavTaskGuidanceConfig config;
	config.target_uav_id = 2;
	config.mode = app::RealUavGuidanceMode::FormationFollower;
	config.formation_leader_id = 1;
	config.max_speed_mps = 0.35;
	app::RealUavTaskGuidance guidance(config);

	core::FormationCommand lease;
	lease.target_uav_id = 2;
	lease.leader_uav_id = 1;
	lease.sequence_number = 1;
	lease.timestamp_ms = 2000;
	lease.valid_until_ms = 3500;
	lease.active = true;
	lease.offset.east_m = -1.2;
	lease.offset.north_m = 1.2;
	lease.max_speed_mps = 0.3;
	check(guidance.acceptFormationCommand(lease, 2000),
		"valid formation lease rejected");

	core::UavState leader = state(1, 2000, 0.0, 0.0, 0.8);
	core::UavState self = state(2, 2000, -1.2, 0.2, 0.8);
	auto result = guidance.update(self, &leader,
		app::MissionExecutionState::Running, 88, 2000);
	check(result.command_ready && result.target_valid &&
		result.status == app::RealUavGuidanceStatus::FormationTracking &&
		result.preferred_velocity.north_mps > 0.0,
		"formation did not track the measured leader slot");

	result = guidance.update(self, nullptr,
		app::MissionExecutionState::Running, 88, 2100);
	check(!result.command_ready &&
		result.status == app::RealUavGuidanceStatus::FormationLeaderUnavailable,
		"leader loss did not hold formation");
	result = guidance.update(self, &leader,
		app::MissionExecutionState::Paused, 88, 2200);
	check(!result.command_ready &&
		result.status == app::RealUavGuidanceStatus::MissionHold,
		"mission pause did not override formation");
}

void rejectsUnsafeConfig()
{
	app::RealUavTaskGuidanceConfig config;
	bool rejected = false;
	try { app::RealUavTaskGuidance invalid(config); }
	catch (const std::invalid_argument&) { rejected = true; }
	check(rejected, "zero target accepted");

	config.target_uav_id = 2;
	config.mode = app::RealUavGuidanceMode::FormationFollower;
	config.formation_leader_id = 2;
	rejected = false;
	try { app::RealUavTaskGuidance invalid(config); }
	catch (const std::invalid_argument&) { rejected = true; }
	check(rejected, "self leader accepted");
}
}

int main()
{
	try
	{
		relativeGoalLifecycle();
		formationLifecycle();
		rejectsUnsafeConfig();
		std::cout << "Real-UAV task guidance tests passed.\n";
		return EXIT_SUCCESS;
	}
	catch (const std::exception& error)
	{
		std::cerr << "[FAIL] " << error.what() << '\n';
		return EXIT_FAILURE;
	}
}
