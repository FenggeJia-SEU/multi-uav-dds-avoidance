#include "multi_uav/application/RealUavAvoidanceNode.hpp"
#include "multi_uav/communication/MockCommunication.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace
{
namespace app = multi_uav::application;
namespace comm = multi_uav::communication;
namespace core = multi_uav::core;

void check(bool condition, const char* message)
{
	if (!condition) throw std::runtime_error(message);
}

core::UavState state(core::UavId id, core::TimestampMs time,
	double east, double north)
{
	core::UavState value;
	value.uav_id = id;
	value.timestamp_ms = time;
	value.position.east_m = east;
	value.position.north_m = north;
	value.position.up_m = 0.8;
	return value;
}

core::MissionCommand mission(core::TimestampMs time,
	std::uint64_t sequence, core::MissionCommandType type)
{
	core::MissionCommand value;
	value.target_uav_id = 0;
	value.mission_id = 90001;
	value.sequence_number = sequence;
	value.timestamp_ms = time;
	value.valid_until_ms = time + 4000;
	value.command_type = type;
	return value;
}

void followerFormationMissionIsExecutable()
{
	comm::MockCommunication leader;
	comm::MockCommunication self;
	comm::MockCommunication controller;
	check(leader.start(1) && self.start(2) && controller.start(9002),
		"failed to start closed-loop endpoints");

	app::RealUavAvoidanceNodeConfig config;
	config.target_uav_id = 2;
	config.max_horizontal_speed_mps = 0.35;
	config.require_mission_start = true;
	config.task_guidance.mode = app::RealUavGuidanceMode::FormationFollower;
	config.task_guidance.formation_leader_id = 1;
	config.task_guidance.max_speed_mps = 0.3;
	app::RealUavAvoidanceNode node(config, controller, controller);

	core::FormationCommand lease;
	lease.target_uav_id = 2;
	lease.leader_uav_id = 1;
	lease.sequence_number = 1;
	lease.timestamp_ms = 1000;
	lease.valid_until_ms = 2500;
	lease.active = true;
	lease.offset.east_m = -1.2;
	lease.offset.north_m = 1.2;
	lease.max_speed_mps = 0.3;
	check(leader.publishFormationCommand(lease), "formation lease publish failed");
	check(leader.publishMissionCommand(
		mission(1000, 1, core::MissionCommandType::START)),
		"mission start publish failed");
	check(leader.publishState(state(1, 1000, 0.0, 0.0)) &&
		self.publishState(state(2, 1000, -1.2, 0.2)),
		"state publication failed");

	const auto tracking = node.step(1000);
	core::AvoidanceCommand command;
	check(tracking.mission_state == app::MissionExecutionState::Running &&
		tracking.formation_command_received &&
		tracking.formation_command_accepted &&
		tracking.guidance.status == app::RealUavGuidanceStatus::FormationTracking &&
		tracking.planning_succeeded && tracking.command_published &&
		self.takeLatestAvoidanceCommand(command) &&
		command.desired_velocity.north_mps > 0.0,
		"formation guidance did not reach DDS command output");

	check(leader.publishMissionCommand(
		mission(1100, 2, core::MissionCommandType::PAUSE)),
		"mission pause publish failed");
	check(leader.publishState(state(1, 1100, 0.0, 0.0)) &&
		self.publishState(state(2, 1100, -1.2, 0.25)),
		"pause state publication failed");
	const auto paused = node.step(1100);
	check(paused.mission_state == app::MissionExecutionState::Paused &&
		paused.guidance.status == app::RealUavGuidanceStatus::MissionHold &&
		paused.conservative_stop_published && paused.command_published &&
		self.takeLatestAvoidanceCommand(command) &&
		command.desired_velocity.east_mps == 0.0 &&
		command.desired_velocity.north_mps == 0.0,
		"mission pause did not publish a zero command");
}

void leaderRelativeGoalIsExecutable()
{
	comm::MockCommunication aircraft;
	comm::MockCommunication controller;
	comm::MockCommunication supervisor;
	check(aircraft.start(1) && controller.start(9001) && supervisor.start(9100),
		"failed to start leader endpoints");

	app::RealUavAvoidanceNodeConfig config;
	config.target_uav_id = 1;
	config.max_horizontal_speed_mps = 0.35;
	config.require_mission_start = true;
	config.task_guidance.mode = app::RealUavGuidanceMode::RelativeGoal;
	config.task_guidance.relative_goal.north_m = 0.8;
	config.task_guidance.max_speed_mps = 0.25;
	app::RealUavAvoidanceNode node(config, controller, controller);

	check(supervisor.publishMissionCommand(
		mission(2000, 1, core::MissionCommandType::START)),
		"leader mission start failed");
	check(aircraft.publishState(state(1, 2000, 2.0, 3.0)),
		"leader state publish failed");
	const auto result = node.step(2000);
	core::AvoidanceCommand command;
	check(result.guidance.status == app::RealUavGuidanceStatus::GoalTracking &&
		result.guidance.target_valid &&
		std::fabs(result.guidance.target_position.north_m - 3.8) < 1.0e-9 &&
		result.command_published && aircraft.takeLatestAvoidanceCommand(command) &&
		std::fabs(command.desired_velocity.north_mps - 0.25) < 1.0e-9,
		"relative leader task did not reach DDS command output");
}
}

int main()
{
	try
	{
		followerFormationMissionIsExecutable();
		leaderRelativeGoalIsExecutable();
		std::cout << "Real-UAV task closed-loop Mock tests passed.\n";
		return EXIT_SUCCESS;
	}
	catch (const std::exception& error)
	{
		std::cerr << "[FAIL] " << error.what() << '\n';
		return EXIT_FAILURE;
	}
}
