#include "multi_uav/application/CommunicationCommandSink.hpp"
#include "multi_uav/communication/ICommunication.hpp"

#include <iostream>
#include <string>
#include <vector>

namespace
{
	namespace application = multi_uav::application;
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;

	bool check(bool condition, const std::string& name)
	{
		if (!condition)
		{
			std::cerr << "FAILED: " << name << std::endl;
			return false;
		}
		return true;
	}

	bool sameCommand(
		const core::AvoidanceCommand& lhs,
		const core::AvoidanceCommand& rhs)
	{
		return lhs.uav_id == rhs.uav_id &&
			lhs.timestamp_ms == rhs.timestamp_ms &&
			lhs.active == rhs.active &&
			lhs.desired_velocity.east_mps ==
				rhs.desired_velocity.east_mps &&
			lhs.desired_velocity.north_mps ==
				rhs.desired_velocity.north_mps &&
			lhs.desired_velocity.up_mps ==
				rhs.desired_velocity.up_mps;
	}

	core::AvoidanceCommand makeCommand(bool active)
	{
		core::AvoidanceCommand command;
		command.uav_id = 37;
		command.timestamp_ms = 456789;
		command.active = active;
		command.desired_velocity.east_mps = 3.25;
		command.desired_velocity.north_mps = -1.5;
		command.desired_velocity.up_mps = 0.75;
		return command;
	}

	class RecordingCommunication final :
		public communication::ICommunication
	{
	public:
		bool start(core::UavId) override
		{
			++start_calls;
			return true;
		}

		void stop() override
		{
			++stop_calls;
		}

		bool publishState(const core::UavState&) override
		{
			++publish_state_calls;
			return true;
		}

		std::vector<core::UavState> takeReceivedStates() override
		{
			++take_state_calls;
			return std::vector<core::UavState>();
		}

		bool publishCollisionAlert(
			const core::CollisionAlert&) override
		{
			++publish_collision_alert_calls;
			return false;
		}

		std::vector<core::CollisionAlert>
			takeReceivedCollisionAlerts() override
		{
			++take_collision_alert_calls;
			return std::vector<core::CollisionAlert>();
		}

		bool publishMissionCommand(
			const core::MissionCommand&) override
		{
			return false;
		}

		bool takeLatestMissionCommand(
			core::TimestampMs,
			core::MissionCommand&) override
		{
			return false;
		}

		bool publishSystemStatus(
			const core::SystemStatus&) override
		{
			return false;
		}

		std::vector<core::SystemStatus>
			takeReceivedSystemStatuses() override
		{
			return std::vector<core::SystemStatus>();
		}

		bool publishAvoidanceCommand(
			const core::AvoidanceCommand& command) override
		{
			++publish_command_calls;
			last_command = command;
			last_command_address = &command;
			return publish_command_result;
		}

		bool takeLatestAvoidanceCommand(
			core::AvoidanceCommand& output_command) override
		{
			(void)output_command;
			++take_command_calls;
			return false;
		}

		bool publish_command_result = true;
		int publish_command_calls = 0;
		int start_calls = 0;
		int stop_calls = 0;
		int publish_state_calls = 0;
		int take_state_calls = 0;
		int take_command_calls = 0;
		core::AvoidanceCommand last_command;
		const core::AvoidanceCommand* last_command_address = nullptr;
		int publish_collision_alert_calls = 0;
		int take_collision_alert_calls = 0;
	};
}

int main()
{
	bool ok = true;

	{
		RecordingCommunication communication;
		application::CommunicationCommandSink sink(communication);
		const core::AvoidanceCommand command = makeCommand(true);

		const bool result = sink.publish(command);

		ok = check(result, "successful communication result is propagated") && ok;
		ok = check(communication.publish_command_calls == 1,
			"successful publish calls communication once") && ok;
		ok = check(sameCommand(communication.last_command, command),
			"all active command fields are forwarded unchanged") && ok;
		ok = check(communication.last_command_address == &command,
			"the original command reference is forwarded") && ok;
		ok = check(communication.start_calls == 0 &&
			communication.stop_calls == 0 &&
			communication.publish_state_calls == 0 &&
			communication.take_state_calls == 0 &&
			communication.publish_collision_alert_calls == 0 &&
			communication.take_collision_alert_calls == 0 &&
			communication.take_command_calls == 0,
			"sink does not invoke unrelated communication operations") && ok;
	}

	{
		RecordingCommunication communication;
		communication.publish_command_result = false;
		application::CommunicationCommandSink sink(communication);
		const core::AvoidanceCommand command = makeCommand(true);

		const bool result = sink.publish(command);

		ok = check(!result, "communication failure is propagated") && ok;
		ok = check(communication.publish_command_calls == 1,
			"failed publish is not retried") && ok;
		ok = check(sameCommand(communication.last_command, command),
			"failed publish does not modify the command") && ok;
	}

	{
		RecordingCommunication communication;
		application::CommunicationCommandSink sink(communication);
		const core::AvoidanceCommand command = makeCommand(false);

		const bool result = sink.publish(command);

		ok = check(result && communication.publish_command_calls == 1,
			"inactive command is still published once") && ok;
		ok = check(sameCommand(communication.last_command, command) &&
			!communication.last_command.active,
			"inactive command metadata and velocity are preserved") && ok;
	}

	if (!ok)
	{
		return 1;
	}

	std::cout << "All CommunicationCommandSink tests passed." << std::endl;
	return 0;
}
