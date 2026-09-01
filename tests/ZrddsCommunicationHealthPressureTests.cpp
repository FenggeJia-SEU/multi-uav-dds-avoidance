#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <thread>

#include "multi_uav/communication/ICommunicationHealthSource.hpp"
#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/core/Types.hpp"

namespace
{

	using multi_uav::communication::CommunicationHealthSnapshot;
	using multi_uav::communication::CommunicationTopic;
	using multi_uav::communication::ICommunicationHealthSource;
	using multi_uav::communication::ZrddsCommunication;
	using multi_uav::core::SystemHealthLevel;
	using multi_uav::core::SystemStatus;
	using multi_uav::core::UavState;

	bool snapshotIsEmpty(
		const CommunicationHealthSnapshot& snapshot)
	{
		return snapshot.deadline_status.empty() &&
			snapshot.liveliness_status.empty();
	}

	bool hasDeadlineMiss(
		const CommunicationHealthSnapshot& snapshot,
		CommunicationTopic topic)
	{
		for (const auto& status : snapshot.deadline_status)
		{
			if (status.topic == topic && status.missed_count > 0)
			{
				return true;
			}
		}

		return false;
	}

	bool waitForDeadlineMisses(
		ICommunicationHealthSource& health_source)
	{
		bool saw_uav_state = false;
		bool saw_system_status = false;

		for (int attempt = 0; attempt < 60; ++attempt)
		{
			const CommunicationHealthSnapshot snapshot =
				health_source.takeCommunicationHealth();

			saw_uav_state = saw_uav_state || hasDeadlineMiss(
				snapshot, CommunicationTopic::UAV_STATE);
			saw_system_status = saw_system_status || hasDeadlineMiss(
				snapshot, CommunicationTopic::SYSTEM_STATUS);

			if (saw_uav_state && saw_system_status)
			{
				return true;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));
		}

		return false;
	}

	bool hasAliveBaseline(
		const CommunicationHealthSnapshot& snapshot,
		CommunicationTopic topic)
	{
		for (const auto& status : snapshot.liveliness_status)
		{
			if (status.topic == topic && status.alive)
			{
				return true;
			}
		}

		return false;
	}

	bool waitForAliveBaselines(
		ICommunicationHealthSource& health_source)
	{
		for (int attempt = 0; attempt < 50; ++attempt)
		{
			const CommunicationHealthSnapshot snapshot =
				health_source.takeCommunicationHealth();

			if (hasAliveBaseline(
					snapshot, CommunicationTopic::UAV_STATE) &&
				hasAliveBaseline(
					snapshot, CommunicationTopic::SYSTEM_STATUS))
			{
				return true;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));
		}

		return false;
	}

	UavState makeState(std::uint64_t sequence)
	{
		UavState state;
		state.uav_id = 2101;
		state.timestamp_ms = 1000 + sequence;
		state.position.east_m = static_cast<double>(sequence);
		return state;
	}

	SystemStatus makeSystemStatus(std::uint64_t sequence)
	{
		SystemStatus status;
		status.reporter_id = 2101;
		status.sequence_number = sequence;
		status.timestamp_ms = 1000 + sequence;
		status.health_level = SystemHealthLevel::HEALTHY;
		status.experiment_running = true;
		status.communication_healthy = true;
		status.active_uav_count = 1;
		return status;
	}

	bool primeDeadlineInstances(
		ZrddsCommunication& communication)
	{
		// A requested deadline is tracked for a keyed instance only after
		// discovery and delivery have established that instance at the Reader.
		for (std::uint64_t sequence = 1; sequence <= 20; ++sequence)
		{
			if (!communication.publishState(makeState(sequence)) ||
				!communication.publishSystemStatus(
					makeSystemStatus(sequence)))
			{
				return false;
			}

			std::this_thread::sleep_for(
				std::chrono::milliseconds(100));
		}

		return true;
	}

	int fail(const char* message)
	{
		std::cerr << "[FAIL] " << message << std::endl;
		return EXIT_FAILURE;
	}

} // namespace

int main()
{
	ZrddsCommunication communication;
	ICommunicationHealthSource& health_source = communication;

	// Seed a session with real runtime-generated health state.
	if (!communication.start(2101))
	{
		return fail("initial start failed");
	}

	if (!waitForAliveBaselines(health_source))
	{
		communication.stop();
		return fail("initial liveliness baselines were not observed");
	}

	if (!primeDeadlineInstances(communication))
	{
		communication.stop();
		return fail("deadline instances were not established");
	}

	if (!waitForDeadlineMisses(health_source))
	{
		communication.stop();
		return fail("deadline misses were not observed");
	}

	communication.stop();

	if (!snapshotIsEmpty(health_source.takeCommunicationHealth()))
	{
		return fail("health state survived the initial stop");
	}

	// Reuse the same object. A fresh session must rebuild its own baseline.
	if (!communication.start(2101))
	{
		return fail("same-instance restart failed");
	}

	if (!waitForAliveBaselines(health_source))
	{
		communication.stop();
		return fail("liveliness baseline was not rebuilt after restart");
	}

	communication.stop();

	if (!snapshotIsEmpty(health_source.takeCommunicationHealth()))
	{
		return fail("health state survived the restart session");
	}

	// Repeatedly recreate all DDS entities on the same communication object.
	for (int cycle = 0; cycle < 20; ++cycle)
	{
		if (!communication.start(2101))
		{
			return fail("repeated start failed");
		}

		const std::uint64_t sequence =
			static_cast<std::uint64_t>(cycle + 1);

		if (!communication.publishState(makeState(sequence)) ||
			!communication.publishSystemStatus(
				makeSystemStatus(sequence)))
		{
			communication.stop();
			return fail("publish failed during lifecycle pressure test");
		}

		// Exercise take() while discovery callbacks may still be active.
		health_source.takeCommunicationHealth();
		communication.stop();

		if (!snapshotIsEmpty(health_source.takeCommunicationHealth()))
		{
			return fail("health state survived a pressure-test stop");
		}
	}

	if (communication.publishState(makeState(100)) ||
		communication.publishSystemStatus(makeSystemStatus(100)))
	{
		return fail("publish succeeded after stop");
	}

	std::cout
		<< "[PASS] ZRDDS health stop/restart pressure test"
		<< std::endl;
	return EXIT_SUCCESS;
}
