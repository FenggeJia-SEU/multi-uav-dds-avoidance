#include "multi_uav/application/RealUavAvoidanceNode.hpp"
#include "multi_uav/communication/ZrddsCommunication.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <thread>

namespace
{
	namespace application = multi_uav::application;
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;

	const core::UavId kSelfId = 48003;
	const core::UavId kPeerId = 48004;
	const core::UavId kControllerId = 48900;

	class ProcessExitGuard final
	{
	public:
		ProcessExitGuard() : exit_code_(EXIT_FAILURE) {}
		~ProcessExitGuard() { std::_Exit(exit_code_); }
		void markSuccess() { exit_code_ = EXIT_SUCCESS; }

	private:
		int exit_code_;
	};

	core::TimestampMs wallClockMs()
	{
		return static_cast<core::TimestampMs>(
			std::chrono::duration_cast<std::chrono::milliseconds>(
				std::chrono::system_clock::now().time_since_epoch()).count());
	}

	core::UavState makeState(
		core::UavId id,
		core::TimestampMs timestamp_ms,
		double east,
		double east_velocity)
	{
		core::UavState state;
		state.uav_id = id;
		state.timestamp_ms = timestamp_ms;
		state.position.east_m = east;
		state.position.up_m = 10.0;
		state.velocity.east_mps = east_velocity;
		return state;
	}

	bool finiteVelocity(const core::Velocity3D& velocity)
	{
		return std::isfinite(velocity.east_mps) &&
			std::isfinite(velocity.north_mps) &&
			std::isfinite(velocity.up_mps);
	}

	bool changedFromStraightFlight(const core::Velocity3D& velocity)
	{
		return std::fabs(velocity.east_mps - 0.5) > 1.0e-6 ||
			std::fabs(velocity.north_mps) > 1.0e-6;
	}
}

int main()
{
	communication::ZrddsCommunication controller;
	communication::ZrddsCommunication self;
	communication::ZrddsCommunication peer;
	ProcessExitGuard exit_guard;

	application::RealUavAvoidanceNodeConfig config;
	config.target_uav_id = kSelfId;
	application::RealUavAvoidanceNode node(config, controller, controller);
	if (node.config().safety_profile.horizontal_alert_threshold_m != 1.5 ||
		node.config().safety_profile.vertical_alert_threshold_m != 1.0 ||
		node.config().safety_profile.minimum_center_separation_m != 1.0 ||
		node.plannerConfig().minimum_effective_radius_m != 1.0)
	{
		std::cerr << "[FAIL] PR8 real-UAV safety parameters not applied"
			<< std::endl;
		return EXIT_FAILURE;
	}

	if (!controller.start(kControllerId) || !self.start(kSelfId) ||
		!peer.start(kPeerId))
	{
		std::cerr << "[FAIL] ZRDDS participants failed to start" << std::endl;
		return EXIT_FAILURE;
	}

	std::this_thread::sleep_for(std::chrono::milliseconds(500));
	application::RealUavAvoidanceStepReport last_report;
	int published_command_count = 0;
	int received_command_count = 0;
	for (int attempt = 0; attempt < 50; ++attempt)
	{
		const core::TimestampMs timestamp_ms = wallClockMs();
		if (!self.publishState(makeState(kSelfId, timestamp_ms, -1.0, 0.5)) ||
			!peer.publishState(makeState(kPeerId, timestamp_ms, 1.0, -0.5)))
		{
			std::cerr << "[FAIL] ZRDDS UAV_STATE publish failed" << std::endl;
			return EXIT_FAILURE;
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(100));
		last_report = node.step(wallClockMs());
		if (!last_report.command_published)
		{
			continue;
		}
		++published_command_count;

		std::this_thread::sleep_for(std::chrono::milliseconds(100));
		core::AvoidanceCommand received;
		if (!self.takeLatestAvoidanceCommand(received))
		{
			continue;
		}
		++received_command_count;

		if (!last_report.detection.has_aligned_self_state ||
			last_report.detection.peer_evaluations.size() != 1 ||
			!last_report.detection.peer_evaluations[0].conflict_result.conflict ||
			!last_report.planning_succeeded || !last_report.command.active ||
			received.uav_id != kSelfId ||
			received.timestamp_ms != last_report.command.timestamp_ms ||
			!received.active || !finiteVelocity(received.desired_velocity) ||
			!changedFromStraightFlight(received.desired_velocity) ||
			last_report.largest_effective_planning_distance_m < 1.0)
		{
			std::cerr << "[FAIL] invalid ZRDDS detection-to-command result"
				<< std::endl;
			return EXIT_FAILURE;
		}

		std::cout
			<< "[PASS] ZRDDS UAV_STATE -> CPA -> Delay-aware ORCA -> "
			<< "DDS AVOIDANCE_COMMAND" << std::endl;
		exit_guard.markSuccess();
		return EXIT_SUCCESS;
	}

	std::cerr << "[FAIL] timed out waiting for ZRDDS avoidance command"
		<< " received_states=" << last_report.ingestion.received_count
		<< " self_status="
		<< static_cast<int>(last_report.detection.self_state_status)
		<< " peer_evaluations="
		<< last_report.detection.peer_evaluations.size()
		<< " planning=" << last_report.planning_succeeded
		<< " published_commands=" << published_command_count
		<< " received_commands=" << received_command_count
		<< std::endl;
	return EXIT_FAILURE;
}
