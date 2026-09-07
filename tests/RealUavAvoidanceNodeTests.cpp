#include "multi_uav/application/RealUavAvoidanceNode.hpp"
#include "multi_uav/communication/MockCommunication.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

namespace
{
	namespace application = multi_uav::application;
	namespace avoidance = multi_uav::avoidance;
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;

	const core::UavId kSelfId = 3;
	const core::UavId kPeerId = 4;
	const core::UavId kControllerId = 9008;
	const double kTolerance = 1.0e-9;

	bool check(bool condition, const std::string& message)
	{
		if (!condition)
		{
			std::cerr << "[FAIL] " << message << std::endl;
			return false;
		}
		return true;
	}

	bool nearlyEqual(double lhs, double rhs)
	{
		return std::fabs(lhs - rhs) <= kTolerance;
	}

	core::UavState makeState(
		core::UavId id,
		core::TimestampMs timestamp_ms,
		double east,
		double north,
		double east_velocity)
	{
		core::UavState state;
		state.uav_id = id;
		state.timestamp_ms = timestamp_ms;
		state.position.east_m = east;
		state.position.north_m = north;
		state.position.up_m = 10.0;
		state.velocity.east_mps = east_velocity;
		return state;
	}

	struct Fixture
	{
		Fixture()
			: config(makeConfig()),
			  node(config, controller, controller)
		{
		}

		static application::RealUavAvoidanceNodeConfig makeConfig()
		{
			application::RealUavAvoidanceNodeConfig result;
			result.target_uav_id = kSelfId;
			return result;
		}

		bool start()
		{
			return self.start(kSelfId) && peer.start(kPeerId) &&
				controller.start(kControllerId);
		}

		bool publishPair(
			core::TimestampMs timestamp_ms,
			double closest_north_m)
		{
			return self.publishState(makeState(
				kSelfId, timestamp_ms, -5.0, 0.0, 1.0)) &&
				peer.publishState(makeState(
					kPeerId, timestamp_ms, 5.0, closest_north_m, -1.0));
		}

		communication::MockCommunication self;
		communication::MockCommunication peer;
		communication::MockCommunication controller;
		application::RealUavAvoidanceNodeConfig config;
		application::RealUavAvoidanceNode node;
	};

	bool testRealUavDefaultsDoNotChangeAlgorithmDefaults()
	{
		communication::MockCommunication communication;
		application::RealUavAvoidanceNodeConfig config;
		config.target_uav_id = kSelfId;
		application::RealUavAvoidanceNode node(
			config, communication, communication);

		avoidance::DelayAwareOrcaConfig experiment_defaults;
		bool ok = check(nearlyEqual(
			node.config().safety_profile.horizontal_alert_threshold_m, 1.5),
			"real-UAV horizontal warning is 1.5 m");
		ok = check(nearlyEqual(
			node.config().safety_profile.vertical_alert_threshold_m, 1.0),
			"real-UAV vertical warning is 1.0 m") && ok;
		ok = check(nearlyEqual(
			node.config().safety_profile.minimum_center_separation_m, 1.0),
			"real-UAV minimum planning distance is 1.0 m") && ok;
		ok = check(nearlyEqual(
			node.plannerConfig().base_safety_radius_m, 1.0) &&
			nearlyEqual(
				node.plannerConfig().minimum_effective_radius_m, 1.0),
			"real-UAV planner applies the 1.0 m floor") && ok;
		ok = check(nearlyEqual(
			experiment_defaults.base_safety_radius_m, 3.0) &&
			nearlyEqual(
				experiment_defaults.minimum_effective_radius_m, 0.5),
			"experiment defaults remain unchanged") && ok;

		avoidance::CommunicationQuality quality;
		quality.available = true;
		const double nominal = node.effectivePlanningDistance(0.0, quality);
		quality.state_age_s = 0.2;
		const double aged = node.effectivePlanningDistance(0.0, quality);
		quality.packet_loss_ratio = 0.5;
		const double lossy = node.effectivePlanningDistance(0.0, quality);
		quality.stale = true;
		const double stale = node.effectivePlanningDistance(0.0, quality);
		ok = check(nominal >= 1.0 && aged > nominal && lossy > aged &&
			stale > lossy,
			"age, loss and stale quality only expand the safety distance") && ok;
		return ok;
	}

	template <typename Mutator>
	bool rejectedConfig(Mutator mutate)
	{
		communication::MockCommunication communication;
		application::RealUavAvoidanceNodeConfig config;
		config.target_uav_id = kSelfId;
		mutate(config);
		try
		{
			application::RealUavAvoidanceNode node(
				config, communication, communication);
			(void)node;
			return false;
		}
		catch (const std::invalid_argument&)
		{
			return true;
		}
	}

	bool testUnsafeConfigurationRejected()
	{
		bool ok = check(rejectedConfig([](
			application::RealUavAvoidanceNodeConfig& config)
			{
				config.target_uav_id = 0;
			}), "zero target UAV ID rejected");
		ok = check(rejectedConfig([](
			application::RealUavAvoidanceNodeConfig& config)
			{
				config.safety_profile.horizontal_alert_threshold_m = 1.499;
			}), "warning distance below 1.5 m rejected") && ok;
		ok = check(rejectedConfig([](
			application::RealUavAvoidanceNodeConfig& config)
			{
				config.safety_profile.minimum_center_separation_m = 0.999;
			}), "planning distance below 1.0 m rejected") && ok;
		ok = check(rejectedConfig([](
			application::RealUavAvoidanceNodeConfig& config)
			{
				config.safety_profile.minimum_center_separation_m = 2.0;
			}), "warning distance below configured planning distance rejected") && ok;
		ok = check(rejectedConfig([](
			application::RealUavAvoidanceNodeConfig& config)
			{
				config.maximum_planning_distance_m = 0.5;
			}), "maximum distance below minimum rejected") && ok;
		return ok;
	}

	bool testCpaWarningBoundaryAndDdsCommand()
	{
		bool ok = true;
		{
			Fixture fixture;
			ok = check(fixture.start(), "start 1.5 m boundary fixture") && ok;
			ok = check(fixture.publishPair(10000, 1.5),
				"publish boundary states") && ok;
			const application::RealUavAvoidanceStepReport report =
				fixture.node.step(10000);
			core::AvoidanceCommand received;
			ok = check(report.detection.peer_evaluations.size() == 1 &&
				report.detection.peer_evaluations[0].conflict_result.conflict,
				"CPA warns at exactly 1.5 m") && ok;
			ok = check(report.planning_succeeded && report.command_published &&
				report.command.uav_id == kSelfId &&
				fixture.self.takeLatestAvoidanceCommand(received) &&
				received.uav_id == kSelfId &&
				received.active == report.command.active,
				"boundary AVOIDANCE_COMMAND is published through Mock DDS") && ok;
		}
		{
			Fixture fixture;
			ok = check(fixture.start(), "start outside-boundary fixture") && ok;
			ok = check(fixture.publishPair(20000, 1.5001),
				"publish outside-boundary states") && ok;
			const application::RealUavAvoidanceStepReport report =
				fixture.node.step(20000);
			ok = check(report.detection.peer_evaluations.size() == 1 &&
				!report.detection.peer_evaluations[0].conflict_result.conflict &&
				report.command_published && !report.command.active,
				"CPA does not warn above 1.5 m") && ok;
		}
		return ok;
	}

	bool testFreshnessAndCommunicationExpansion()
	{
		Fixture fixture;
		bool ok = check(fixture.start(), "start degradation fixture");
		ok = check(fixture.publishPair(30000, 0.0),
			"publish nominal states") && ok;
		const application::RealUavAvoidanceStepReport nominal =
			fixture.node.step(30000);

		fixture.controller.reportDeadlineMiss(
			communication::CommunicationTopic::UAV_STATE, 30010);
		ok = check(fixture.publishPair(30010, 0.0),
			"publish states concurrent with Deadline miss") && ok;
		const application::RealUavAvoidanceStepReport deadline =
			fixture.node.step(30010);
		ok = check(deadline.state_deadline_degraded &&
			deadline.largest_effective_planning_distance_m >
				nominal.largest_effective_planning_distance_m,
			"Deadline miss expands planning distance") && ok;

		fixture.controller.reportLivelinessChange(
			communication::CommunicationTopic::UAV_STATE, false, 30020);
		const application::RealUavAvoidanceStepReport lost =
			fixture.node.step(30020);
		ok = check(lost.state_liveliness_lost &&
			lost.largest_effective_planning_distance_m >= 1.0,
			"liveliness loss keeps the planning distance above its floor") && ok;

		fixture.controller.reportLivelinessChange(
			communication::CommunicationTopic::UAV_STATE, true, 30030);
		ok = check(fixture.publishPair(30030, 0.0),
			"publish first recovery states") && ok;
		const application::RealUavAvoidanceStepReport pending =
			fixture.node.step(30030);
		ok = check(pending.state_liveliness_lost,
			"liveliness recovery requires a later accepted state") && ok;

		ok = check(fixture.publishPair(30040, 0.0),
			"publish confirmed recovery states") && ok;
		const application::RealUavAvoidanceStepReport recovered =
			fixture.node.step(30040);
		ok = check(!recovered.state_liveliness_lost &&
			!recovered.state_deadline_degraded,
			"accepted states clear latched communication degradation") && ok;
		return ok;
	}

	bool testExpiredSelfSuppressesCommand()
	{
		Fixture fixture;
		bool ok = check(fixture.start(), "start stale-self fixture");
		ok = check(fixture.publishPair(40000, 0.0),
			"publish stale-self states") && ok;
		const application::RealUavAvoidanceStepReport report =
			fixture.node.step(40301);
		core::AvoidanceCommand command;
		ok = check(!report.detection.has_aligned_self_state &&
			!report.planning_succeeded && !report.command_published &&
			!fixture.self.takeLatestAvoidanceCommand(command),
			"state older than 300 ms cannot produce a command") && ok;
		return ok;
	}

	bool testExpiredPeerPublishesConservativeStop()
	{
		Fixture fixture;
		bool ok = check(fixture.start(), "start stale-peer fixture");
		ok = check(fixture.publishPair(50000, 0.0),
			"publish initial peer state") && ok;
		ok = check(fixture.self.publishState(makeState(
			kSelfId, 50301, -4.698, 0.0, 1.0)),
			"keep only self state fresh") && ok;

		const application::RealUavAvoidanceStepReport report =
			fixture.node.step(50301);
		core::AvoidanceCommand received;
		ok = check(report.detection.has_aligned_self_state &&
			report.detection.stale_peer_ids.size() == 1 &&
			report.detection.stale_peer_ids[0] == kPeerId,
			"stale peer is retained in the safety decision") && ok;
		ok = check(!report.planning_succeeded &&
			report.conservative_stop_published && report.command_published &&
			!report.command.active && report.command.uav_id == kSelfId &&
			nearlyEqual(report.command.desired_velocity.east_mps, 0.0) &&
			nearlyEqual(report.command.desired_velocity.north_mps, 0.0) &&
			nearlyEqual(report.command.desired_velocity.up_mps, 0.0) &&
			fixture.self.takeLatestAvoidanceCommand(received) &&
			!received.active &&
			nearlyEqual(received.desired_velocity.east_mps, 0.0) &&
			nearlyEqual(received.desired_velocity.north_mps, 0.0) &&
			nearlyEqual(received.desired_velocity.up_mps, 0.0),
			"stale peer produces an explicit DDS zero-velocity command") && ok;
		return ok;
	}
}

int main()
{
	bool ok = true;
	ok = testRealUavDefaultsDoNotChangeAlgorithmDefaults() && ok;
	ok = testUnsafeConfigurationRejected() && ok;
	ok = testCpaWarningBoundaryAndDdsCommand() && ok;
	ok = testFreshnessAndCommunicationExpansion() && ok;
	ok = testExpiredSelfSuppressesCommand() && ok;
	ok = testExpiredPeerPublishesConservativeStop() && ok;
	if (!ok)
	{
		return EXIT_FAILURE;
	}
	std::cout << "Real-UAV avoidance node Mock tests passed." << std::endl;
	return EXIT_SUCCESS;
}
