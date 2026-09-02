#include "multi_uav/application/AvoidanceApplication.hpp"
#include "multi_uav/application/CollisionAlertApplication.hpp"
#include "multi_uav/application/CommunicationCollisionAlertSink.hpp"
#include "multi_uav/application/CommunicationCommandSink.hpp"
#include "multi_uav/application/DetectionReportSource.hpp"
#include "multi_uav/application/DetectionCollisionAlertPipeline.hpp"
#include "multi_uav/application/UavStateIngestionService.hpp"
#include "multi_uav/avoidance/AvoidanceService.hpp"
#include "multi_uav/avoidance/DelayAwareOrcaPlanner.hpp"
#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"
#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"

#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

namespace
{
	namespace application = multi_uav::application;
	namespace avoidance = multi_uav::avoidance;
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;
	namespace detection = multi_uav::detection;
	namespace monitoring = multi_uav::monitoring;

	const core::UavId kSelfId = 1;
	const core::UavId kPeerId = 2;
	const core::UavId kControllerId = 99;
	const double kTolerance = 1.0e-8;

	bool check(bool condition, const std::string& message)
	{
		if (!condition)
		{
			std::cerr << "FAILED: " << message << std::endl;
			return false;
		}
		return true;
	}

	core::Velocity3D velocity(double east, double north, double up = 0.0)
	{
		core::Velocity3D result;
		result.east_mps = east;
		result.north_mps = north;
		result.up_mps = up;
		return result;
	}

	core::UavState state(
		core::UavId id,
		core::TimestampMs timestamp_ms,
		double east,
		double north,
		const core::Velocity3D& current_velocity)
	{
		core::UavState result;
		result.uav_id = id;
		result.timestamp_ms = timestamp_ms;
		result.position.east_m = east;
		result.position.north_m = north;
		result.position.up_m = 100.0;
		result.velocity = current_velocity;
		return result;
	}

	bool sameVelocity(
		const core::Velocity3D& lhs,
		const core::Velocity3D& rhs,
		double tolerance = kTolerance)
	{
		return std::fabs(lhs.east_mps - rhs.east_mps) <= tolerance &&
			std::fabs(lhs.north_mps - rhs.north_mps) <= tolerance &&
			std::fabs(lhs.up_mps - rhs.up_mps) <= tolerance;
	}

	bool finiteVelocity(const core::Velocity3D& value)
	{
		return std::isfinite(value.east_mps) &&
			std::isfinite(value.north_mps) &&
			std::isfinite(value.up_mps);
	}

	class CountingDetectionReportSource final :
		public application::IDetectionReportSource
	{
	public:
		explicit CountingDetectionReportSource(
			application::IDetectionReportSource& source)
			: source_(source)
		{
		}

		detection::ConflictDetectionReport detect() override
		{
			++call_count;
			return source_.detect();
		}

		int call_count = 0;

	private:
		application::IDetectionReportSource& source_;
	};

	struct Pipeline
	{
		explicit Pipeline(
			core::TimestampMs evaluation_time,
			const core::Velocity3D& preferred)
			: now_ms(evaluation_time),
			  cache(makeCacheConfig()),
			  ingestion(controller_node, cache, collector),
			  detection_source(
				  cache,
				  detection_service,
				  kSelfId,
				  [this]() { return now_ms; }),
			  counting_source(detection_source),
			  avoidance_service(planner),
			  avoidance_adapter(avoidance_service),
			  preferred_source(preferred),
			  command_sink(controller_node),
			  avoidance_application(
				  counting_source,
				  preferred_source,
				  avoidance_adapter,
				  command_sink),
			  alert_sink(self_node),
			  alert_application(
				  application::CollisionAlertApplicationConfig(),
				  counting_source,
				  alert_sink),
			  pipeline_config(makePipelineConfig())
		{
			detection_control_pipeline.reset(new
			application::DetectionCollisionAlertPipeline(
				pipeline_config,
				controller_node,
				controller_node,
				ingestion,
				counting_source,
				alert_application,
				avoidance_application));
		}

		static application::DetectionCollisionAlertPipelineConfig
		makePipelineConfig()
		{
			application::DetectionCollisionAlertPipelineConfig config;
			config.authoritative_reporter_id = kControllerId;
			return config;
		}

		static detection::UavStateCacheConfig makeCacheConfig()
		{
			detection::UavStateCacheConfig config;
			config.max_state_age_ms = 1000;
			return config;
		}

		bool start()
		{
			return self_node.start(kSelfId) &&
				peer_node.start(kPeerId) &&
				controller_node.start(kControllerId);
		}

		bool publishStates(
			const core::UavState& self_state,
			const core::UavState& peer_state)
		{
			return self_node.publishState(self_state) &&
				peer_node.publishState(peer_state);
		}

		communication::MockCommunication self_node;
		communication::MockCommunication peer_node;
		communication::MockCommunication controller_node;
		core::TimestampMs now_ms;
		detection::UavStateCache cache;
		monitoring::SystemStatusDataCollector collector;
		application::UavStateIngestionService ingestion;
		detection::ConflictDetectionService detection_service;
		application::DetectionReportSource detection_source;
		CountingDetectionReportSource counting_source;
		avoidance::DelayAwareOrcaPlanner planner;
		avoidance::AvoidanceService avoidance_service;
		application::AvoidanceServiceAdapter avoidance_adapter;
		application::FixedPreferredVelocitySource preferred_source;
		application::CommunicationCommandSink command_sink;
		application::AvoidanceApplication avoidance_application;
		application::CommunicationCollisionAlertSink alert_sink;
		application::CollisionAlertApplication alert_application;
		application::DetectionCollisionAlertPipelineConfig pipeline_config;
		std::unique_ptr<application::DetectionCollisionAlertPipeline>
			detection_control_pipeline;
	};

	bool testProductionPipelineSharesOneReport()
	{
		Pipeline pipeline(12000, velocity(5.0, 0.0));
		bool ok = check(pipeline.start(), "start production pipeline");
		ok = check(pipeline.publishStates(
			state(kSelfId, 12000, -10.0, 0.0, velocity(5.0, 0.0)),
			state(kPeerId, 12000, 10.0, 0.0, velocity(-5.0, 0.0))),
			"publish production pipeline states") && ok;
		const application::DetectionCollisionAlertPipelineReport report =
			pipeline.detection_control_pipeline->step(
				state(kSelfId, 12000, -10.0, 0.0, velocity(5.0, 0.0)),
				12000);
		ok = check(report.detection_executed &&
				report.avoidance_executed &&
				report.avoidance_succeeded &&
				pipeline.counting_source.call_count == 1,
			"production pipeline did not share one detection report") && ok;
		core::AvoidanceCommand command;
		ok = check(pipeline.self_node.takeLatestAvoidanceCommand(command) &&
			command.timestamp_ms == 12000 && command.uav_id == kSelfId,
			"production pipeline did not publish command") && ok;
		pipeline.controller_node.stop();
		pipeline.peer_node.stop();
		pipeline.self_node.stop();
		return ok;
	}

	bool testFreshConflictAndSharedReport()
	{
		Pipeline pipeline(10000, velocity(5.0, 0.0));
		bool ok = check(pipeline.start(), "start conflict pipeline");
		ok = check(pipeline.publishStates(
			state(kSelfId, 10000, -10.0, 0.0, velocity(5.0, 0.0)),
			state(kPeerId, 10000, 10.0, 0.0, velocity(-5.0, 0.0))),
			"publish fresh conflict states") && ok;
		const application::UavStateIngestionReport ingestion =
			pipeline.ingestion.step();
		ok = check(ingestion.received_count == 2 &&
			ingestion.inserted_count == 2,
			"ingest both fresh states through MockCommunication") && ok;

		// 一个周期只检测一次；两个 application 共享同一不可变报告。
		const detection::ConflictDetectionReport report =
			pipeline.counting_source.detect();
		ok = check(report.has_aligned_self_state &&
			report.peer_evaluations.size() == 1 &&
			report.peer_evaluations[0].conflict_result.conflict,
			"real detector reports conflict") && ok;
		const application::CollisionAlertStepReport alert_step =
			pipeline.alert_application.step(report);
		const bool avoidance_step =
			pipeline.avoidance_application.step(report);
		ok = check(pipeline.counting_source.call_count == 1,
			"shared report does not trigger a second detection") && ok;
		ok = check(alert_step.published_count == 1,
			"collision alert uses shared report") && ok;
		ok = check(avoidance_step,
			"avoidance application publishes conflict command") && ok;

		core::AvoidanceCommand command;
		ok = check(pipeline.self_node.takeLatestAvoidanceCommand(command),
			"take conflict command from MockCommunication") && ok;
		ok = check(command.uav_id == kSelfId &&
			command.timestamp_ms == report.evaluation_timestamp_ms &&
			command.active && finiteVelocity(command.desired_velocity),
			"conflict command identity, timestamp and safety fields") && ok;
		ok = check(!sameVelocity(
			command.desired_velocity, velocity(5.0, 0.0)),
			"real DelayAwareOrcaPlanner changes dangerous velocity") && ok;

		const std::vector<core::CollisionAlert> alerts =
			pipeline.self_node.takeReceivedCollisionAlerts();
		ok = check(alerts.size() == 1 &&
			alerts[0].alert_timestamp_ms == report.evaluation_timestamp_ms &&
			command.timestamp_ms == alerts[0].alert_timestamp_ms,
			"alert and command preserve shared report timestamp") && ok;
		return ok;
	}

	bool testNoConflictStillPublishes()
	{
		const core::Velocity3D preferred = velocity(4.0, 1.0, 0.25);
		Pipeline pipeline(20000, preferred);
		bool ok = check(pipeline.start(), "start no-conflict pipeline");
		ok = check(pipeline.publishStates(
			state(kSelfId, 20000, -50.0, 0.0, preferred),
			state(kPeerId, 20000, 150.0, 0.0, preferred)),
			"publish no-conflict states") && ok;
		pipeline.ingestion.step();
		const detection::ConflictDetectionReport report =
			pipeline.counting_source.detect();
		ok = check(report.peer_evaluations.size() == 1 &&
			!report.peer_evaluations[0].conflict_result.conflict,
			"real detector reports safe peer") && ok;
		ok = check(pipeline.avoidance_application.step(report),
			"inactive command is still published") && ok;
		core::AvoidanceCommand command;
		ok = check(pipeline.self_node.takeLatestAvoidanceCommand(command) &&
			!command.active && command.uav_id == kSelfId &&
			command.timestamp_ms == report.evaluation_timestamp_ms &&
			sameVelocity(command.desired_velocity, preferred),
			"inactive command preserves preferred velocity") && ok;
		return ok;
	}

	bool testPeerAgeBoundary()
	{
		bool ok = true;
		{
			Pipeline pipeline(30000, velocity(5.0, 0.0));
			ok = check(pipeline.start(), "start 1000ms pipeline") && ok;
			pipeline.publishStates(
				state(kSelfId, 30000, -10.0, 0.0, velocity(5.0, 0.0)),
				state(kPeerId, 29000, 15.0, 0.0, velocity(-5.0, 0.0)));
			pipeline.ingestion.step();
			const detection::ConflictDetectionReport report =
				pipeline.counting_source.detect();
			ok = check(report.peer_evaluations.size() == 1 &&
				report.stale_peer_ids.empty() &&
				report.peer_evaluations[0].peer_source_timestamp_ms == 29000,
				"peer age 1000ms remains detectable") && ok;
			pipeline.avoidance_application.step(report);
			core::AvoidanceCommand command;
			ok = check(pipeline.self_node.takeLatestAvoidanceCommand(command) &&
				command.active,
				"1000ms peer still affects command") && ok;
		}
		{
			Pipeline pipeline(30000, velocity(5.0, 0.0));
			ok = check(pipeline.start(), "start 1001ms pipeline") && ok;
			pipeline.publishStates(
				state(kSelfId, 30000, -10.0, 0.0, velocity(5.0, 0.0)),
				state(kPeerId, 28999, 15.005, 0.0, velocity(-5.0, 0.0)));
			pipeline.ingestion.step();
			const detection::ConflictDetectionReport report =
				pipeline.counting_source.detect();
			ok = check(report.peer_evaluations.empty() &&
				report.stale_peer_ids.size() == 1 &&
				report.stale_peer_ids[0] == kPeerId,
				"peer age 1001ms exits detection") && ok;
			pipeline.avoidance_application.step(report);
			core::AvoidanceCommand command;
			ok = check(pipeline.self_node.takeLatestAvoidanceCommand(command) &&
				!command.active,
				"stale peer no longer affects avoidance") && ok;
		}
		return ok;
	}

	bool testInvalidSelfDoesNotPublish()
	{
		bool ok = true;
		{
			Pipeline pipeline(40000, velocity(3.0, 0.0));
			ok = check(pipeline.start(), "start missing-self pipeline") && ok;
			pipeline.peer_node.publishState(
				state(kPeerId, 40000, 10.0, 0.0, velocity(-3.0, 0.0)));
			pipeline.ingestion.step();
			const detection::ConflictDetectionReport report =
				pipeline.counting_source.detect();
			ok = check(!report.has_aligned_self_state &&
				!pipeline.avoidance_application.step(report),
				"missing self fails application step") && ok;
			core::AvoidanceCommand command;
			ok = check(!pipeline.self_node.takeLatestAvoidanceCommand(command),
				"missing self publishes no UAV 0 command") && ok;
		}
		{
			Pipeline pipeline(40000, velocity(3.0, 0.0));
			ok = check(pipeline.start(), "start expired-self pipeline") && ok;
			pipeline.publishStates(
				state(kSelfId, 38999, -10.0, 0.0, velocity(3.0, 0.0)),
				state(kPeerId, 40000, 10.0, 0.0, velocity(-3.0, 0.0)));
			pipeline.ingestion.step();
			const detection::ConflictDetectionReport report =
				pipeline.counting_source.detect();
			ok = check(!report.has_aligned_self_state &&
				report.self_state_status == detection::StateReadStatus::Stale &&
				!pipeline.avoidance_application.step(report),
				"expired self fails application step") && ok;
			core::AvoidanceCommand command;
			ok = check(!pipeline.self_node.takeLatestAvoidanceCommand(command),
				"expired self publishes no command") && ok;
		}
		return ok;
	}

	bool runStateAgeCase(
		core::TimestampMs peer_age_ms,
		core::AvoidanceCommand& command,
		double& observed_age_s)
	{
		const core::TimestampMs now_ms = 50000;
		Pipeline pipeline(now_ms, velocity(5.0, 0.0));
		if (!pipeline.start())
		{
			return false;
		}
		const double age_s = static_cast<double>(peer_age_ms) / 1000.0;
		if (!pipeline.publishStates(
			state(kSelfId, now_ms, -10.0, 0.0, velocity(5.0, 0.0)),
			state(
				kPeerId,
				now_ms - peer_age_ms,
				10.0 + 5.0 * age_s,
				0.0,
				velocity(-5.0, 0.0))))
		{
			return false;
		}
		pipeline.ingestion.step();
		const detection::ConflictDetectionReport report =
			pipeline.counting_source.detect();
		if (report.peer_evaluations.size() != 1)
		{
			return false;
		}
		observed_age_s =
			(static_cast<double>(report.evaluation_timestamp_ms) -
				static_cast<double>(
					report.peer_evaluations[0].peer_source_timestamp_ms)) /
			1000.0;
		return pipeline.avoidance_application.step(report) &&
			pipeline.self_node.takeLatestAvoidanceCommand(command);
	}

	bool testStateAgeReachesDelayAwareOrca()
	{
		core::AvoidanceCommand fresh_command;
		core::AvoidanceCommand aged_command;
		double fresh_age_s = -1.0;
		double aged_age_s = -1.0;
		bool ok = check(runStateAgeCase(
			0, fresh_command, fresh_age_s), "run fresh StateAge case");
		ok = check(runStateAgeCase(
			1000, aged_command, aged_age_s), "run aged StateAge case") && ok;
		ok = check(std::fabs(fresh_age_s) <= kTolerance &&
			std::fabs(aged_age_s - 1.0) <= kTolerance,
			"StateAge derives from one detection report") && ok;
		ok = check(!sameVelocity(
			fresh_command.desired_velocity,
			aged_command.desired_velocity,
			1.0e-6),
			"DelayAwareOrcaPlanner responds to report StateAge") && ok;
		return ok;
	}

	bool testDuplicateAndOutOfOrderStates()
	{
		const core::Velocity3D preferred = velocity(4.0, 0.0);
		Pipeline pipeline(60000, preferred);
		bool ok = check(pipeline.start(), "start ordering pipeline");
		pipeline.publishStates(
			state(kSelfId, 60000, -50.0, 0.0, preferred),
			state(kPeerId, 59900, 150.0, 0.0, preferred));
		pipeline.ingestion.step();

		pipeline.peer_node.publishState(
			state(kPeerId, 59900, -30.0, 0.0, velocity(-4.0, 0.0)));
		pipeline.peer_node.publishState(
			state(kPeerId, 59899, -20.0, 0.0, velocity(-4.0, 0.0)));
		pipeline.peer_node.publishState(
			state(kPeerId, 60000, 150.0, 0.0, preferred));
		const application::UavStateIngestionReport ingestion =
			pipeline.ingestion.step();
		ok = check(ingestion.duplicate_count == 1 &&
			ingestion.out_of_order_count == 1 &&
			ingestion.updated_count == 1,
			"ingestion applies cache duplicate/order policy") && ok;
		const detection::ConflictDetectionReport report =
			pipeline.counting_source.detect();
		ok = check(report.peer_evaluations.size() == 1 &&
			report.peer_evaluations[0].peer_source_timestamp_ms == 60000 &&
			!report.peer_evaluations[0].conflict_result.conflict,
			"detector sees only newest accepted peer state") && ok;
		pipeline.avoidance_application.step(report);
		core::AvoidanceCommand command;
		ok = check(pipeline.self_node.takeLatestAvoidanceCommand(command) &&
			!command.active && sameVelocity(command.desired_velocity, preferred),
			"rejected states do not create an erroneous control result") && ok;
		return ok;
	}

	bool testLatestCommandSemantics()
	{
		communication::MockCommunication sender;
		communication::MockCommunication receiver;
		bool ok = check(sender.start(41) && receiver.start(42),
			"start latest-command nodes");
		core::AvoidanceCommand oldest;
		oldest.uav_id = 42;
		oldest.timestamp_ms = 100;
		oldest.desired_velocity = velocity(1.0, 0.0);
		core::AvoidanceCommand newest = oldest;
		newest.timestamp_ms = 300;
		newest.desired_velocity = velocity(3.0, 0.0);
		core::AvoidanceCommand delayed = oldest;
		delayed.timestamp_ms = 200;
		delayed.desired_velocity = velocity(2.0, 0.0);
		ok = check(sender.publishAvoidanceCommand(oldest) &&
			sender.publishAvoidanceCommand(newest) &&
			sender.publishAvoidanceCommand(delayed),
			"publish multiple commands") && ok;
		core::AvoidanceCommand output;
		ok = check(receiver.takeLatestAvoidanceCommand(output) &&
			output.timestamp_ms == newest.timestamp_ms &&
			sameVelocity(output.desired_velocity, newest.desired_velocity),
			"receiver takes newest acceptable command") && ok;
		ok = check(!receiver.takeLatestAvoidanceCommand(output),
			"latest command has take semantics") && ok;
		return ok;
	}
}

int main()
{
	bool ok = true;
	ok = testFreshConflictAndSharedReport() && ok;
	ok = testProductionPipelineSharesOneReport() && ok;
	ok = testNoConflictStillPublishes() && ok;
	ok = testPeerAgeBoundary() && ok;
	ok = testInvalidSelfDoesNotPublish() && ok;
	ok = testStateAgeReachesDelayAwareOrca() && ok;
	ok = testDuplicateAndOutOfOrderStates() && ok;
	ok = testLatestCommandSemantics() && ok;

	if (!ok)
	{
		return 1;
	}

	std::cout << "Detection-to-avoidance Mock integration passed."
		<< std::endl;
	return 0;
}
