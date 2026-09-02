#include "multi_uav/application/CollisionAlertApplication.hpp"
#include "multi_uav/application/CommunicationCollisionAlertSink.hpp"
#include "multi_uav/application/DetectionCollisionAlertPipeline.hpp"
#include "multi_uav/application/DetectionReportSource.hpp"
#include "multi_uav/application/UavStateIngestionService.hpp"
#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"
#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"

#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace
{
	namespace application = multi_uav::application;
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;
	namespace detection = multi_uav::detection;
	namespace monitoring = multi_uav::monitoring;

	const core::UavId kSelfId = 1;
	const core::UavId kPeerId = 2;
	const std::uint32_t kAuthorityId = 9000;

	void require(bool condition, const char* message)
	{
		if (!condition)
		{
			throw std::runtime_error(message);
		}
	}

	core::UavState makeState(
		core::UavId uav_id,
		core::TimestampMs timestamp_ms,
		double east_m,
		double east_mps)
	{
		core::UavState state;
		state.uav_id = uav_id;
		state.timestamp_ms = timestamp_ms;
		state.position.east_m = east_m;
		state.position.up_m = 100.0;
		state.velocity.east_mps = east_mps;
		return state;
	}

	application::DetectionCollisionAlertPipelineConfig makePipelineConfig()
	{
		application::DetectionCollisionAlertPipelineConfig config;
		config.authoritative_reporter_id = kAuthorityId;
		return config;
	}

	struct Fixture
	{
		Fixture()
			: ingestion(detection_node, cache, collector),
			  now_ms(10000),
			  detection_source(
				  cache,
				  detection_service,
				  kSelfId,
				  [this]() { return now_ms; }),
			  alert_sink(detection_node),
			  alert_application(
				  application::CollisionAlertApplicationConfig(),
				  detection_source,
				  alert_sink),
			  pipeline_config(makePipelineConfig()),
			  pipeline(
				  pipeline_config,
				  detection_node,
				  detection_node,
				  ingestion,
				  alert_application)
		{
			require(detection_node.start(kSelfId),
				"failed to start detection node");
			require(peer_node.start(kPeerId),
				"failed to start peer node");
			require(authority_monitor.start(kAuthorityId),
				"failed to start authority monitor");
		}

		~Fixture()
		{
			authority_monitor.stop();
			peer_node.stop();
			detection_node.stop();
		}

		void advance()
		{
			now_ms += 100;
		}

		void publishAuthority(bool experiment_running = true)
		{
			core::SystemStatus status;
			status.reporter_id = kAuthorityId;
			status.sequence_number = next_status_sequence++;
			status.timestamp_ms = now_ms;
			status.health_level = core::SystemHealthLevel::HEALTHY;
			status.experiment_running = experiment_running;
			status.communication_healthy = true;
			status.active_uav_count = 2;
			require(authority_monitor.publishSystemStatus(status),
				"failed to publish authority status");
		}

		void publishConflictState()
		{
			require(peer_node.publishState(
				makeState(kPeerId, now_ms, 100.0, -5.0)),
				"failed to publish conflict state");
		}

		void publishSafeState()
		{
			require(peer_node.publishState(
				makeState(kPeerId, now_ms, 200.0, 5.0)),
				"failed to publish safe state");
		}

		application::DetectionCollisionAlertPipelineReport step()
		{
			return pipeline.step(
				makeState(kSelfId, now_ms, 0.0, 5.0),
				now_ms);
		}

		core::CollisionAlert takeOneAlert()
		{
			const std::vector<core::CollisionAlert> alerts =
				detection_node.takeReceivedCollisionAlerts();
			require(alerts.size() == 1, "expected exactly one alert");
			return alerts.front();
		}

		communication::MockCommunication detection_node;
		communication::MockCommunication peer_node;
		communication::MockCommunication authority_monitor;
		detection::UavStateCache cache;
		monitoring::SystemStatusDataCollector collector;
		application::UavStateIngestionService ingestion;
		core::TimestampMs now_ms;
		detection::ConflictDetectionService detection_service;
		application::DetectionReportSource detection_source;
		application::CommunicationCollisionAlertSink alert_sink;
		application::CollisionAlertApplication alert_application;
		application::DetectionCollisionAlertPipelineConfig pipeline_config;
		application::DetectionCollisionAlertPipeline pipeline;
		std::uint64_t next_status_sequence = 1;
	};
}

int main()
{
	try
	{
		Fixture fixture;

		// Establish one active alert under healthy communication.
		fixture.publishAuthority();
		fixture.publishConflictState();
		auto report = fixture.step();
		require(report.communication_mode ==
			application::DetectionCommunicationMode::Healthy,
			"healthy baseline was not healthy");
		require(fixture.takeOneAlert().active,
			"healthy baseline did not publish an active alert");

		// A UAV_STATE Deadline event wins over a valid sample in the same tick.
		// Degraded mode keeps the real safe result and may clear the alert.
		fixture.advance();
		fixture.detection_node.reportDeadlineMiss(
			communication::CommunicationTopic::UAV_STATE,
			fixture.now_ms);
		fixture.publishAuthority();
		fixture.publishSafeState();
		report = fixture.step();
		require(report.communication_health_observed_at_ms == fixture.now_ms &&
			report.uav_state_deadline_miss_observed &&
			report.uav_state_deadline_active &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Degraded,
			"UAV_STATE Deadline miss was not latched as degraded");
		require(!fixture.takeOneAlert().active,
			"degraded mode did not preserve the safe detection result");

		fixture.advance();
		fixture.publishAuthority();
		report = fixture.step();
		require(report.uav_state_deadline_active &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Degraded,
			"UAV_STATE Deadline latch recovered without a new peer sample");

		fixture.advance();
		fixture.publishAuthority();
		fixture.publishSafeState();
		report = fixture.step();
		require(!report.uav_state_deadline_active &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Healthy,
			"later valid UAV_STATE did not recover Deadline mode");

		// Reactivate the alert, then verify liveliness loss blocks a clear.
		fixture.advance();
		fixture.publishAuthority();
		fixture.publishConflictState();
		report = fixture.step();
		require(fixture.takeOneAlert().active,
			"failed to reactivate alert before liveliness test");

		fixture.advance();
		fixture.detection_node.reportLivelinessChange(
			communication::CommunicationTopic::UAV_STATE,
			false,
			fixture.now_ms);
		fixture.publishAuthority();
		fixture.publishSafeState();
		report = fixture.step();
		require(report.uav_state_liveliness_lost &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Critical &&
			report.collision_alert.suppressed_clear_count == 1 &&
			fixture.detection_node.takeReceivedCollisionAlerts().empty(),
			"UAV_STATE liveliness loss did not suppress active clear");

		// Alive and data in the same tick only arm recovery. A later accepted
		// peer sample is required before Critical mode can clear.
		fixture.advance();
		fixture.detection_node.reportLivelinessChange(
			communication::CommunicationTopic::UAV_STATE,
			true,
			fixture.now_ms);
		fixture.publishAuthority();
		fixture.publishSafeState();
		report = fixture.step();
		require(report.uav_state_liveliness_lost &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Critical,
			"same-tick UAV_STATE sample cleared liveliness loss");

		fixture.advance();
		fixture.publishAuthority();
		report = fixture.step();
		require(report.uav_state_liveliness_lost,
			"UAV_STATE liveliness recovered without later peer data");

		fixture.advance();
		fixture.publishAuthority();
		fixture.publishSafeState();
		report = fixture.step();
		require(!report.uav_state_liveliness_lost &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Healthy &&
			!fixture.takeOneAlert().active,
			"UAV_STATE liveliness did not recover after later peer data");

		// SYSTEM_STATUS Deadline makes the authority itself untrusted. Only a
		// later accepted status from the configured reporter may recover it.
		fixture.advance();
		fixture.publishAuthority();
		fixture.publishConflictState();
		fixture.step();
		require(fixture.takeOneAlert().active,
			"failed to reactivate alert before status Deadline test");

		fixture.advance();
		fixture.detection_node.reportDeadlineMiss(
			communication::CommunicationTopic::SYSTEM_STATUS,
			fixture.now_ms);
		fixture.publishAuthority();
		fixture.publishSafeState();
		report = fixture.step();
		require(report.system_status_deadline_miss_observed &&
			report.system_status_deadline_active &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Untrusted &&
			report.collision_alert.suppressed_clear_count == 1,
			"SYSTEM_STATUS Deadline did not force Untrusted mode");

		fixture.advance();
		fixture.publishSafeState();
		report = fixture.step();
		require(report.system_status_deadline_active,
			"peer data incorrectly recovered SYSTEM_STATUS Deadline");

		fixture.advance();
		fixture.publishAuthority();
		fixture.publishSafeState();
		report = fixture.step();
		require(!report.system_status_deadline_active &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Healthy &&
			!fixture.takeOneAlert().active,
			"authority status did not recover SYSTEM_STATUS Deadline");

		// SYSTEM_STATUS liveliness follows the same two-phase recovery and
		// preserves an active alert while the monitor is untrusted.
		fixture.advance();
		fixture.publishAuthority();
		fixture.publishConflictState();
		fixture.step();
		require(fixture.takeOneAlert().active,
			"failed to reactivate alert before status liveliness test");

		fixture.advance();
		fixture.detection_node.reportLivelinessChange(
			communication::CommunicationTopic::SYSTEM_STATUS,
			false,
			fixture.now_ms);
		fixture.publishAuthority();
		fixture.publishSafeState();
		report = fixture.step();
		require(report.system_status_liveliness_lost &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Untrusted &&
			report.collision_alert.suppressed_clear_count == 1,
			"SYSTEM_STATUS liveliness loss did not force Untrusted mode");

		fixture.advance();
		fixture.detection_node.reportLivelinessChange(
			communication::CommunicationTopic::SYSTEM_STATUS,
			true,
			fixture.now_ms);
		fixture.publishAuthority();
		fixture.publishSafeState();
		report = fixture.step();
		require(report.system_status_liveliness_lost,
			"same-tick authority status cleared liveliness loss");

		fixture.advance();
		fixture.publishSafeState();
		report = fixture.step();
		require(report.system_status_liveliness_lost,
			"SYSTEM_STATUS liveliness recovered without later authority data");

		fixture.advance();
		fixture.publishAuthority();
		fixture.publishSafeState();
		report = fixture.step();
		require(!report.system_status_liveliness_lost &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Healthy &&
			!fixture.takeOneAlert().active,
			"SYSTEM_STATUS liveliness did not complete two-phase recovery");

		// Paused remains the scheduling outcome even when QoS anomalies exist.
		fixture.advance();
		fixture.detection_node.reportDeadlineMiss(
			communication::CommunicationTopic::UAV_STATE,
			fixture.now_ms);
		fixture.detection_node.reportLivelinessChange(
			communication::CommunicationTopic::SYSTEM_STATUS,
			false,
			fixture.now_ms);
		fixture.publishAuthority(false);
		fixture.publishConflictState();
		report = fixture.step();
		require(report.communication_mode ==
				application::DetectionCommunicationMode::Paused &&
			!report.detection_executed,
			"QoS anomaly overrode Paused scheduling semantics");

		std::cout << "Detection communication health policy tests passed."
			<< std::endl;
		return EXIT_SUCCESS;
	}
	catch (const std::exception& error)
	{
		std::cerr << "[FAIL] " << error.what() << std::endl;
		return EXIT_FAILURE;
	}
}
