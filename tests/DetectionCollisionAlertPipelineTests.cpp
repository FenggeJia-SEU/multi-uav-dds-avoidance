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

	bool check(bool condition, const char* message)
	{
		if (!condition)
		{
			std::cerr << "[FAIL] " << message << std::endl;
			return false;
		}

		return true;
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

	core::SystemStatus makeStatus(
		std::uint32_t reporter_id,
		std::uint64_t sequence_number,
		core::TimestampMs timestamp_ms,
		core::SystemHealthLevel health_level,
		bool experiment_running = true,
		bool communication_healthy = true)
	{
		core::SystemStatus status;
		status.reporter_id = reporter_id;
		status.sequence_number = sequence_number;
		status.timestamp_ms = timestamp_ms;
		status.health_level = health_level;
		status.experiment_running = experiment_running;
		status.communication_healthy = communication_healthy;
		status.active_uav_count = 2;
		status.max_compute_time_ms = 1.0;
		return status;
	}

	bool takeOneAlert(
		communication::MockCommunication& communication,
		core::CollisionAlert& output)
	{
		const std::vector<core::CollisionAlert> alerts =
			communication.takeReceivedCollisionAlerts();

		if (alerts.size() != 1)
		{
			return false;
		}

		output = alerts.front();
		return true;
	}
}

int main()
{
	const core::UavId self_id = 1;
	const core::UavId peer_id = 2;
	const std::uint32_t authority_id = 9000;
	const std::uint32_t unrelated_reporter_id = 9001;

	communication::MockCommunication detection_node;
	communication::MockCommunication peer_node;
	communication::MockCommunication authority_monitor;
	communication::MockCommunication unrelated_monitor;

	if (!check(detection_node.start(self_id),
			"detection node failed to start") ||
		!check(peer_node.start(peer_id),
			"peer node failed to start") ||
		!check(authority_monitor.start(authority_id),
			"authority monitor failed to start") ||
		!check(unrelated_monitor.start(unrelated_reporter_id),
			"unrelated monitor failed to start"))
	{
		return EXIT_FAILURE;
	}

	detection::UavStateCache cache;
	monitoring::SystemStatusDataCollector collector;
	application::UavStateIngestionService ingestion(
		detection_node, cache, collector);
	detection::ConflictDetectionService detection_service;
	core::TimestampMs now_ms = 10000;
	application::DetectionReportSource detection_source(
		cache,
		detection_service,
		self_id,
		[&now_ms]() { return now_ms; });
	application::CommunicationCollisionAlertSink alert_sink(
		detection_node);
	application::CollisionAlertApplicationConfig alert_config;
	alert_config.critical_tcpa_s = 5.0;
	application::CollisionAlertApplication alert_application(
		alert_config, detection_source, alert_sink);
	application::DetectionCollisionAlertPipelineConfig pipeline_config;
	pipeline_config.authoritative_reporter_id = authority_id;
	application::DetectionCollisionAlertPipeline pipeline(
		pipeline_config,
		detection_node,
		detection_node,
		ingestion,
		alert_application);

	bool invalid_config_rejected = false;
	try
	{
		application::DetectionCollisionAlertPipelineConfig invalid_config;
		application::DetectionCollisionAlertPipeline invalid_pipeline(
			invalid_config,
			detection_node,
			detection_node,
			ingestion,
			alert_application);
	}
	catch (const std::invalid_argument&)
	{
		invalid_config_rejected = true;
	}

	if (!check(invalid_config_rejected,
		"zero authority reporter id was accepted"))
	{
		return EXIT_FAILURE;
	}

	// Missing SYSTEM_STATUS is untrusted, but a new active conflict must still
	// be published conservatively.
	peer_node.publishState(makeState(peer_id, now_ms, 200.0, -5.0));
	application::DetectionCollisionAlertPipelineReport report = pipeline.step(
		makeState(self_id, now_ms, 0.0, 5.0), now_ms);
	core::CollisionAlert alert;

	if (!check(
			report.communication_mode ==
				application::DetectionCommunicationMode::Untrusted &&
			report.detection_executed &&
			report.collision_alert.published_count == 1 &&
			takeOneAlert(detection_node, alert) && alert.active,
		"untrusted startup did not publish a new active alert"))
	{
		return EXIT_FAILURE;
	}

	// Only the configured authority may control detection policy. A healthy
	// authority permits a fresh safe observation to clear the active alert.
	now_ms = 10100;
	unrelated_monitor.publishSystemStatus(makeStatus(
		unrelated_reporter_id,
		1,
		now_ms,
		core::SystemHealthLevel::CRITICAL,
		false,
		false));
	authority_monitor.publishSystemStatus(makeStatus(
		authority_id, 1, now_ms, core::SystemHealthLevel::HEALTHY));
	peer_node.publishState(makeState(peer_id, now_ms, 200.0, 5.0));
	report = pipeline.step(
		makeState(self_id, now_ms, 0.0, 5.0), now_ms);

	if (!check(
			report.received_system_status_count == 2 &&
			report.accepted_authoritative_status_count == 1 &&
			report.cached_system_status_reporter_count == 2 &&
			report.authoritative_status.reporter_id == authority_id &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Healthy &&
			takeOneAlert(detection_node, alert) && !alert.active,
		"authority selection or healthy clear policy failed"))
	{
		return EXIT_FAILURE;
	}

	// Reactivate the same pair under healthy communication.
	now_ms = 10200;
	authority_monitor.publishSystemStatus(makeStatus(
		authority_id, 2, now_ms, core::SystemHealthLevel::HEALTHY));
	peer_node.publishState(makeState(peer_id, now_ms, 100.0, -5.0));
	report = pipeline.step(
		makeState(self_id, now_ms, 0.0, 5.0), now_ms);

	if (!check(report.collision_alert.published_count == 1 &&
			takeOneAlert(detection_node, alert) && alert.active,
		"healthy conflict did not reactivate the alert"))
	{
		return EXIT_FAILURE;
	}

	// CRITICAL communication permits detection but suppresses an active clear.
	now_ms = 10300;
	authority_monitor.publishSystemStatus(makeStatus(
		authority_id, 3, now_ms, core::SystemHealthLevel::CRITICAL));
	peer_node.publishState(makeState(peer_id, now_ms, 200.0, 5.0));
	report = pipeline.step(
		makeState(self_id, now_ms, 0.0, 5.0), now_ms);

	if (!check(
			report.communication_mode ==
				application::DetectionCommunicationMode::Critical &&
			report.detection_executed &&
			report.collision_alert.suppressed_clear_count == 1 &&
			detection_node.takeReceivedCollisionAlerts().empty(),
		"critical communication cleared an active alert"))
	{
		return EXIT_FAILURE;
	}

	// DEGRADED communication keeps the actual detection result and may clear.
	now_ms = 10400;
	authority_monitor.publishSystemStatus(makeStatus(
		authority_id, 4, now_ms, core::SystemHealthLevel::DEGRADED));
	peer_node.publishState(makeState(peer_id, now_ms, 200.0, 5.0));
	report = pipeline.step(
		makeState(self_id, now_ms, 0.0, 5.0), now_ms);

	if (!check(
			report.communication_mode ==
				application::DetectionCommunicationMode::Degraded &&
			takeOneAlert(detection_node, alert) && !alert.active,
		"degraded communication did not retain the safe result"))
	{
		return EXIT_FAILURE;
	}

	// Re-establish an active alert for freshness boundary tests.
	now_ms = 11000;
	authority_monitor.publishSystemStatus(makeStatus(
		authority_id, 5, now_ms, core::SystemHealthLevel::HEALTHY));
	peer_node.publishState(makeState(peer_id, now_ms, 100.0, -5.0));
	report = pipeline.step(
		makeState(self_id, now_ms, 0.0, 5.0), now_ms);
	detection_node.takeReceivedCollisionAlerts();

	// Exactly 3000 ms remains fresh and may clear.
	now_ms = 14000;
	peer_node.publishState(makeState(peer_id, now_ms, 200.0, 5.0));
	report = pipeline.step(
		makeState(self_id, now_ms, 0.0, 5.0), now_ms);

	if (!check(!report.system_status_stale &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Healthy &&
			takeOneAlert(detection_node, alert) && !alert.active,
		"3000 ms SYSTEM_STATUS boundary was not fresh"))
	{
		return EXIT_FAILURE;
	}

	// A 3001 ms old status is stale and forces degraded mode.
	now_ms = 15000;
	authority_monitor.publishSystemStatus(makeStatus(
		authority_id, 6, now_ms, core::SystemHealthLevel::HEALTHY));
	peer_node.publishState(makeState(peer_id, now_ms, 100.0, -5.0));
	pipeline.step(makeState(self_id, now_ms, 0.0, 5.0), now_ms);
	detection_node.takeReceivedCollisionAlerts();

	now_ms = 18001;
	peer_node.publishState(makeState(peer_id, now_ms, 200.0, 5.0));
	report = pipeline.step(
		makeState(self_id, now_ms, 0.0, 5.0), now_ms);

	if (!check(report.system_status_stale &&
			!report.system_status_expired &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Degraded &&
			takeOneAlert(detection_node, alert) && !alert.active,
		"3001 ms SYSTEM_STATUS did not enter degraded mode"))
	{
		return EXIT_FAILURE;
	}

	// Exactly 5000 ms is stale but not expired, so the safe result may clear.
	now_ms = 19000;
	authority_monitor.publishSystemStatus(makeStatus(
		authority_id, 7, now_ms, core::SystemHealthLevel::HEALTHY));
	peer_node.publishState(makeState(peer_id, now_ms, 100.0, -5.0));
	pipeline.step(makeState(self_id, now_ms, 0.0, 5.0), now_ms);
	detection_node.takeReceivedCollisionAlerts();

	now_ms = 24000;
	peer_node.publishState(makeState(peer_id, now_ms, 200.0, 5.0));
	report = pipeline.step(
		makeState(self_id, now_ms, 0.0, 5.0), now_ms);

	if (!check(report.system_status_stale &&
			!report.system_status_expired &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Degraded &&
			takeOneAlert(detection_node, alert) && !alert.active,
		"5000 ms SYSTEM_STATUS boundary was treated as expired"))
	{
		return EXIT_FAILURE;
	}

	// A status older than 5000 ms is untrusted and cannot clear an alert.
	now_ms = 24100;
	authority_monitor.publishSystemStatus(makeStatus(
		authority_id, 8, now_ms, core::SystemHealthLevel::HEALTHY));
	peer_node.publishState(makeState(peer_id, now_ms, 100.0, -5.0));
	pipeline.step(makeState(self_id, now_ms, 0.0, 5.0), now_ms);
	detection_node.takeReceivedCollisionAlerts();

	now_ms = 29101;
	peer_node.publishState(makeState(peer_id, now_ms, 200.0, 5.0));
	report = pipeline.step(
		makeState(self_id, now_ms, 0.0, 5.0), now_ms);

	if (!check(report.system_status_expired &&
			report.communication_mode ==
				application::DetectionCommunicationMode::Untrusted &&
			report.collision_alert.suppressed_clear_count == 1 &&
			detection_node.takeReceivedCollisionAlerts().empty(),
		"expired SYSTEM_STATUS cleared an active alert"))
	{
		return EXIT_FAILURE;
	}

	// Future-dated status is untrusted and also preserves the active alert.
	now_ms = 29200;
	authority_monitor.publishSystemStatus(makeStatus(
		authority_id,
		9,
		now_ms + 1,
		core::SystemHealthLevel::HEALTHY));
	peer_node.publishState(makeState(peer_id, now_ms, 200.0, 5.0));
	report = pipeline.step(
		makeState(self_id, now_ms, 0.0, 5.0), now_ms);

	if (!check(
			report.communication_mode ==
				application::DetectionCommunicationMode::Untrusted &&
			report.collision_alert.suppressed_clear_count == 1 &&
			detection_node.takeReceivedCollisionAlerts().empty(),
		"future SYSTEM_STATUS cleared an active alert"))
	{
		return EXIT_FAILURE;
	}

	// Explicit communication failure is untrusted and preserves the alert.
	now_ms = 29225;
	authority_monitor.publishSystemStatus(makeStatus(
		authority_id,
		10,
		now_ms,
		core::SystemHealthLevel::HEALTHY,
		true,
		false));
	peer_node.publishState(makeState(peer_id, now_ms, 200.0, 5.0));
	report = pipeline.step(
		makeState(self_id, now_ms, 0.0, 5.0), now_ms);

	if (!check(
			report.communication_mode ==
				application::DetectionCommunicationMode::Untrusted &&
			report.collision_alert.suppressed_clear_count == 1 &&
			detection_node.takeReceivedCollisionAlerts().empty(),
		"communication failure cleared an active alert"))
	{
		return EXIT_FAILURE;
	}

	// UNKNOWN health is untrusted even when communication is marked healthy.
	now_ms = 29250;
	authority_monitor.publishSystemStatus(makeStatus(
		authority_id,
		11,
		now_ms,
		core::SystemHealthLevel::UNKNOWN,
		true,
		true));
	peer_node.publishState(makeState(peer_id, now_ms, 200.0, 5.0));
	report = pipeline.step(
		makeState(self_id, now_ms, 0.0, 5.0), now_ms);

	if (!check(
			report.communication_mode ==
				application::DetectionCommunicationMode::Untrusted &&
			report.collision_alert.suppressed_clear_count == 1 &&
			detection_node.takeReceivedCollisionAlerts().empty(),
		"UNKNOWN health cleared an active alert"))
	{
		return EXIT_FAILURE;
	}

	// A stopped experiment still consumes inputs but performs no detection.
	now_ms = 29300;
	authority_monitor.publishSystemStatus(makeStatus(
		authority_id,
		12,
		now_ms,
		core::SystemHealthLevel::HEALTHY,
		false,
		true));
	peer_node.publishState(makeState(peer_id, now_ms, 50.0, -5.0));
	report = pipeline.step(
		makeState(self_id, now_ms, 0.0, 5.0), now_ms);

	if (!check(
			report.communication_mode ==
				application::DetectionCommunicationMode::Paused &&
			!report.detection_executed &&
			report.self_ingestion.received_count == 1 &&
			report.remote_ingestion.received_count == 1 &&
			detection_node.takeReceivedCollisionAlerts().empty(),
		"paused experiment executed detection or failed to ingest inputs"))
	{
		return EXIT_FAILURE;
	}

	unrelated_monitor.stop();
	authority_monitor.stop();
	peer_node.stop();
	detection_node.stop();

	std::cout << "Detection SYSTEM_STATUS pipeline tests passed."
		<< std::endl;
	return EXIT_SUCCESS;
}
