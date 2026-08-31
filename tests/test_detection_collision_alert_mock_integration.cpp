#include "multi_uav/application/CollisionAlertApplication.hpp"
#include "multi_uav/application/CommunicationCollisionAlertSink.hpp"
#include "multi_uav/application/DetectionReportSource.hpp"
#include "multi_uav/application/UavStateIngestionService.hpp"
#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"
#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"

#include <iostream>
#include <string>
#include <vector>

namespace
{
	namespace application = multi_uav::application;
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;
	namespace detection = multi_uav::detection;
	namespace monitoring = multi_uav::monitoring;

	bool check(bool condition, const std::string& message)
	{
		if (!condition)
		{
			std::cerr << "FAILED: " << message << std::endl;
			return false;
		}
		return true;
	}

	core::UavState state(
		core::UavId id,
		core::TimestampMs timestamp_ms,
		double east_m,
		double east_mps)
	{
		core::UavState result;
		result.uav_id = id;
		result.timestamp_ms = timestamp_ms;
		result.position.east_m = east_m;
		result.position.up_m = 100.0;
		result.velocity.east_mps = east_mps;
		return result;
	}

	const core::CollisionAlert* takeSingle(
		communication::MockCommunication& communication)
	{
		static core::CollisionAlert result;
		const std::vector<core::CollisionAlert> alerts =
			communication.takeReceivedCollisionAlerts();
		if (alerts.size() != 1)
		{
			return nullptr;
		}
		result = alerts.front();
		return &result;
	}
}

int main()
{
	communication::MockCommunication detection_node;
	communication::MockCommunication peer_node;

	if (!check(detection_node.start(1),
			"failed to start detection node") ||
		!check(peer_node.start(2), "failed to start peer node"))
	{
		return 1;
	}

	detection::UavStateCacheConfig cache_config;
	cache_config.max_state_age_ms = 1000;
	detection::UavStateCache cache(cache_config);
	monitoring::SystemStatusDataCollector collector;
	application::UavStateIngestionService ingestion(
		detection_node, cache, collector);
	detection::ConflictDetectionService detection_service;
	core::TimestampMs now_ms = 10000;
	application::DetectionReportSource detection_source(
		cache,
		detection_service,
		1,
		[&now_ms]() { return now_ms; });
	application::CommunicationCollisionAlertSink sink(detection_node);
	application::CollisionAlertApplicationConfig alert_config;
	alert_config.critical_tcpa_s = 5.0;
	application::CollisionAlertApplication alert_application(
		alert_config, detection_source, sink);

	std::vector<core::UavState> self_batch;
	self_batch.push_back(state(1, now_ms, 0.0, 5.0));
	ingestion.ingestBatch(self_batch);
	peer_node.publishState(state(2, now_ms, 200.0, -5.0));
	ingestion.step();

	if (!check(alert_application.step().published_count == 1,
			"warning conflict was not published"))
	{
		return 1;
	}

	const core::CollisionAlert* warning = takeSingle(detection_node);
	if (!check(warning != nullptr && warning->active &&
			warning->sequence_number == 0 &&
			warning->risk_level == core::CollisionRiskLevel::WARNING,
		"expected first WARNING alert"))
	{
		return 1;
	}

	now_ms = 11000;
	self_batch.clear();
	self_batch.push_back(state(1, now_ms, 75.0, 5.0));
	ingestion.ingestBatch(self_batch);
	peer_node.publishState(state(2, now_ms, 125.0, -5.0));
	ingestion.step();
	alert_application.step();
	const core::CollisionAlert* critical = takeSingle(detection_node);

	if (!check(critical != nullptr && critical->active &&
			critical->sequence_number == 1 &&
			critical->risk_level == core::CollisionRiskLevel::CRITICAL,
		"expected CRITICAL alert at the TCPA threshold"))
	{
		return 1;
	}

	// A stale peer must not be interpreted as conflict resolution.
	now_ms = 12001;
	self_batch.clear();
	self_batch.push_back(state(1, now_ms, 80.0, 5.0));
	ingestion.ingestBatch(self_batch);
	const application::CollisionAlertStepReport stale_step =
		alert_application.step();
	if (!check(stale_step.stale_peer_count == 1 &&
			stale_step.published_count == 0 &&
			detection_node.takeReceivedCollisionAlerts().empty(),
		"stale peer incorrectly cleared the active alert"))
	{
		return 1;
	}

	// Once fresh data proves the pair safe, publish the explicit clear.
	now_ms = 12100;
	self_batch.clear();
	self_batch.push_back(state(1, now_ms, 80.5, 5.0));
	ingestion.ingestBatch(self_batch);
	peer_node.publishState(state(2, now_ms, 130.0, 5.0));
	ingestion.step();
	alert_application.step();
	const core::CollisionAlert* cleared = takeSingle(detection_node);

	if (!check(cleared != nullptr && !cleared->active &&
			cleared->sequence_number == 2 &&
			cleared->risk_level == core::CollisionRiskLevel::NONE,
		"fresh safe state did not publish an explicit clear"))
	{
		return 1;
	}

	detection_node.stop();
	peer_node.stop();
	std::cout << "Detection COLLISION_ALERT Mock integration passed."
		<< std::endl;
	return 0;
}
