#include "multi_uav/application/CollisionAlertApplication.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
	namespace application = multi_uav::application;
	namespace core = multi_uav::core;
	namespace detection = multi_uav::detection;

	bool check(bool condition, const std::string& message)
	{
		if (!condition)
		{
			std::cerr << "FAILED: " << message << std::endl;
			return false;
		}
		return true;
	}

	class QueueDetectionSource final :
		public application::IDetectionReportSource
	{
	public:
		std::vector<detection::ConflictDetectionReport> reports;
		std::size_t next_index = 0;

		detection::ConflictDetectionReport detect() override
		{
			if (next_index >= reports.size())
			{
				return detection::ConflictDetectionReport();
			}
			return reports[next_index++];
		}
	};

	class RecordingAlertSink final :
		public application::ICollisionAlertSink
	{
	public:
		bool fail_next = false;
		std::vector<core::CollisionAlert> alerts;

		bool publish(const core::CollisionAlert& alert) override
		{
			if (fail_next)
			{
				fail_next = false;
				return false;
			}
			alerts.push_back(alert);
			return true;
		}
	};

	detection::ConflictDetectionReport makeReport(
		core::TimestampMs now_ms,
		bool conflict,
		double tcpa_s)
	{
		detection::ConflictDetectionReport report;
		report.evaluation_timestamp_ms = now_ms;
		report.self_state_status = detection::StateReadStatus::Fresh;
		report.has_aligned_self_state = true;
		report.self_source_timestamp_ms = now_ms - 20;
		report.aligned_self_state.uav_id = 1;
		report.aligned_self_state.timestamp_ms = now_ms;

		detection::PeerConflictEvaluation peer;
		peer.peer_source_timestamp_ms = now_ms - 100;
		peer.aligned_peer_state.uav_id = 2;
		peer.aligned_peer_state.timestamp_ms = now_ms;
		peer.conflict_result.self_id = 1;
		peer.conflict_result.peer_id = 2;
		peer.conflict_result.conflict = conflict;
		peer.conflict_result.tcpa_s = tcpa_s;
		peer.conflict_result.dcpa_3d_m = 3.0;
		peer.conflict_result.horizontal_separation_m = 2.0;
		peer.conflict_result.vertical_separation_m = 1.0;
		report.peer_evaluations.push_back(peer);
		return report;
	}

	bool testLifecycleAndRiskMapping()
	{
		QueueDetectionSource source;
		source.reports.push_back(makeReport(1000, false, 20.0));
		source.reports.push_back(makeReport(1100, true, 8.0));
		source.reports.push_back(makeReport(1200, true, 5.0));
		source.reports.push_back(makeReport(1300, false, 0.0));
		source.reports.push_back(makeReport(1400, false, 0.0));

		RecordingAlertSink sink;
		application::CollisionAlertApplicationConfig config;
		config.critical_tcpa_s = 5.0;
		application::CollisionAlertApplication app(config, source, sink);

		const application::CollisionAlertStepReport safe = app.step();
		if (!check(safe.status ==
				application::CollisionAlertStepStatus::NoAlertUpdate,
			"initial safe observation should not publish"))
		{
			return false;
		}

		const application::CollisionAlertStepReport warning = app.step();
		const application::CollisionAlertStepReport critical = app.step();
		const application::CollisionAlertStepReport clear = app.step();
		const application::CollisionAlertStepReport repeated_safe = app.step();

		if (!check(warning.status ==
				application::CollisionAlertStepStatus::Published,
			"warning conflict should publish") ||
			!check(critical.status ==
				application::CollisionAlertStepStatus::Published,
			"critical conflict should publish") ||
			!check(clear.status ==
				application::CollisionAlertStepStatus::Published,
			"resolved conflict should publish a clear") ||
			!check(repeated_safe.status ==
				application::CollisionAlertStepStatus::NoAlertUpdate,
			"repeated safe state should not republish a clear") ||
			!check(sink.alerts.size() == 3,
			"lifecycle should produce exactly three alerts"))
		{
			return false;
		}

		const core::CollisionAlert& first = sink.alerts[0];
		const core::CollisionAlert& second = sink.alerts[1];
		const core::CollisionAlert& third = sink.alerts[2];

		return check(first.sequence_number == 0 && first.active &&
				first.risk_level == core::CollisionRiskLevel::WARNING,
			"first active alert should be WARNING with sequence zero") &&
			check(second.sequence_number == 1 && second.active &&
				second.risk_level == core::CollisionRiskLevel::CRITICAL,
			"critical TCPA boundary should be CRITICAL") &&
			check(!third.active && third.sequence_number == 2 &&
				third.risk_level == core::CollisionRiskLevel::NONE,
			"clear alert should retain the instance and use NONE risk") &&
			check(first.alert_timestamp_ms == 1100 &&
				first.self_state_timestamp_ms == 1080 &&
				first.peer_state_timestamp_ms == 1000,
			"alert timestamps should preserve source and evaluation times") &&
			check(std::fabs(first.dcpa_3d_m - 3.0) < 1.0e-9 &&
				std::fabs(first.horizontal_separation_m - 2.0) < 1.0e-9 &&
				std::fabs(first.vertical_separation_m - 1.0) < 1.0e-9,
			"CPA fields should map without recomputation");
	}

	bool testStaleDoesNotClearAndFailureRetriesSequence()
	{
		QueueDetectionSource source;
		source.reports.push_back(makeReport(2000, true, 4.0));

		detection::ConflictDetectionReport stale;
		stale.evaluation_timestamp_ms = 3001;
		stale.self_state_status = detection::StateReadStatus::Fresh;
		stale.has_aligned_self_state = true;
		stale.self_source_timestamp_ms = 3001;
		stale.aligned_self_state.uav_id = 1;
		stale.stale_peer_ids.push_back(2);
		source.reports.push_back(stale);

		source.reports.push_back(makeReport(3100, false, 0.0));
		source.reports.push_back(makeReport(3200, true, 4.0));
		source.reports.push_back(makeReport(3300, true, 4.0));

		RecordingAlertSink sink;
		application::CollisionAlertApplicationConfig config;
		application::CollisionAlertApplication app(config, source, sink);

		if (!check(app.step().published_count == 1,
			"initial conflict should publish"))
		{
			return false;
		}

		const application::CollisionAlertStepReport stale_step = app.step();
		if (!check(stale_step.stale_peer_count == 1 &&
				stale_step.published_count == 0,
			"stale peer should not clear an active alert"))
		{
			return false;
		}

		if (!check(app.step().published_count == 1 &&
				!sink.alerts.back().active &&
				sink.alerts.back().sequence_number == 1,
			"fresh safe recovery should clear with the next sequence"))
		{
			return false;
		}

		sink.fail_next = true;
		const application::CollisionAlertStepReport failed = app.step();
		const application::CollisionAlertStepReport retried = app.step();

		return check(failed.status ==
				application::CollisionAlertStepStatus::PublishFailed &&
				failed.failed_count == 1,
			"sink failure should be reported") &&
			check(retried.published_count == 1 &&
				sink.alerts.back().sequence_number == 2,
			"failed publication should retry the same sequence");
	}

	bool testInvalidConfigurationAndMissingSelf()
	{
		QueueDetectionSource source;
		source.reports.push_back(detection::ConflictDetectionReport());
		RecordingAlertSink sink;
		application::CollisionAlertApplicationConfig config;
		config.critical_tcpa_s =
			std::numeric_limits<double>::quiet_NaN();

		bool threw = false;
		try
		{
			application::CollisionAlertApplication invalid(config, source, sink);
		}
		catch (const std::invalid_argument&)
		{
			threw = true;
		}

		config.critical_tcpa_s = 5.0;
		application::CollisionAlertApplication app(config, source, sink);
		return check(threw, "NaN critical threshold should be rejected") &&
			check(app.step().status ==
				application::CollisionAlertStepStatus::MissingSelfState,
				"missing self state should stop alert generation");
	}
}

int main()
{
	if (!testLifecycleAndRiskMapping() ||
		!testStaleDoesNotClearAndFailureRetriesSequence() ||
		!testInvalidConfigurationAndMissingSelf())
	{
		return 1;
	}

	std::cout << "Collision alert application tests passed." << std::endl;
	return 0;
}
