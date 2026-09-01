#include "multi_uav/application/CollisionAlertApplication.hpp"

#include "multi_uav/detection/ConflictDetectionService.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace multi_uav
{
	namespace application
	{
		namespace
		{
			bool isValidEvaluation(
				const detection::ConflictDetectionReport& report,
				const detection::PeerConflictEvaluation& evaluation)
			{
				const core::ConflictResult& result =
					evaluation.conflict_result;
				const core::UavId self_id =
					report.aligned_self_state.uav_id;
				const core::UavId peer_id =
					evaluation.aligned_peer_state.uav_id;

				return self_id != 0 &&
					peer_id != 0 &&
					self_id != peer_id &&
					result.self_id == self_id &&
					result.peer_id == peer_id &&
					std::isfinite(result.tcpa_s) &&
					std::isfinite(result.dcpa_3d_m) &&
					std::isfinite(result.horizontal_separation_m) &&
					std::isfinite(result.vertical_separation_m);
			}

			core::CollisionAlert makeAlert(
				const CollisionAlertApplicationConfig& config,
				const detection::ConflictDetectionReport& report,
				const detection::PeerConflictEvaluation& evaluation,
				std::uint64_t sequence_number)
			{
				const core::ConflictResult& result =
					evaluation.conflict_result;

				core::CollisionAlert alert;
				alert.self_id = result.self_id;
				alert.peer_id = result.peer_id;
				alert.sequence_number = sequence_number;
				alert.alert_timestamp_ms =
					report.evaluation_timestamp_ms;
				alert.self_state_timestamp_ms =
					report.self_source_timestamp_ms;
				alert.peer_state_timestamp_ms =
					evaluation.peer_source_timestamp_ms;
				alert.active = result.conflict;
				alert.risk_level = !alert.active
					? core::CollisionRiskLevel::NONE
					: (result.tcpa_s <= config.critical_tcpa_s
						? core::CollisionRiskLevel::CRITICAL
						: core::CollisionRiskLevel::WARNING);
				alert.tcpa_s = result.tcpa_s;
				alert.dcpa_3d_m = result.dcpa_3d_m;
				alert.horizontal_separation_m =
					result.horizontal_separation_m;
				alert.vertical_separation_m =
					result.vertical_separation_m;
				return alert;
			}
		}

		CollisionAlertApplication::CollisionAlertApplication(
			const CollisionAlertApplicationConfig& config,
			IDetectionReportSource& detection_source,
			ICollisionAlertSink& alert_sink)
			: config_(config),
			  detection_source_(detection_source),
			  alert_sink_(alert_sink)
		{
			if (!std::isfinite(config_.critical_tcpa_s) ||
				config_.critical_tcpa_s < 0.0)
			{
				throw std::invalid_argument(
					"critical_tcpa_s must be finite and non-negative");
			}
		}

		CollisionAlertStepReport CollisionAlertApplication::step()
		{
			const detection::ConflictDetectionReport report =
				detection_source_.detect();
			return step(report);
		}

		CollisionAlertStepReport CollisionAlertApplication::step(
			const CollisionAlertStepOptions& options)
		{
			const detection::ConflictDetectionReport report =
				detection_source_.detect();
			return step(report, options);
		}

		CollisionAlertStepReport CollisionAlertApplication::step(
			const detection::ConflictDetectionReport& report)
		{
			return step(report, CollisionAlertStepOptions());
		}

		CollisionAlertStepReport CollisionAlertApplication::step(
			const detection::ConflictDetectionReport& report,
			const CollisionAlertStepOptions& options)
		{
			CollisionAlertStepReport step_report;

			step_report.stale_peer_count = report.stale_peer_ids.size();
			step_report.future_peer_count = report.future_peer_ids.size();

			if (!report.has_aligned_self_state)
			{
				step_report.status =
					CollisionAlertStepStatus::MissingSelfState;
				return step_report;
			}

			for (const detection::PeerConflictEvaluation& evaluation :
				report.peer_evaluations)
			{
				if (!isValidEvaluation(report, evaluation))
				{
					++step_report.invalid_evaluation_count;
					continue;
				}

				const core::UavId peer_id =
					evaluation.aligned_peer_state.uav_id;
				AlertInstanceState& instance =
					alert_instances_[peer_id];
				const bool conflict =
					evaluation.conflict_result.conflict;

				if (!conflict &&
					instance.has_published &&
					instance.active &&
					!options.allow_clear_updates)
				{
					++step_report.suppressed_clear_count;
					continue;
				}

				// Safe observations only need publication when clearing an alert.
				if (!conflict &&
					(!instance.has_published || !instance.active))
				{
					continue;
				}

				++step_report.candidate_count;
				const core::CollisionAlert alert = makeAlert(
					config_,
					report,
					evaluation,
					instance.next_sequence_number);

				if (!alert_sink_.publish(alert))
				{
					++step_report.failed_count;
					continue;
				}

				++step_report.published_count;
				instance.has_published = true;
				instance.active = alert.active;

				if (instance.next_sequence_number <
					std::numeric_limits<std::uint64_t>::max())
				{
					++instance.next_sequence_number;
				}
			}

			if (step_report.failed_count != 0)
			{
				step_report.status =
					CollisionAlertStepStatus::PublishFailed;
			}
			else if (step_report.published_count != 0)
			{
				step_report.status =
					CollisionAlertStepStatus::Published;
			}

			return step_report;
		}

	} // namespace application
} // namespace multi_uav
