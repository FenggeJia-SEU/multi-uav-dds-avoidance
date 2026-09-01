#include "multi_uav/application/DetectionCollisionAlertPipeline.hpp"

#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/communication/ICommunicationHealthSource.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"

#include <stdexcept>
#include <vector>

namespace multi_uav
{
	namespace application
	{

		DetectionCollisionAlertPipeline::DetectionCollisionAlertPipeline(
			const DetectionCollisionAlertPipelineConfig& config,
			communication::ICommunication& communication,
			communication::ICommunicationHealthSource& health_source,
			UavStateIngestionService& ingestion_service,
			CollisionAlertApplication& collision_alert_application)
			: config_(config),
			  communication_(communication),
			  health_source_(health_source),
			  ingestion_service_(ingestion_service),
			  collision_alert_application_(collision_alert_application),
			  detection_source_(nullptr),
			  avoidance_application_(nullptr),
			  has_authoritative_status_(false),
			  uav_state_deadline_active_(false),
			  system_status_deadline_active_(false),
			  uav_state_liveliness_lost_(false),
			  system_status_liveliness_lost_(false),
			  uav_state_liveliness_recovery_pending_(false),
			  system_status_liveliness_recovery_pending_(false)
		{
			if (config_.authoritative_reporter_id == 0)
			{
				throw std::invalid_argument(
					"authoritative reporter id must be non-zero");
			}

			if (config_.fresh_until_ms == 0 ||
				config_.offline_after_ms < config_.fresh_until_ms)
			{
				throw std::invalid_argument(
					"invalid SYSTEM_STATUS freshness boundaries");
			}
		}

		DetectionCollisionAlertPipeline::DetectionCollisionAlertPipeline(
			const DetectionCollisionAlertPipelineConfig& config,
			communication::ICommunication& communication,
			communication::ICommunicationHealthSource& health_source,
			UavStateIngestionService& ingestion_service,
			IDetectionReportSource& detection_source,
			CollisionAlertApplication& collision_alert_application,
			AvoidanceApplication& avoidance_application)
			: config_(config),
			  communication_(communication),
			  health_source_(health_source),
			  ingestion_service_(ingestion_service),
			  collision_alert_application_(collision_alert_application),
			  detection_source_(&detection_source),
			  avoidance_application_(&avoidance_application),
			  has_authoritative_status_(false),
			  uav_state_deadline_active_(false),
			  system_status_deadline_active_(false),
			  uav_state_liveliness_lost_(false),
			  system_status_liveliness_lost_(false),
			  uav_state_liveliness_recovery_pending_(false),
			  system_status_liveliness_recovery_pending_(false)
		{
			if (config_.authoritative_reporter_id == 0)
			{
				throw std::invalid_argument(
					"authoritative reporter id must be non-zero");
			}
			if (config_.fresh_until_ms == 0 ||
				config_.offline_after_ms < config_.fresh_until_ms)
			{
				throw std::invalid_argument(
					"invalid SYSTEM_STATUS freshness boundaries");
			}
		}

		DetectionCollisionAlertPipelineReport
			DetectionCollisionAlertPipeline::step(
				const core::UavState& self_state,
				core::TimestampMs now_ms)
		{
			DetectionCollisionAlertPipelineReport report;

			std::vector<core::UavState> self_batch;
			self_batch.push_back(self_state);
			report.self_ingestion =
				ingestion_service_.ingestBatch(self_batch);
			report.remote_ingestion = ingestion_service_.step();

			const std::vector<core::SystemStatus> statuses =
				communication_.takeReceivedSystemStatuses();
			report.received_system_status_count = statuses.size();

			for (const core::SystemStatus& status : statuses)
			{
				const auto existing =
					latest_status_by_reporter_.find(status.reporter_id);
				if (existing != latest_status_by_reporter_.end() &&
					status.sequence_number <=
						existing->second.sequence_number)
				{
					continue;
				}

				latest_status_by_reporter_[status.reporter_id] = status;

				if (status.reporter_id ==
					config_.authoritative_reporter_id)
				{
					authoritative_status_ = status;
					has_authoritative_status_ = true;
					++report.accepted_authoritative_status_count;
				}
			}
			report.cached_system_status_reporter_count =
				latest_status_by_reporter_.size();

			report.has_authoritative_status =
				has_authoritative_status_;
			if (has_authoritative_status_)
			{
				report.authoritative_status =
					authoritative_status_;
			}

			report.communication_mode = classifyCommunication(
				now_ms,
				report.system_status_stale,
				report.system_status_expired);

			updateCommunicationHealthPolicy(report, now_ms);
			report.communication_mode = mergeCommunicationHealth(
				report.communication_mode,
				report);

			if (report.communication_mode ==
				DetectionCommunicationMode::Paused)
			{
				return report;
			}

			CollisionAlertStepOptions options;
			options.allow_clear_updates =
				report.communication_mode ==
					DetectionCommunicationMode::Healthy ||
				report.communication_mode ==
					DetectionCommunicationMode::Degraded;

			if (detection_source_ != nullptr &&
				avoidance_application_ != nullptr)
			{
				const detection::ConflictDetectionReport detection_report =
					detection_source_->detect();
				report.collision_alert =
					collision_alert_application_.step(
						detection_report, options);
				report.avoidance_executed = true;
				report.avoidance_succeeded =
					avoidance_application_->step(detection_report);
			}
			else
			{
				report.collision_alert =
					collision_alert_application_.step(options);
			}
			report.detection_executed = true;
			return report;
		}

		void DetectionCollisionAlertPipeline::
			updateCommunicationHealthPolicy(
				DetectionCollisionAlertPipelineReport& report,
				core::TimestampMs now_ms)
		{
			report.communication_health_snapshot =
				health_source_.takeCommunicationHealth();
			report.communication_health_observed_at_ms = now_ms;

			const bool accepted_remote_state =
				report.remote_ingestion.inserted_count != 0 ||
				report.remote_ingestion.updated_count != 0;
			const bool accepted_authoritative_status =
				report.accepted_authoritative_status_count != 0;

			// A recovery sample only clears an anomaly that was already pending
			// before this cycle. Events observed below therefore win over samples
			// delivered in the same tick, independent of DDS callback order.
			if (uav_state_deadline_active_ && accepted_remote_state)
			{
				uav_state_deadline_active_ = false;
			}
			if (system_status_deadline_active_ &&
				accepted_authoritative_status)
			{
				system_status_deadline_active_ = false;
			}

			if (uav_state_liveliness_lost_ &&
				uav_state_liveliness_recovery_pending_ &&
				accepted_remote_state)
			{
				uav_state_liveliness_lost_ = false;
				uav_state_liveliness_recovery_pending_ = false;
			}
			if (system_status_liveliness_lost_ &&
				system_status_liveliness_recovery_pending_ &&
				accepted_authoritative_status)
			{
				system_status_liveliness_lost_ = false;
				system_status_liveliness_recovery_pending_ = false;
			}

			for (const communication::DeadlineStatus& status :
				report.communication_health_snapshot.deadline_status)
			{
				if (status.missed_count == 0)
				{
					continue;
				}

				if (status.topic ==
					communication::CommunicationTopic::UAV_STATE)
				{
					report.uav_state_deadline_miss_observed = true;
					uav_state_deadline_active_ = true;
				}
				else if (status.topic ==
					communication::CommunicationTopic::SYSTEM_STATUS)
				{
					report.system_status_deadline_miss_observed = true;
					system_status_deadline_active_ = true;
				}
			}

			for (const communication::LivelinessStatus& status :
				report.communication_health_snapshot.liveliness_status)
			{
				if (status.topic ==
					communication::CommunicationTopic::UAV_STATE)
				{
					if (!status.alive)
					{
						uav_state_liveliness_lost_ = true;
						uav_state_liveliness_recovery_pending_ = false;
					}
					else if (uav_state_liveliness_lost_)
					{
						uav_state_liveliness_recovery_pending_ = true;
					}
				}
				else if (status.topic ==
					communication::CommunicationTopic::SYSTEM_STATUS)
				{
					if (!status.alive)
					{
						system_status_liveliness_lost_ = true;
						system_status_liveliness_recovery_pending_ = false;
					}
					else if (system_status_liveliness_lost_)
					{
						system_status_liveliness_recovery_pending_ = true;
					}
				}
			}

			report.uav_state_deadline_active =
				uav_state_deadline_active_;
			report.system_status_deadline_active =
				system_status_deadline_active_;
			report.uav_state_liveliness_lost =
				uav_state_liveliness_lost_;
			report.system_status_liveliness_lost =
				system_status_liveliness_lost_;
		}

		DetectionCommunicationMode
			DetectionCollisionAlertPipeline::mergeCommunicationHealth(
				DetectionCommunicationMode system_status_mode,
				const DetectionCollisionAlertPipelineReport& report) const
		{
			// A stopped experiment is a scheduling decision, not a health rank.
			if (system_status_mode == DetectionCommunicationMode::Paused)
			{
				return DetectionCommunicationMode::Paused;
			}

			if (system_status_mode ==
					DetectionCommunicationMode::Untrusted ||
				report.system_status_deadline_active ||
				report.system_status_liveliness_lost)
			{
				return DetectionCommunicationMode::Untrusted;
			}

			if (system_status_mode == DetectionCommunicationMode::Critical ||
				report.uav_state_liveliness_lost)
			{
				return DetectionCommunicationMode::Critical;
			}

			if (system_status_mode == DetectionCommunicationMode::Degraded ||
				report.uav_state_deadline_active)
			{
				return DetectionCommunicationMode::Degraded;
			}

			return DetectionCommunicationMode::Healthy;
		}

		DetectionCommunicationMode
			DetectionCollisionAlertPipeline::classifyCommunication(
				core::TimestampMs now_ms,
				bool& status_stale,
				bool& status_expired) const
		{
			status_stale = false;
			status_expired = false;

			if (!has_authoritative_status_ ||
				authoritative_status_.timestamp_ms > now_ms)
			{
				return DetectionCommunicationMode::Untrusted;
			}

			const core::TimestampMs status_age_ms =
				now_ms - authoritative_status_.timestamp_ms;

			if (status_age_ms > config_.offline_after_ms)
			{
				status_expired = true;
				return DetectionCommunicationMode::Untrusted;
			}

			status_stale =
				status_age_ms > config_.fresh_until_ms;

			if (!authoritative_status_.experiment_running)
			{
				return DetectionCommunicationMode::Paused;
			}

			if (!authoritative_status_.communication_healthy)
			{
				return DetectionCommunicationMode::Untrusted;
			}

			switch (authoritative_status_.health_level)
			{
			case core::SystemHealthLevel::UNKNOWN:
				return DetectionCommunicationMode::Untrusted;

			case core::SystemHealthLevel::CRITICAL:
				return DetectionCommunicationMode::Critical;

			case core::SystemHealthLevel::DEGRADED:
				return DetectionCommunicationMode::Degraded;

			case core::SystemHealthLevel::HEALTHY:
				break;

			default:
				return DetectionCommunicationMode::Untrusted;
			}

			if (status_stale)
			{
				return DetectionCommunicationMode::Degraded;
			}

			return DetectionCommunicationMode::Healthy;
		}

	} // namespace application
} // namespace multi_uav
