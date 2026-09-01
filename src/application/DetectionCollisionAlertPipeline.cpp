#include "multi_uav/application/DetectionCollisionAlertPipeline.hpp"

#include "multi_uav/communication/ICommunication.hpp"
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
			UavStateIngestionService& ingestion_service,
			CollisionAlertApplication& collision_alert_application)
			: config_(config),
			  communication_(communication),
			  ingestion_service_(ingestion_service),
			  collision_alert_application_(collision_alert_application),
			  detection_source_(nullptr),
			  avoidance_application_(nullptr),
			  has_authoritative_status_(false)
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
			UavStateIngestionService& ingestion_service,
			IDetectionReportSource& detection_source,
			CollisionAlertApplication& collision_alert_application,
			AvoidanceApplication& avoidance_application)
			: config_(config),
			  communication_(communication),
			  ingestion_service_(ingestion_service),
			  collision_alert_application_(collision_alert_application),
			  detection_source_(&detection_source),
			  avoidance_application_(&avoidance_application),
			  has_authoritative_status_(false)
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
