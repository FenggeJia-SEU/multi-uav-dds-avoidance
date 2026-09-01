#pragma once

#include <cstddef>
#include <cstdint>
#include <map>

#include "multi_uav/application/CollisionAlertApplication.hpp"
#include "multi_uav/application/AvoidanceApplication.hpp"
#include "multi_uav/application/UavStateIngestionService.hpp"
#include "multi_uav/communication/CommunicationHealth.hpp"
#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace communication
	{
		class ICommunication;
		class ICommunicationHealthSource;
	}

	namespace application
	{

		enum class DetectionCommunicationMode : std::uint8_t
		{
			Healthy = 0,
			Degraded = 1,
			Critical = 2,
			Untrusted = 3,
			Paused = 4
		};

		struct DetectionCollisionAlertPipelineConfig
		{
			// Only this monitor node is allowed to influence detection policy.
			std::uint32_t authoritative_reporter_id = 0;

			// The 3000 ms boundary matches the SYSTEM_STATUS DDS Deadline.
			core::TimestampMs fresh_until_ms = 3000;

			// The 5000 ms boundary matches Lifespan and Liveliness Lease.
			core::TimestampMs offline_after_ms = 5000;
		};

		struct DetectionCollisionAlertPipelineReport
		{
			UavStateIngestionReport self_ingestion;
			UavStateIngestionReport remote_ingestion;

			std::size_t received_system_status_count = 0;
			std::size_t accepted_authoritative_status_count = 0;
			std::size_t cached_system_status_reporter_count = 0;

			bool has_authoritative_status = false;
			core::SystemStatus authoritative_status;

			bool system_status_stale = false;
			bool system_status_expired = false;

			// Raw transport-neutral health data consumed exactly once this cycle.
			communication::CommunicationHealthSnapshot
				communication_health_snapshot;
			core::TimestampMs communication_health_observed_at_ms = 0;

			// Deadline events are latched until a later accepted sample for the
			// same Topic proves recovery. Liveliness recovery additionally needs
			// an alive transition followed by a later accepted sample.
			bool uav_state_deadline_miss_observed = false;
			bool system_status_deadline_miss_observed = false;
			bool uav_state_deadline_active = false;
			bool system_status_deadline_active = false;
			bool uav_state_liveliness_lost = false;
			bool system_status_liveliness_lost = false;

			DetectionCommunicationMode communication_mode =
				DetectionCommunicationMode::Untrusted;

			bool detection_executed = false;
			CollisionAlertStepReport collision_alert;
			bool avoidance_executed = false;
			bool avoidance_succeeded = false;
		};

		/**
		 * @brief Runs one transport-neutral detection and alert cycle.
		 *
		 * The caller supplies the local platform state because UAV_STATE does not
		 * loop back to its publishing node. Remote states and SYSTEM_STATUS are
		 * consumed exactly once from ICommunication. Critical or untrusted
		 * communication permits new active alerts but suppresses clear updates.
		 */
		class DetectionCollisionAlertPipeline
		{
		public:
			DetectionCollisionAlertPipeline(
				const DetectionCollisionAlertPipelineConfig& config,
				communication::ICommunication& communication,
				communication::ICommunicationHealthSource& health_source,
				UavStateIngestionService& ingestion_service,
				CollisionAlertApplication& collision_alert_application);

			/**
			 * @brief Production composition path sharing one immutable report.
			 *
			 * The supplied detection source is the source used for this cycle;
			 * both applications receive that same const report instance.
			 */
			DetectionCollisionAlertPipeline(
				const DetectionCollisionAlertPipelineConfig& config,
				communication::ICommunication& communication,
				communication::ICommunicationHealthSource& health_source,
				UavStateIngestionService& ingestion_service,
				IDetectionReportSource& detection_source,
				CollisionAlertApplication& collision_alert_application,
				AvoidanceApplication& avoidance_application);

			DetectionCollisionAlertPipelineReport step(
				const core::UavState& self_state,
				core::TimestampMs now_ms);

		private:
			DetectionCommunicationMode classifyCommunication(
				core::TimestampMs now_ms,
				bool& status_stale,
				bool& status_expired) const;

			void updateCommunicationHealthPolicy(
				DetectionCollisionAlertPipelineReport& report,
				core::TimestampMs now_ms);

			DetectionCommunicationMode mergeCommunicationHealth(
				DetectionCommunicationMode system_status_mode,
				const DetectionCollisionAlertPipelineReport& report) const;

			DetectionCollisionAlertPipelineConfig config_;
			communication::ICommunication& communication_;
			communication::ICommunicationHealthSource& health_source_;
			UavStateIngestionService& ingestion_service_;
			CollisionAlertApplication& collision_alert_application_;
			IDetectionReportSource* detection_source_;
			AvoidanceApplication* avoidance_application_;
			std::map<std::uint32_t, core::SystemStatus>
				latest_status_by_reporter_;
			bool has_authoritative_status_;
			core::SystemStatus authoritative_status_;
			bool uav_state_deadline_active_;
			bool system_status_deadline_active_;
			bool uav_state_liveliness_lost_;
			bool system_status_liveliness_lost_;
			bool uav_state_liveliness_recovery_pending_;
			bool system_status_liveliness_recovery_pending_;
		};

	} // namespace application
} // namespace multi_uav
