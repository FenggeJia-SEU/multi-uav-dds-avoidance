#pragma once

#include <cstddef>
#include <cstdint>
#include <unordered_map>

#include "multi_uav/application/DetectionReportSource.hpp"
#include "multi_uav/application/ICollisionAlertSink.hpp"

namespace multi_uav
{
	namespace application
	{

		struct CollisionAlertApplicationConfig
		{
			// Active conflicts at or below this TCPA are CRITICAL.
			double critical_tcpa_s = 5.0;
		};

		enum class CollisionAlertStepStatus : std::uint8_t
		{
			Published,
			NoAlertUpdate,
			MissingSelfState,
			PublishFailed
		};

		struct CollisionAlertStepReport
		{
			CollisionAlertStepStatus status =
				CollisionAlertStepStatus::NoAlertUpdate;
			std::size_t candidate_count = 0;
			std::size_t published_count = 0;
			std::size_t failed_count = 0;
			std::size_t invalid_evaluation_count = 0;
			std::size_t stale_peer_count = 0;
			std::size_t future_peer_count = 0;
			std::size_t suppressed_clear_count = 0;
		};

		struct CollisionAlertStepOptions
		{
			// Conservative communication modes may publish new active alerts but
			// must not clear an alert that was already active.
			bool allow_clear_updates = true;
		};

		/**
		 * @brief Converts detection reports into stateful COLLISION_ALERT updates.
		 *
		 * Active conflicts are updated every cycle. A clear update is emitted only
		 * after a previously published active conflict becomes safely evaluable and
		 * non-conflicting. Missing, stale and future-dated peer states never clear an
		 * active alert.
		 */
		class CollisionAlertApplication
		{
		public:
			CollisionAlertApplication(
				const CollisionAlertApplicationConfig& config,
				IDetectionReportSource& detection_source,
				ICollisionAlertSink& alert_sink);

			CollisionAlertStepReport step();
			CollisionAlertStepReport step(
				const detection::ConflictDetectionReport& report);

			CollisionAlertStepReport step(
				const CollisionAlertStepOptions& options);

		private:
			CollisionAlertStepReport step(
				const detection::ConflictDetectionReport& report,
				const CollisionAlertStepOptions& options);

			struct AlertInstanceState
			{
				std::uint64_t next_sequence_number = 0;
				bool has_published = false;
				bool active = false;
			};

			CollisionAlertApplicationConfig config_;
			IDetectionReportSource& detection_source_;
			ICollisionAlertSink& alert_sink_;
			std::unordered_map<core::UavId, AlertInstanceState>
				alert_instances_;
		};

	} // namespace application
} // namespace multi_uav
