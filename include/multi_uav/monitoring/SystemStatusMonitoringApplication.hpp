#pragma once

#include <cstdint>

#include "multi_uav/monitoring/ISystemStatusDataSource.hpp"
#include "multi_uav/monitoring/ISystemStatusSink.hpp"

namespace multi_uav
{
	namespace monitoring
	{

		struct SystemStatusMonitoringConfig
		{
			std::uint32_t reporter_id = 0;
			core::TimestampMs publish_period_ms = 1000;
			core::TimestampMs stale_after_ms = 300;
			double compute_time_budget_ms = 100.0;
			std::uint32_t critical_stale_uav_count = 2;
		};

		enum class SystemStatusMonitoringStepResult : std::uint8_t
		{
			NotDue = 0,
			Published = 1,
			PublishFailed = 2
		};

		/**
		 * @brief Aggregates health metrics and publishes SYSTEM_STATUS at 1 Hz.
		 *
		 * The source and sink are non-owning and must outlive this object. The
		 * first step publishes immediately. Later steps publish once per configured
		 * period. A clock rollback starts a new period immediately.
		 */
		class SystemStatusMonitoringApplication
		{
		public:
			SystemStatusMonitoringApplication(
				const SystemStatusMonitoringConfig& config,
				ISystemStatusDataSource& source,
				ISystemStatusSink& sink);

			SystemStatusMonitoringStepResult step(
				core::TimestampMs now_ms);

		private:
			core::SystemStatus buildStatus(
				const SystemStatusMonitoringInput& input,
				core::TimestampMs now_ms,
				std::uint64_t sequence_number) const;

			SystemStatusMonitoringConfig config_;
			ISystemStatusDataSource& source_;
			ISystemStatusSink& sink_;
			bool has_publish_attempt_;
			core::TimestampMs last_publish_attempt_ms_;
			std::uint64_t next_sequence_number_;
		};

	} // namespace monitoring
} // namespace multi_uav
