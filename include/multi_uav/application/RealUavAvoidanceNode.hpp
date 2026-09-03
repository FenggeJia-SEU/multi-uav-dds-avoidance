#pragma once

#include "multi_uav/application/UavStateIngestionService.hpp"
#include "multi_uav/avoidance/AvoidanceService.hpp"
#include "multi_uav/avoidance/DelayAwareOrcaPlanner.hpp"
#include "multi_uav/communication/CommunicationHealth.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"
#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"

namespace multi_uav
{
	namespace communication
	{
		class ICommunication;
		class ICommunicationHealthSource;
	}

	namespace application
	{
		/**
		 * @brief PR8-only safety configuration for the Windows real-UAV node.
		 *
		 * These defaults deliberately do not change the experiment defaults in
		 * CpaConflictConfig or DelayAwareOrcaConfig. The real-UAV composition
		 * creates explicit algorithm configurations from these values instead.
		 */
		struct RealUavAvoidanceNodeConfig
		{
			core::UavId target_uav_id = 0;
			core::TimestampMs max_state_age_ms = 300;
			double cpa_lookahead_time_s = 30.0;
			double horizontal_warning_distance_m = 1.5;
			double vertical_warning_distance_m = 10.0;
			double minimum_planning_distance_m = 1.0;
			double maximum_planning_distance_m = 12.0;
			double max_horizontal_speed_mps = 8.0;
		};

		struct RealUavAvoidanceStepReport
		{
			UavStateIngestionReport ingestion;
			detection::ConflictDetectionReport detection;
			communication::CommunicationHealthSnapshot communication_health;
			bool state_deadline_degraded = false;
			bool state_liveliness_lost = false;
			bool planning_succeeded = false;
			bool conservative_stop_published = false;
			bool command_published = false;
			core::AvoidanceCommand command;
			double largest_effective_planning_distance_m = 0.0;
		};

		/**
		 * @brief One Windows UAV_STATE -> CPA -> Delay-aware ORCA -> DDS cycle.
		 *
		 * The communication object is started and stopped by the executable. This
		 * class owns no socket and has no ROS 2 or flight-controller output.
		 */
		class RealUavAvoidanceNode final
		{
		public:
			RealUavAvoidanceNode(
				const RealUavAvoidanceNodeConfig& config,
				communication::ICommunication& communication,
				communication::ICommunicationHealthSource& health_source);

			RealUavAvoidanceStepReport step(core::TimestampMs now_ms);

			const RealUavAvoidanceNodeConfig& config() const;
			const avoidance::DelayAwareOrcaConfig& plannerConfig() const;

			double effectivePlanningDistance(
				double relative_speed_mps,
				const avoidance::CommunicationQuality& quality) const;

			static double requiredHorizontalWarningDistanceM();
			static double requiredMinimumPlanningDistanceM();

		private:
			static RealUavAvoidanceNodeConfig validateConfig(
				const RealUavAvoidanceNodeConfig& config);
			static detection::UavStateCacheConfig makeCacheConfig(
				const RealUavAvoidanceNodeConfig& config);
			static detection::CpaConflictConfig makeDetectionConfig(
				const RealUavAvoidanceNodeConfig& config);
			static avoidance::DelayAwareOrcaConfig makePlannerConfig(
				const RealUavAvoidanceNodeConfig& config);

			RealUavAvoidanceNodeConfig config_;
			communication::ICommunication& communication_;
			communication::ICommunicationHealthSource& health_source_;
			detection::UavStateCache state_cache_;
			monitoring::SystemStatusDataCollector monitoring_collector_;
			UavStateIngestionService ingestion_service_;
			detection::ConflictDetectionService detection_service_;
			avoidance::DelayAwareOrcaPlanner planner_;
			avoidance::AvoidanceService avoidance_service_;
			bool state_deadline_degraded_;
			bool state_liveliness_lost_;
			bool state_liveliness_recovery_pending_;
		};

	} // namespace application
} // namespace multi_uav
