#pragma once

#include <cstddef>
#include <vector>

#include "multi_uav/application/UavStateIngestionService.hpp"
#include "multi_uav/application/CommunicationMissionCommandSource.hpp"
#include "multi_uav/application/MissionCommandApplication.hpp"
#include "multi_uav/application/RealUavTaskGuidance.hpp"
#include "multi_uav/avoidance/AvoidanceService.hpp"
#include "multi_uav/avoidance/DelayAwareOrcaPlanner.hpp"
#include "multi_uav/avoidance/PredictionAssistedAvoidancePlanner.hpp"
#include "multi_uav/communication/CommunicationHealth.hpp"
#include "multi_uav/detection/ConflictDetectionService.hpp"
#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"
#include "multi_uav/perception/PerceptionObstacleAvoidance.hpp"
#include "multi_uav/perception/PerceptionObstacleFusion.hpp"
#include "multi_uav/safety/RealUavSafetyProfile.hpp"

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
		 * @brief Runtime configuration for the Windows real-UAV node.
		 *
		 * Distance values come from the reviewed PR7 safety profile. Runtime
		 * timing and speed controls remain local to the PR8 composition.
		 */
		struct RealUavAvoidanceNodeConfig
		{
			core::UavId target_uav_id = 0;
			core::TimestampMs max_state_age_ms = 300;
			safety::RealUavSafetyProfile safety_profile =
				safety::makeInitialFlightSafetyProfile();
			double cpa_lookahead_time_s = 30.0;
			double maximum_planning_distance_m = 12.0;
			double max_horizontal_speed_mps = 8.0;
			bool enable_perception_avoidance = true;
			// Disabled until explicitly selected for a reviewed real-aircraft run.
			// The existing Delay-aware ORCA remains the default and safety floor.
			bool enable_trajectory_prediction = false;
			perception::NadirCameraProjectionConfig camera_projection;
			double perception_clearance_m = 1.0;
			double perception_prediction_horizon_s = 2.0;
			std::uint64_t fire_mission_id = 1;
			core::TimestampMs fire_command_lifetime_ms = 5000;
			// Legacy compositions remain immediately active. The deployment
			// profile opts in so START/PAUSE/RESUME/ABORT gates every command.
			bool require_mission_start = false;
			RealUavTaskGuidanceConfig task_guidance;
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
			MissionCommandStepStatus mission_command_status =
				MissionCommandStepStatus::NoCommand;
			MissionExecutionState mission_state = MissionExecutionState::Running;
			std::uint64_t mission_id = 0;
			bool formation_command_received = false;
			bool formation_command_accepted = false;
			RealUavTaskGuidanceResult guidance;
			bool trajectory_prediction_ready = false;
			bool trajectory_prediction_intervention = false;
			std::size_t trajectory_predicted_conflicts = 0;
			core::TimestampMs trajectory_prediction_lead_ms = 0;
			std::vector<perception::PerceptionFusionUpdate> perception_updates;
			std::size_t perception_obstacle_count = 0;
			std::size_t recognized_landmark_count = 0;
			bool fire_alarm_active = false;
			bool fire_abort_published = false;
			core::UavId fire_source_id = 0;
			std::uint32_t fire_detection_index = 0;
			perception::PerceptionObstacleAvoidanceResult perception_avoidance;
			core::AvoidanceCommand command;
			double largest_effective_planning_distance_m = 0.0;
		};

		/**
		 * @brief One Windows UAV_STATE + OBJECT_DETECTION -> safe DDS cycle.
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
			static perception::PerceptionObstacleAvoidanceConfig
				makePerceptionAvoidanceConfig(
					const RealUavAvoidanceNodeConfig& config);
			static avoidance::PredictionAssistedAvoidanceConfig
				makePredictionAssistanceConfig(
					const RealUavAvoidanceNodeConfig& config);

			RealUavAvoidanceNodeConfig config_;
			communication::ICommunication& communication_;
			communication::ICommunicationHealthSource& health_source_;
			detection::UavStateCache state_cache_;
			monitoring::SystemStatusDataCollector monitoring_collector_;
			UavStateIngestionService ingestion_service_;
			CommunicationMissionCommandSource mission_source_;
			MissionCommandApplication mission_application_;
			RealUavTaskGuidance task_guidance_;
			detection::ConflictDetectionService detection_service_;
			avoidance::DelayAwareOrcaPlanner planner_;
			avoidance::PredictionAssistedAvoidancePlanner
				prediction_planner_;
			avoidance::AvoidanceService avoidance_service_;
			perception::PerceptionObstacleFusion perception_fusion_;
			perception::PerceptionObstacleAvoidance perception_avoidance_;
			bool state_deadline_degraded_;
			bool state_liveliness_lost_;
			bool state_liveliness_recovery_pending_;
			bool fire_alarm_latched_;
			bool fire_abort_published_;
			core::UavId fire_source_id_;
			std::uint32_t fire_detection_index_;
			std::uint64_t mission_sequence_;
		};

	} // namespace application
} // namespace multi_uav
