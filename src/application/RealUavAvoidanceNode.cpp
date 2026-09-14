#include "multi_uav/application/RealUavAvoidanceNode.hpp"

#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/communication/ICommunicationHealthSource.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace multi_uav
{
	namespace application
	{
		namespace
		{
			bool finitePositive(double value)
			{
				return std::isfinite(value) && value > 0.0;
			}

			double horizontalRelativeSpeed(
				const core::UavState& self,
				const core::UavState& peer)
			{
				const double east = self.velocity.east_mps -
					peer.velocity.east_mps;
				const double north = self.velocity.north_mps -
					peer.velocity.north_mps;
				return std::sqrt(east * east + north * north);
			}
		}

		RealUavAvoidanceNodeConfig RealUavAvoidanceNode::validateConfig(
			const RealUavAvoidanceNodeConfig& config)
		{
			RealUavAvoidanceNodeConfig result = config;
			if (result.target_uav_id == 0)
			{
				throw std::invalid_argument(
					"target UAV ID must be non-zero");
			}
			if (result.max_state_age_ms == 0)
			{
				throw std::invalid_argument(
					"maximum state age must be positive");
			}
			if (result.fire_mission_id == 0 ||
				result.fire_command_lifetime_ms == 0 ||
				result.fire_command_lifetime_ms > core::kMaxObjectDetectionLifetimeMs)
			{
				throw std::invalid_argument(
					"fire mission ID and command lifetime must be valid");
			}
			if (!safety::isValidRealUavSafetyProfile(result.safety_profile))
			{
				throw std::invalid_argument(
					"invalid real-UAV safety profile");
			}
			if (!finitePositive(result.cpa_lookahead_time_s) ||
				!finitePositive(result.maximum_planning_distance_m) ||
				!finitePositive(result.max_horizontal_speed_mps) ||
				!finitePositive(result.perception_clearance_m) ||
				!finitePositive(result.perception_prediction_horizon_s))
			{
				throw std::invalid_argument(
					"real-UAV distances, time and speed must be finite and positive");
			}
			if (result.maximum_planning_distance_m <
				result.safety_profile.minimum_center_separation_m)
			{
				throw std::invalid_argument(
					"maximum planning distance must not be below the minimum");
			}
			if (result.perception_clearance_m <
				result.safety_profile.minimum_center_separation_m)
			{
				throw std::invalid_argument(
					"real-UAV perception clearance must respect the safety floor");
			}
			if (result.task_guidance.target_uav_id == 0)
			{
				result.task_guidance.target_uav_id = result.target_uav_id;
			}
			if (result.task_guidance.target_uav_id != result.target_uav_id)
			{
				throw std::invalid_argument(
					"task guidance target must match the real UAV target");
			}
			result.task_guidance.max_state_age_ms = result.max_state_age_ms;
			if (result.task_guidance.mode !=
					RealUavGuidanceMode::PassThrough &&
				result.task_guidance.max_speed_mps >
					result.max_horizontal_speed_mps)
			{
				throw std::invalid_argument(
					"task guidance speed must not exceed the planner speed limit");
			}
			// Construct once here so invalid task settings fail before DDS start.
			RealUavTaskGuidance checked_guidance(result.task_guidance);
			(void)checked_guidance;
			return result;
		}

		detection::UavStateCacheConfig RealUavAvoidanceNode::makeCacheConfig(
			const RealUavAvoidanceNodeConfig& config)
		{
			detection::UavStateCacheConfig result;
			result.max_state_age_ms = config.max_state_age_ms;
			return result;
		}

		detection::CpaConflictConfig RealUavAvoidanceNode::makeDetectionConfig(
			const RealUavAvoidanceNodeConfig& config)
		{
			detection::CpaConflictConfig result =
				safety::makeRealUavDetectionConfig(config.safety_profile);
			result.lookahead_time_s = config.cpa_lookahead_time_s;
			return result;
		}

		avoidance::DelayAwareOrcaConfig RealUavAvoidanceNode::makePlannerConfig(
			const RealUavAvoidanceNodeConfig& config)
		{
			avoidance::DelayAwareOrcaConfig result =
				safety::makeRealUavDelayAwareOrcaConfig(
					config.safety_profile);
			result.maximum_effective_radius_m =
				config.maximum_planning_distance_m;
			result.max_speed_mps = config.max_horizontal_speed_mps;
			return result;
		}

		perception::PerceptionObstacleAvoidanceConfig
		RealUavAvoidanceNode::makePerceptionAvoidanceConfig(
			const RealUavAvoidanceNodeConfig& config)
		{
			perception::PerceptionObstacleAvoidanceConfig result;
			result.clearance_m = config.perception_clearance_m;
			result.prediction_horizon_s =
				config.perception_prediction_horizon_s;
			return result;
		}

		avoidance::PredictionAssistedAvoidanceConfig
		RealUavAvoidanceNode::makePredictionAssistanceConfig(
			const RealUavAvoidanceNodeConfig& config)
		{
			avoidance::PredictionAssistedAvoidanceConfig result;
			result.world_model.stale_after_ms = config.max_state_age_ms;
			result.trigger_horizontal_separation_m = std::max(
				config.safety_profile.horizontal_alert_threshold_m,
				config.safety_profile.minimum_center_separation_m + 0.5);
			result.trigger_vertical_separation_m =
				config.safety_profile.vertical_alert_threshold_m;
			// Assistance changes only the preferred horizontal direction. The
			// wrapped Delay-aware ORCA still applies the reviewed real-flight
			// distance floor, communication inflation and speed limit.
			result.lateral_bias_mps = std::min(
				1.0, config.max_horizontal_speed_mps * 0.25);
			return result;
		}

		RealUavAvoidanceNode::RealUavAvoidanceNode(
			const RealUavAvoidanceNodeConfig& config,
			communication::ICommunication& communication,
			communication::ICommunicationHealthSource& health_source)
			: config_(validateConfig(config)),
			  communication_(communication),
			  health_source_(health_source),
			  state_cache_(makeCacheConfig(config_)),
			  ingestion_service_(
				  communication_, state_cache_, monitoring_collector_),
			  mission_source_(communication_),
			  mission_application_(mission_source_),
			  task_guidance_(config_.task_guidance),
			  detection_service_(makeDetectionConfig(config_)),
			  planner_(makePlannerConfig(config_)),
			  prediction_planner_(
				  planner_, makePredictionAssistanceConfig(config_)),
			  avoidance_service_(config_.enable_trajectory_prediction
				  ? static_cast<avoidance::IAvoidancePlanner&>(prediction_planner_)
				  : static_cast<avoidance::IAvoidancePlanner&>(planner_)),
			  perception_fusion_(config_.camera_projection),
			  perception_avoidance_(makePerceptionAvoidanceConfig(config_)),
			  state_deadline_degraded_(false),
			  state_liveliness_lost_(false),
			  state_liveliness_recovery_pending_(false)
			  , fire_alarm_latched_(false)
			  , fire_abort_published_(false)
			  , fire_source_id_(0)
			  , fire_detection_index_(0)
			  , mission_sequence_(0)
		{
		}

		RealUavAvoidanceStepReport RealUavAvoidanceNode::step(
			core::TimestampMs now_ms)
		{
			RealUavAvoidanceStepReport result;
			result.ingestion = ingestion_service_.step();

			const bool accepted_state =
				result.ingestion.inserted_count != 0 ||
				result.ingestion.updated_count != 0;

			// A state received after an earlier Deadline event clears that event.
			// New events below still win when callback and sample share a cycle.
			if (state_deadline_degraded_ && accepted_state)
			{
				state_deadline_degraded_ = false;
			}
			if (state_liveliness_lost_ &&
				state_liveliness_recovery_pending_ && accepted_state)
			{
				state_liveliness_lost_ = false;
				state_liveliness_recovery_pending_ = false;
			}

			result.communication_health =
				health_source_.takeCommunicationHealth();
			for (const communication::DeadlineStatus& status :
				result.communication_health.deadline_status)
			{
				if (status.topic == communication::CommunicationTopic::UAV_STATE &&
					status.missed_count != 0)
				{
					state_deadline_degraded_ = true;
				}
			}
			for (const communication::LivelinessStatus& status :
				result.communication_health.liveliness_status)
			{
				if (status.topic != communication::CommunicationTopic::UAV_STATE)
				{
					continue;
				}
				if (!status.alive)
				{
					state_liveliness_lost_ = true;
					state_liveliness_recovery_pending_ = false;
				}
				else if (state_liveliness_lost_ && status.change_count != 0)
				{
					state_liveliness_recovery_pending_ = true;
				}
			}

			result.state_deadline_degraded = state_deadline_degraded_;
			result.state_liveliness_lost = state_liveliness_lost_;
			result.detection = detection_service_.detectAll(
				state_cache_, config_.target_uav_id, now_ms);

			if (config_.require_mission_start)
			{
				result.mission_command_status = mission_application_.step(now_ms);
				result.mission_state = mission_application_.state();
				result.mission_id = mission_application_.missionId();
			}
			else
			{
				core::MissionCommand received_mission;
				if (communication_.takeLatestMissionCommand(
						now_ms, received_mission) &&
					received_mission.command_type == core::MissionCommandType::ABORT)
				{
					fire_alarm_latched_ = true;
				}
			}

			const std::vector<core::ObjectDetection> received_detections =
				communication_.takeObjectDetections();
			for (const core::ObjectDetection& detection : received_detections)
			{
				if (!core::freshObjectDetection(detection, now_ms) ||
					core::isEmptyObjectDetectionFrame(detection))
					continue;
				if (core::isInspectionObjectDetectionClass(detection.class_id))
					++result.recognized_landmark_count;
				else if (core::isFireObjectDetectionClass(detection.class_id) &&
					detection.source_id == config_.target_uav_id)
				{
					fire_alarm_latched_ = true;
					fire_source_id_ = detection.source_id;
					fire_detection_index_ = detection.detection_index;
				}
			}
			if (fire_alarm_latched_ && fire_source_id_ != 0 &&
				!fire_abort_published_)
			{
				core::MissionCommand abort;
				abort.target_uav_id = 0;
				abort.mission_id = result.mission_id != 0
					? result.mission_id : config_.fire_mission_id;
				mission_sequence_ = std::max(
					mission_sequence_ + 1, static_cast<std::uint64_t>(now_ms));
				abort.sequence_number = mission_sequence_;
				abort.timestamp_ms = now_ms;
				abort.valid_until_ms = now_ms +
					config_.fire_command_lifetime_ms;
				abort.command_type = core::MissionCommandType::ABORT;
				fire_abort_published_ =
					communication_.publishMissionCommand(abort);
			}
			result.fire_alarm_active = fire_alarm_latched_;
			result.fire_abort_published = fire_abort_published_;
			result.fire_source_id = fire_source_id_;
			result.fire_detection_index = fire_detection_index_;

			if (!result.detection.has_aligned_self_state)
			{
				return result;
			}

			const core::UavState* formation_leader = nullptr;
			if (config_.task_guidance.mode ==
				RealUavGuidanceMode::FormationFollower)
			{
				core::FormationCommand formation_command;
				result.formation_command_received =
					communication_.takeLatestFormationCommandFor(
						config_.target_uav_id,
						config_.task_guidance.formation_leader_id,
						now_ms, formation_command);
				if (result.formation_command_received)
				{
					result.formation_command_accepted =
						task_guidance_.acceptFormationCommand(
							formation_command, now_ms);
				}
				for (const detection::PeerConflictEvaluation& evaluation :
					result.detection.peer_evaluations)
				{
					if (evaluation.aligned_peer_state.uav_id ==
						config_.task_guidance.formation_leader_id)
					{
						formation_leader = &evaluation.aligned_peer_state;
						break;
					}
				}
			}

			result.guidance = task_guidance_.update(
				result.detection.aligned_self_state,
				formation_leader,
				config_.require_mission_start
					? result.mission_state : MissionExecutionState::Running,
				config_.require_mission_start
					? result.mission_id : config_.fire_mission_id,
				now_ms);

			std::vector<core::UavState> observer_states;
			observer_states.push_back(result.detection.aligned_self_state);
			for (const detection::PeerConflictEvaluation& evaluation :
				result.detection.peer_evaluations)
			{
				observer_states.push_back(evaluation.aligned_peer_state);
			}
			if (config_.enable_perception_avoidance)
			{
				result.perception_updates = perception_fusion_.ingest(
					received_detections, observer_states, now_ms);
				const std::vector<perception::PerceptionObstacle> projected =
					perception_fusion_.activeObstacles(now_ms);
				std::vector<perception::PerceptionObstacle> obstacles;
				for (const perception::PerceptionObstacle& obstacle : projected)
					if (core::isAvoidanceObjectDetectionClass(obstacle.class_id))
						obstacles.push_back(obstacle);
				result.perception_obstacle_count = obstacles.size();
				result.perception_avoidance = perception_avoidance_.adjust(
					result.detection.aligned_self_state,
					result.guidance.preferred_velocity,
					obstacles, now_ms);
			}
			else
			{
				result.perception_avoidance.desired_velocity =
					result.guidance.preferred_velocity;
			}

			if (fire_alarm_latched_)
			{
				result.command.uav_id = config_.target_uav_id;
				result.command.timestamp_ms = now_ms;
				result.command.active = true;
				result.command_published =
					communication_.publishAvoidanceCommand(result.command);
				result.conservative_stop_published = result.command_published;
				return result;
			}

			if (!result.guidance.command_ready)
			{
				result.command.uav_id = config_.target_uav_id;
				result.command.timestamp_ms = now_ms;
				result.command.active = false;
				result.command_published =
					communication_.publishAvoidanceCommand(result.command);
				result.conservative_stop_published = result.command_published;
				return result;
			}

			// Once a peer has been observed, losing a usable state for that peer
			// must not be hidden by a stream of newly timestamped pass-through
			// commands. Such commands would continuously refresh the downstream
			// watchdog while planning without the missing aircraft. Publish an
			// explicit zero-velocity command instead. The active flag remains
			// semantic metadata; the velocity vector is authoritative end to end.
			if (!result.detection.stale_peer_ids.empty() ||
				!result.detection.future_peer_ids.empty())
			{
				result.command.uav_id = config_.target_uav_id;
				result.command.timestamp_ms = now_ms;
				result.command.active = false;
				result.command_published =
					communication_.publishAvoidanceCommand(result.command);
				result.conservative_stop_published =
					result.command_published;
				return result;
			}

			std::vector<avoidance::NeighborAvoidanceInput> neighbors;
			neighbors.reserve(result.detection.peer_evaluations.size());
			for (const detection::PeerConflictEvaluation& evaluation :
				result.detection.peer_evaluations)
			{
				avoidance::NeighborAvoidanceInput neighbor;
				neighbor.state = evaluation.aligned_peer_state;
				neighbor.conflict = evaluation.conflict_result;
				neighbor.communication.available = true;
				neighbor.communication.state_age_s = std::max(
					0.0,
					(static_cast<double>(now_ms) -
						static_cast<double>(evaluation.peer_source_timestamp_ms)) /
						1000.0);
				// DDS Deadline has no per-peer loss ratio. Treat an active miss as
				// a bounded global loss signal until a later state is accepted.
				neighbor.communication.packet_loss_ratio =
					state_deadline_degraded_ ? 1.0 : 0.0;
				neighbor.communication.stale = state_liveliness_lost_;
				result.largest_effective_planning_distance_m = std::max(
					result.largest_effective_planning_distance_m,
					planner_.effectiveSafetyRadius(
						horizontalRelativeSpeed(
							result.detection.aligned_self_state,
							neighbor.state),
						neighbor.communication));
				neighbors.push_back(neighbor);
			}

			result.command = avoidance_service_.plan(
				result.detection.aligned_self_state,
				result.perception_avoidance.desired_velocity,
				neighbors,
				now_ms);
			if (config_.enable_trajectory_prediction)
			{
				const avoidance::PredictionAssistedAvoidanceReport& prediction =
					prediction_planner_.lastReport();
				result.trajectory_prediction_ready = prediction.model_ready;
				result.trajectory_prediction_intervention =
					prediction.intervention;
				result.trajectory_predicted_conflicts =
					prediction.predicted_conflicts;
				result.trajectory_prediction_lead_ms =
					prediction.earliest_conflict_offset_ms;
			}
			result.command.active = result.command.active ||
				result.perception_avoidance.active;
			result.planning_succeeded = true;
			result.command_published =
				communication_.publishAvoidanceCommand(result.command);
			return result;
		}

		const RealUavAvoidanceNodeConfig& RealUavAvoidanceNode::config() const
		{
			return config_;
		}

		const avoidance::DelayAwareOrcaConfig&
			RealUavAvoidanceNode::plannerConfig() const
		{
			return planner_.config();
		}

		double RealUavAvoidanceNode::effectivePlanningDistance(
			double relative_speed_mps,
			const avoidance::CommunicationQuality& quality) const
		{
			return planner_.effectiveSafetyRadius(relative_speed_mps, quality);
		}

		double RealUavAvoidanceNode::requiredHorizontalWarningDistanceM()
		{
			return safety::minimumRealFlightHorizontalAlertThresholdM();
		}

		double RealUavAvoidanceNode::requiredMinimumPlanningDistanceM()
		{
			return safety::minimumRealFlightCenterSeparationM();
		}

	} // namespace application
} // namespace multi_uav
