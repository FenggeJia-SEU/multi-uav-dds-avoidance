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
			const double kRequiredHorizontalWarningDistanceM = 1.5;
			const double kRequiredMinimumPlanningDistanceM = 1.0;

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
			if (config.target_uav_id == 0)
			{
				throw std::invalid_argument(
					"target UAV ID must be non-zero");
			}
			if (config.max_state_age_ms == 0)
			{
				throw std::invalid_argument(
					"maximum state age must be positive");
			}
			if (!finitePositive(config.cpa_lookahead_time_s) ||
				!finitePositive(config.horizontal_warning_distance_m) ||
				!finitePositive(config.vertical_warning_distance_m) ||
				!finitePositive(config.minimum_planning_distance_m) ||
				!finitePositive(config.maximum_planning_distance_m) ||
				!finitePositive(config.max_horizontal_speed_mps))
			{
				throw std::invalid_argument(
					"real-UAV distances, time and speed must be finite and positive");
			}
			if (config.horizontal_warning_distance_m <
				kRequiredHorizontalWarningDistanceM)
			{
				throw std::invalid_argument(
					"horizontal warning distance must be at least 1.5 m");
			}
			if (config.minimum_planning_distance_m <
				kRequiredMinimumPlanningDistanceM)
			{
				throw std::invalid_argument(
					"minimum planning distance must be at least 1.0 m");
			}
			if (config.horizontal_warning_distance_m <
				config.minimum_planning_distance_m)
			{
				throw std::invalid_argument(
					"warning distance must cover the minimum planning distance");
			}
			if (config.maximum_planning_distance_m <
				config.minimum_planning_distance_m)
			{
				throw std::invalid_argument(
					"maximum planning distance must not be below the minimum");
			}
			return config;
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
			detection::CpaConflictConfig result;
			result.lookahead_time_s = config.cpa_lookahead_time_s;
			result.horizontal_threshold_m =
				config.horizontal_warning_distance_m;
			result.vertical_threshold_m =
				config.vertical_warning_distance_m;
			return result;
		}

		avoidance::DelayAwareOrcaConfig RealUavAvoidanceNode::makePlannerConfig(
			const RealUavAvoidanceNodeConfig& config)
		{
			avoidance::DelayAwareOrcaConfig result;
			result.base_safety_radius_m =
				config.minimum_planning_distance_m;
			result.minimum_effective_radius_m =
				config.minimum_planning_distance_m;
			result.maximum_effective_radius_m =
				config.maximum_planning_distance_m;
			result.max_speed_mps = config.max_horizontal_speed_mps;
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
			  detection_service_(makeDetectionConfig(config_)),
			  planner_(makePlannerConfig(config_)),
			  avoidance_service_(planner_),
			  state_deadline_degraded_(false),
			  state_liveliness_lost_(false),
			  state_liveliness_recovery_pending_(false)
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

			if (!result.detection.has_aligned_self_state)
			{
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
				result.detection.aligned_self_state.velocity,
				neighbors,
				now_ms);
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
			return kRequiredHorizontalWarningDistanceM;
		}

		double RealUavAvoidanceNode::requiredMinimumPlanningDistanceM()
		{
			return kRequiredMinimumPlanningDistanceM;
		}

	} // namespace application
} // namespace multi_uav
