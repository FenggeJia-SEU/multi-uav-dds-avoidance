#include "multi_uav/avoidance/VelocityObstaclePlanner.hpp"

#include <cmath>
#include <limits>
#include <vector>

namespace multi_uav
{
	namespace avoidance
	{
		namespace
		{
			const double kPi = 3.14159265358979323846;

			struct Vector3
			{
				double east = 0.0;
				double north = 0.0;
				double up = 0.0;
			};

			Vector3 fromVelocity(const core::Velocity3D& velocity)
			{
				Vector3 value;
				value.east = velocity.east_mps;
				value.north = velocity.north_mps;
				value.up = velocity.up_mps;
				return value;
			}

			core::Velocity3D toVelocity(const Vector3& value)
			{
				core::Velocity3D velocity;
				velocity.east_mps = value.east;
				velocity.north_mps = value.north;
				velocity.up_mps = value.up;
				return velocity;
			}

			Vector3 fromStateVelocity(const core::UavState& state)
			{
				return fromVelocity(state.velocity);
			}

			Vector3 relativePosition(
				const core::UavState& self_state,
				const core::UavState& neighbor_state)
			{
				Vector3 value;
				value.east =
					neighbor_state.position.east_m - self_state.position.east_m;
				value.north =
					neighbor_state.position.north_m - self_state.position.north_m;
				value.up =
					neighbor_state.position.up_m - self_state.position.up_m;
				return value;
			}

			double dot(const Vector3& lhs, const Vector3& rhs)
			{
				return lhs.east * rhs.east +
					lhs.north * rhs.north +
					lhs.up * rhs.up;
			}

			double magnitude(const Vector3& value)
			{
				return std::sqrt(dot(value, value));
			}

			double distanceSquared(const Vector3& lhs, const Vector3& rhs)
			{
				const double east = lhs.east - rhs.east;
				const double north = lhs.north - rhs.north;
				const double up = lhs.up - rhs.up;
				return east * east + north * north + up * up;
			}

			bool isFinite(const Vector3& value)
			{
				return std::isfinite(value.east) &&
					std::isfinite(value.north) &&
					std::isfinite(value.up);
			}

			Vector3 scale(const Vector3& value, double factor)
			{
				Vector3 result;
				result.east = value.east * factor;
				result.north = value.north * factor;
				result.up = value.up * factor;
				return result;
			}

			Vector3 normalize(const Vector3& value, double epsilon)
			{
				const double length = magnitude(value);
				if (length <= epsilon || !std::isfinite(length))
				{
					Vector3 zero;
					return zero;
				}

				return scale(value, 1.0 / length);
			}

			Vector3 subtract(const Vector3& lhs, const Vector3& rhs)
			{
				Vector3 result;
				result.east = lhs.east - rhs.east;
				result.north = lhs.north - rhs.north;
				result.up = lhs.up - rhs.up;
				return result;
			}

			Vector3 average(const Vector3& lhs, const Vector3& rhs)
			{
				Vector3 result;
				result.east = 0.5 * (lhs.east + rhs.east);
				result.north = 0.5 * (lhs.north + rhs.north);
				result.up = 0.5 * (lhs.up + rhs.up);
				return result;
			}

			Vector3 limitMagnitude(const Vector3& value, double max_magnitude)
			{
				if (max_magnitude <= 0.0 || !std::isfinite(max_magnitude))
				{
					Vector3 zero;
					return zero;
				}

				const double length = magnitude(value);
				if (length <= max_magnitude && isFinite(value))
				{
					return value;
				}

				if (length <= 0.0 || !std::isfinite(length))
				{
					Vector3 zero;
					return zero;
				}

				return scale(value, max_magnitude / length);
			}

			double clamped(double value, double low, double high)
			{
				if (value < low)
				{
					return low;
				}
				if (value > high)
				{
					return high;
				}
				return value;
			}

			bool isValidConflictingNeighbor(
				const AvoidancePlanningContext& context,
				const NeighborAvoidanceInput& neighbor)
			{
				return neighbor.conflict.self_id == context.self_state.uav_id &&
					neighbor.conflict.peer_id == neighbor.state.uav_id &&
					neighbor.conflict.conflict;
			}

			Vector3 fallbackAwayDirection(
				const AvoidancePlanningContext& context)
			{
				Vector3 sum;
				for (const NeighborAvoidanceInput& neighbor : context.neighbors)
				{
					if (!isValidConflictingNeighbor(context, neighbor))
					{
						continue;
					}

					const Vector3 away = subtract(
						relativePosition(context.self_state, neighbor.state),
						Vector3{});
					sum.east -= away.east;
					sum.north -= away.north;
					sum.up -= away.up;
				}

				return sum;
			}

			Vector3 deterministicFallbackVelocity(
				const AvoidancePlanningContext& context,
				const VelocityObstacleConfig& config)
			{
				Vector3 direction = fallbackAwayDirection(context);
				if (magnitude(direction) <= config.epsilon ||
					!isFinite(direction))
				{
					direction.east = -context.preferred_velocity.east_mps;
					direction.north = -context.preferred_velocity.north_mps;
					direction.up = -context.preferred_velocity.up_mps;
				}

				if (magnitude(direction) <= config.epsilon ||
					!isFinite(direction))
				{
					direction.east = 1.0;
					direction.north = 0.0;
					direction.up = 0.0;
				}

				return scale(
					normalize(direction, config.epsilon),
					config.max_speed_mps);
			}

			Vector3 obstacleApexVelocity(
				const AvoidancePlanningContext& context,
				const NeighborAvoidanceInput& neighbor,
				VelocityObstacleMode mode)
			{
				const Vector3 neighbor_velocity =
					fromStateVelocity(neighbor.state);
				if (mode == VelocityObstacleMode::RVO)
				{
					return average(
						fromStateVelocity(context.self_state),
						neighbor_velocity);
				}

				return neighbor_velocity;
			}

			bool isCandidateDangerousForNeighbor(
				const Vector3& candidate,
				const AvoidancePlanningContext& context,
				const NeighborAvoidanceInput& neighbor,
				const VelocityObstacleConfig& config)
			{
				const Vector3 relative_position =
					relativePosition(context.self_state, neighbor.state);
				const double distance = magnitude(relative_position);

				if (distance <= config.safety_radius_m + config.epsilon)
				{
					return true;
				}

				if (!std::isfinite(distance))
				{
					return true;
				}

				const Vector3 axis =
					normalize(relative_position, config.epsilon);
				const Vector3 apex =
					obstacleApexVelocity(context, neighbor, config.mode);
				const Vector3 relative_velocity = subtract(candidate, apex);
				const double closing_speed = dot(relative_velocity, axis);

				if (closing_speed <= config.epsilon ||
					!std::isfinite(closing_speed))
				{
					return false;
				}

				const double lateral_speed_squared =
					dot(relative_velocity, relative_velocity) -
					closing_speed * closing_speed;
				const double radius = config.safety_radius_m;
				const double tangent_denominator =
					distance * distance - radius * radius;

				if (tangent_denominator <= config.epsilon)
				{
					return true;
				}

				const double cone_slope_squared =
					(radius * radius) / tangent_denominator;

				if (lateral_speed_squared >
					closing_speed * closing_speed * cone_slope_squared)
				{
					return false;
				}

				const double time_to_boundary =
					(distance - radius) / closing_speed;
				return time_to_boundary <= config.time_horizon_s;
			}

			bool isCandidateSafe(
				const Vector3& candidate,
				const AvoidancePlanningContext& context,
				const VelocityObstacleConfig& config)
			{
				if (!isFinite(candidate) ||
					magnitude(candidate) > config.max_speed_mps + config.epsilon)
				{
					return false;
				}

				for (const NeighborAvoidanceInput& neighbor : context.neighbors)
				{
					if (!isValidConflictingNeighbor(context, neighbor))
					{
						continue;
					}

					if (isCandidateDangerousForNeighbor(
							candidate,
							context,
							neighbor,
							config))
					{
						return false;
					}
				}

				return true;
			}

			std::vector<Vector3> makeCandidates(
				const Vector3& preferred,
				const VelocityObstacleConfig& config)
			{
				std::vector<Vector3> candidates;
				candidates.push_back(limitMagnitude(
					preferred,
					config.max_speed_mps));

				const int speed_samples =
					config.candidate_speed_samples > 0 ?
					config.candidate_speed_samples : 1;
				const int angle_samples =
					config.candidate_angle_samples > 0 ?
					config.candidate_angle_samples : 1;
				const double up = clamped(
					preferred.up,
					-config.max_speed_mps,
					config.max_speed_mps);
				const double horizontal_max = std::sqrt(
					config.max_speed_mps * config.max_speed_mps -
					up * up);

				for (int speed_index = 0;
					speed_index <= speed_samples;
					++speed_index)
				{
					const double speed =
						horizontal_max *
						static_cast<double>(speed_index) /
						static_cast<double>(speed_samples);

					for (int angle_index = 0;
						angle_index < angle_samples;
						++angle_index)
					{
						const double angle =
							2.0 * kPi *
							static_cast<double>(angle_index) /
							static_cast<double>(angle_samples);

						Vector3 candidate;
						candidate.east = speed * std::cos(angle);
						candidate.north = speed * std::sin(angle);
						candidate.up = up;
						candidates.push_back(candidate);
					}
				}

				return candidates;
			}
		}

		VelocityObstaclePlanner::VelocityObstaclePlanner()
			: config_()
		{
		}

		VelocityObstaclePlanner::VelocityObstaclePlanner(
			const VelocityObstacleConfig& config)
			: config_(config)
		{
		}

		core::AvoidanceCommand VelocityObstaclePlanner::plan(
			const AvoidancePlanningContext& context)
		{
			core::AvoidanceCommand command;
			command.uav_id = context.self_state.uav_id;
			command.timestamp_ms = context.now_ms;
			command.active = false;
			command.desired_velocity = context.preferred_velocity;

			Vector3 preferred = fromVelocity(context.preferred_velocity);
			preferred = limitMagnitude(preferred, config_.max_speed_mps);

			bool has_valid_conflict = false;
			for (const NeighborAvoidanceInput& neighbor : context.neighbors)
			{
				if (isValidConflictingNeighbor(context, neighbor))
				{
					has_valid_conflict = true;
					break;
				}
			}

			if (!has_valid_conflict)
			{
				return command;
			}

			if (isCandidateSafe(preferred, context, config_))
			{
				command.desired_velocity = toVelocity(preferred);
				return command;
			}

			const std::vector<Vector3> candidates =
				makeCandidates(preferred, config_);
			double best_cost = std::numeric_limits<double>::infinity();
			bool found = false;
			Vector3 best;

			for (const Vector3& candidate : candidates)
			{
				if (!isCandidateSafe(candidate, context, config_))
				{
					continue;
				}

				const double cost = distanceSquared(candidate, preferred);
				if (cost < best_cost)
				{
					best_cost = cost;
					best = candidate;
					found = true;
				}
			}

			command.active = true;
			if (found)
			{
				command.desired_velocity = toVelocity(best);
			}
			else
			{
				command.desired_velocity = toVelocity(limitMagnitude(
					deterministicFallbackVelocity(context, config_),
					config_.max_speed_mps));
			}

			return command;
		}

		const char* VelocityObstaclePlanner::name() const
		{
			return config_.mode == VelocityObstacleMode::RVO ?
				"RVO" : "VO";
		}

		const VelocityObstacleConfig& VelocityObstaclePlanner::config() const
		{
			return config_;
		}

	} // namespace avoidance
} // namespace multi_uav
