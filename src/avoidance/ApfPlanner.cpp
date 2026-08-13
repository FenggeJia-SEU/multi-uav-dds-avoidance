#include "multi_uav/avoidance/ApfPlanner.hpp"

#include <cmath>

namespace multi_uav
{
	namespace avoidance
	{
		namespace
		{
			struct Vector3
			{
				double east = 0.0;
				double north = 0.0;
				double up = 0.0;
			};

			double magnitude(const Vector3& value)
			{
				return std::sqrt(
					value.east * value.east +
					value.north * value.north +
					value.up * value.up);
			}

			bool isFinite(const Vector3& value)
			{
				return std::isfinite(value.east) &&
					std::isfinite(value.north) &&
					std::isfinite(value.up);
			}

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

			Vector3 displacementAwayFromNeighbor(
				const core::UavState& self_state,
				const core::UavState& neighbor_state)
			{
				Vector3 value;
				value.east =
					self_state.position.east_m - neighbor_state.position.east_m;
				value.north =
					self_state.position.north_m - neighbor_state.position.north_m;
				value.up =
					self_state.position.up_m - neighbor_state.position.up_m;
				return value;
			}

			Vector3 fallbackDirection(
				const core::UavState& self_state,
				const core::UavState& neighbor_state,
				double epsilon)
			{
				Vector3 value;
				value.east =
					self_state.velocity.east_mps - neighbor_state.velocity.east_mps;
				value.north =
					self_state.velocity.north_mps - neighbor_state.velocity.north_mps;
				value.up =
					self_state.velocity.up_mps - neighbor_state.velocity.up_mps;

				if (magnitude(value) <= epsilon || !isFinite(value))
				{
					value.east = 1.0;
					value.north = 0.0;
					value.up = 0.0;
				}

				return value;
			}

			Vector3 normalize(const Vector3& value, double epsilon)
			{
				const double length = magnitude(value);
				if (length <= epsilon || !std::isfinite(length))
				{
					Vector3 zero;
					return zero;
				}

				Vector3 unit;
				unit.east = value.east / length;
				unit.north = value.north / length;
				unit.up = value.up / length;
				return unit;
			}

			Vector3 limitMagnitude(const Vector3& value, double max_magnitude)
			{
				if (max_magnitude <= 0.0 || !std::isfinite(max_magnitude))
				{
					Vector3 zero;
					return zero;
				}

				const double length = magnitude(value);
				if (length <= max_magnitude || length == 0.0 ||
					!std::isfinite(length))
				{
					return isFinite(value) ? value : Vector3{};
				}

				const double scale = max_magnitude / length;
				Vector3 limited;
				limited.east = value.east * scale;
				limited.north = value.north * scale;
				limited.up = value.up * scale;
				return limited;
			}

			bool isValidConflictingNeighbor(
				const AvoidancePlanningContext& context,
				const NeighborAvoidanceInput& neighbor)
			{
				return neighbor.conflict.self_id == context.self_state.uav_id &&
					neighbor.conflict.peer_id == neighbor.state.uav_id &&
					neighbor.conflict.conflict;
			}
		}

		ApfPlanner::ApfPlanner()
			: config_()
		{
		}

		ApfPlanner::ApfPlanner(const ApfConfig& config)
			: config_(config)
		{
		}

		core::AvoidanceCommand ApfPlanner::plan(
			const AvoidancePlanningContext& context)
		{
			core::AvoidanceCommand command;
			command.uav_id = context.self_state.uav_id;
			command.timestamp_ms = context.now_ms;
			command.active = false;

			Vector3 desired = fromVelocity(context.preferred_velocity);

			for (const NeighborAvoidanceInput& neighbor : context.neighbors)
			{
				if (!isValidConflictingNeighbor(context, neighbor))
				{
					continue;
				}

				Vector3 away =
					displacementAwayFromNeighbor(context.self_state, neighbor.state);
				double distance = magnitude(away);

				if (distance <= config_.epsilon || !std::isfinite(distance))
				{
					away = fallbackDirection(
						context.self_state,
						neighbor.state,
						config_.epsilon);
					distance = config_.epsilon;
				}

				if (distance >= config_.influence_radius_m)
				{
					continue;
				}

				const Vector3 direction = normalize(away, config_.epsilon);
				const double strength =
					config_.repulsive_gain *
					((1.0 / distance) -
						(1.0 / config_.influence_radius_m)) /
					(distance * distance);

				if (!std::isfinite(strength) || strength <= 0.0)
				{
					continue;
				}

				desired.east += direction.east * strength;
				desired.north += direction.north * strength;
				desired.up += direction.up * strength;
				command.active = true;
			}

			desired = limitMagnitude(desired, config_.max_speed_mps);
			command.desired_velocity = toVelocity(desired);
			return command;
		}

		const char* ApfPlanner::name() const
		{
			return "APF";
		}

		const ApfConfig& ApfPlanner::config() const
		{
			return config_;
		}

	} // namespace avoidance
} // namespace multi_uav
