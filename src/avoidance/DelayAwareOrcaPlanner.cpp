#include "multi_uav/avoidance/DelayAwareOrcaPlanner.hpp"

#include "OrcaSolver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace multi_uav
{
	namespace avoidance
	{
		namespace
		{
			double nonNegativeFinite(double value)
			{
				return std::isfinite(value) && value > 0.0 ? value : 0.0;
			}

			double boundedMargin(double coefficient, double input, double maximum)
			{
				const double safe_maximum = nonNegativeFinite(maximum);
				if (safe_maximum == 0.0 || std::isnan(input) || input <= 0.0)
				{
					return 0.0;
				}

				if (std::isinf(input))
				{
					return input > 0.0 ? safe_maximum : 0.0;
				}

				if (std::isnan(coefficient) || coefficient <= 0.0)
				{
					return 0.0;
				}
				if (std::isinf(coefficient))
				{
					return safe_maximum;
				}

				const double margin = coefficient * input;
				if (!std::isfinite(margin))
				{
					return safe_maximum;
				}
				return std::min(std::max(margin, 0.0), safe_maximum);
			}

			double normalizedLoss(double packet_loss_ratio)
			{
				if (std::isnan(packet_loss_ratio) || packet_loss_ratio <= 0.0)
				{
					return 0.0;
				}
				if (!std::isfinite(packet_loss_ratio) || packet_loss_ratio >= 1.0)
				{
					return 1.0;
				}
				return packet_loss_ratio;
			}

			double horizontalRelativeSpeed(
				const core::UavState& self_state,
				const core::UavState& neighbor_state)
			{
				const double east = self_state.velocity.east_mps -
					neighbor_state.velocity.east_mps;
				const double north = self_state.velocity.north_mps -
					neighbor_state.velocity.north_mps;
				if (!std::isfinite(east) || !std::isfinite(north))
				{
					return std::numeric_limits<double>::infinity();
				}
				const double squared = east * east + north * north;
				if (!std::isfinite(squared))
				{
					return std::numeric_limits<double>::infinity();
				}
				if (squared <= 0.0)
				{
					return 0.0;
				}
				return std::sqrt(squared);
			}

			bool isValidConflictingNeighbor(
				const DelayAwarePlanningContext& context,
				const DelayAwareNeighborInput& neighbor)
			{
				return neighbor.avoidance.conflict.self_id ==
						context.self_state.uav_id &&
					neighbor.avoidance.conflict.peer_id ==
						neighbor.avoidance.state.uav_id &&
					neighbor.avoidance.conflict.conflict;
			}

			detail::OrcaSolveParameters makeSolveParameters(
				const DelayAwareOrcaConfig& config)
			{
				detail::OrcaSolveParameters parameters;
				parameters.time_horizon_s = config.time_horizon_s;
				parameters.collision_time_step_s =
					config.collision_time_step_s;
				parameters.max_speed_mps = config.max_speed_mps;
				parameters.epsilon = config.epsilon;
				return parameters;
			}
		}

		DelayAwareOrcaPlanner::DelayAwareOrcaPlanner()
			: config_()
		{
		}

		DelayAwareOrcaPlanner::DelayAwareOrcaPlanner(
			const DelayAwareOrcaConfig& config)
			: config_(config)
		{
		}

		core::AvoidanceCommand DelayAwareOrcaPlanner::plan(
			const AvoidancePlanningContext& context)
		{
			DelayAwarePlanningContext delay_context;
			delay_context.self_state = context.self_state;
			delay_context.preferred_velocity = context.preferred_velocity;
			delay_context.now_ms = context.now_ms;
			delay_context.neighbors.reserve(context.neighbors.size());

			for (const NeighborAvoidanceInput& neighbor : context.neighbors)
			{
				DelayAwareNeighborInput input;
				input.avoidance = neighbor;
				delay_context.neighbors.push_back(input);
			}

			return planWithCommunication(delay_context);
		}

		core::AvoidanceCommand DelayAwareOrcaPlanner::planWithCommunication(
			const DelayAwarePlanningContext& context)
		{
			AvoidancePlanningContext base_context;
			base_context.self_state = context.self_state;
			base_context.preferred_velocity = context.preferred_velocity;
			base_context.now_ms = context.now_ms;
			base_context.neighbors.reserve(context.neighbors.size());

			for (const DelayAwareNeighborInput& neighbor : context.neighbors)
			{
				base_context.neighbors.push_back(neighbor.avoidance);
			}

			std::vector<detail::OrcaNeighborConstraintInput> constraints;
			constraints.reserve(context.neighbors.size());
			for (std::size_t index = 0; index < context.neighbors.size(); ++index)
			{
				const DelayAwareNeighborInput& source = context.neighbors[index];
				if (!isValidConflictingNeighbor(context, source))
				{
					continue;
				}

				detail::OrcaNeighborConstraintInput constraint;
				constraint.neighbor = &base_context.neighbors[index];
				constraint.safety_radius_m = effectiveSafetyRadius(
					horizontalRelativeSpeed(
						context.self_state,
						source.avoidance.state),
					source.communication);
				constraints.push_back(constraint);
			}

			return detail::solveOrca(
				base_context,
				makeSolveParameters(config_),
				constraints);
		}

		const char* DelayAwareOrcaPlanner::name() const
		{
			return "DelayAwareORCA";
		}

		const DelayAwareOrcaConfig& DelayAwareOrcaPlanner::config() const
		{
			return config_;
		}

		double DelayAwareOrcaPlanner::effectiveSafetyRadius(
			double relative_speed_mps,
			const CommunicationQuality& communication) const
		{
			double minimum = nonNegativeFinite(
				config_.minimum_effective_radius_m);
			double maximum = nonNegativeFinite(
				config_.maximum_effective_radius_m);
			if (maximum < minimum)
			{
				maximum = minimum;
			}

			double radius = std::isfinite(config_.base_safety_radius_m) ?
				config_.base_safety_radius_m : minimum;
			double conservative_relative_speed = relative_speed_mps;
			if (std::isnan(conservative_relative_speed) ||
				(conservative_relative_speed > 0.0 &&
					std::isinf(conservative_relative_speed)))
			{
				conservative_relative_speed =
					std::numeric_limits<double>::infinity();
			}
			radius += boundedMargin(
				config_.k_velocity_s,
				conservative_relative_speed,
				config_.max_velocity_margin_m);
			radius += boundedMargin(
				config_.k_state_age_mps,
				communication.state_age_s,
				config_.max_age_margin_m);
			radius += boundedMargin(
				config_.k_loss_m,
				normalizedLoss(communication.packet_loss_ratio),
				config_.max_loss_margin_m);

			if (communication.stale)
			{
				radius += std::min(
					nonNegativeFinite(config_.stale_margin_m),
					nonNegativeFinite(config_.max_stale_margin_m));
			}

			if (!std::isfinite(radius))
			{
				radius = maximum;
			}
			return std::max(minimum, std::min(maximum, radius));
		}

	} // namespace avoidance
} // namespace multi_uav
