#include "multi_uav/avoidance/OrcaPlanner.hpp"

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
			const double kDefaultEpsilon = 1.0e-6;
			const double kMinimumEpsilon = 1.0e-12;
			const double kMaximumEpsilon = 1.0e-2;
			const double kDefaultTimeHorizonS = 8.0;
			const double kDefaultCollisionTimeStepS = 0.1;
			const double kMinimumTimeS = 1.0e-4;
			const double kMaximumTimeS = 1.0e6;
			const double kDefaultMaxSpeedMps = 8.0;
			const double kMaximumSpeedMps = 1.0e4;
			const double kDefaultMinimumProgressRatio = 0.6;
			const double kDefaultSymmetryBreakLateralSpeedMps = 2.0;
			const double kDefaultCombinedRadiusM = 3.0;
			const double kMaximumCombinedRadiusM = 1.0e6;

			struct Vec2
			{
				double east = 0.0;
				double north = 0.0;
			};

			struct OrcaLine
			{
				Vec2 point;
				Vec2 direction;
			};

			double sanitizePositive(
				double value,
				double fallback,
				double minimum,
				double maximum)
			{
				if (!std::isfinite(value) || value <= minimum)
				{
					return fallback;
				}
				return std::min(value, maximum);
			}

			detail::OrcaSolveParameters sanitizeParameters(
				const detail::OrcaSolveParameters& parameters)
			{
				detail::OrcaSolveParameters sanitized;
				sanitized.epsilon = sanitizePositive(
					parameters.epsilon,
					kDefaultEpsilon,
					kMinimumEpsilon,
					kMaximumEpsilon);
				sanitized.time_horizon_s = sanitizePositive(
					parameters.time_horizon_s,
					kDefaultTimeHorizonS,
					kMinimumTimeS,
					kMaximumTimeS);
				sanitized.collision_time_step_s = sanitizePositive(
					parameters.collision_time_step_s,
					kDefaultCollisionTimeStepS,
					kMinimumTimeS,
					kMaximumTimeS);

				if (!std::isfinite(parameters.max_speed_mps) ||
					parameters.max_speed_mps < 0.0)
				{
					sanitized.max_speed_mps = kDefaultMaxSpeedMps;
				}
				else
				{
					sanitized.max_speed_mps = std::min(
						parameters.max_speed_mps,
						kMaximumSpeedMps);
				}

				if (!std::isfinite(parameters.minimum_progress_ratio) ||
					parameters.minimum_progress_ratio < 0.0)
				{
					sanitized.minimum_progress_ratio =
						kDefaultMinimumProgressRatio;
				}
				else
				{
					sanitized.minimum_progress_ratio = std::min(
						parameters.minimum_progress_ratio,
						1.0);
				}

				if (!std::isfinite(
						parameters.symmetry_break_lateral_speed_mps) ||
					parameters.symmetry_break_lateral_speed_mps < 0.0)
				{
					sanitized.symmetry_break_lateral_speed_mps =
						kDefaultSymmetryBreakLateralSpeedMps;
				}
				else
				{
					sanitized.symmetry_break_lateral_speed_mps = std::min(
						parameters.symmetry_break_lateral_speed_mps,
						kMaximumSpeedMps);
				}
				return sanitized;
			}

			double sanitizeCombinedSafetyRadius(double radius_m)
			{
				// ORCA geometry uses the combined self-plus-peer safety radius.
				if (!std::isfinite(radius_m))
				{
					return kDefaultCombinedRadiusM;
				}
				if (radius_m < 0.0)
				{
					return 0.0;
				}
				return std::min(radius_m, kMaximumCombinedRadiusM);
			}

			Vec2 add(const Vec2& lhs, const Vec2& rhs)
			{
				Vec2 result;
				result.east = lhs.east + rhs.east;
				result.north = lhs.north + rhs.north;
				return result;
			}

			Vec2 subtract(const Vec2& lhs, const Vec2& rhs)
			{
				Vec2 result;
				result.east = lhs.east - rhs.east;
				result.north = lhs.north - rhs.north;
				return result;
			}

			Vec2 scale(const Vec2& value, double factor)
			{
				Vec2 result;
				result.east = value.east * factor;
				result.north = value.north * factor;
				return result;
			}

			double dot(const Vec2& lhs, const Vec2& rhs)
			{
				return lhs.east * rhs.east + lhs.north * rhs.north;
			}

			double determinant(const Vec2& lhs, const Vec2& rhs)
			{
				return lhs.east * rhs.north - lhs.north * rhs.east;
			}

			double lengthSquared(const Vec2& value)
			{
				return dot(value, value);
			}

			double length(const Vec2& value)
			{
				return std::sqrt(lengthSquared(value));
			}

			bool isFinite(const Vec2& value)
			{
				return std::isfinite(value.east) &&
					std::isfinite(value.north);
			}

			Vec2 normalize(const Vec2& value, double epsilon)
			{
				const double value_length = length(value);
				if (value_length <= epsilon || !std::isfinite(value_length))
				{
					return Vec2{};
				}
				return scale(value, 1.0 / value_length);
			}

			Vec2 fromVelocity(const core::Velocity3D& velocity)
			{
				Vec2 value;
				value.east = velocity.east_mps;
				value.north = velocity.north_mps;
				return value;
			}

			Vec2 relativePosition(
				const core::UavState& self_state,
				const core::UavState& neighbor_state)
			{
				Vec2 value;
				value.east = neighbor_state.position.east_m -
					self_state.position.east_m;
				value.north = neighbor_state.position.north_m -
					self_state.position.north_m;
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

			Vec2 deterministicSeparationDirection(
				core::UavId self_id,
				core::UavId peer_id)
			{
				Vec2 direction;
				if (self_id < peer_id)
				{
					direction.east = -1.0;
				}
				else if (self_id > peer_id)
				{
					direction.east = 1.0;
				}
				else
				{
					direction.north = 1.0;
				}
				return direction;
			}

			OrcaLine constructOrcaConstraint(
				const AvoidancePlanningContext& context,
				const NeighborAvoidanceInput& neighbor,
				double safety_radius_m,
				const detail::OrcaSolveParameters& config)
			{
				const Vec2 self_velocity = fromVelocity(context.self_state.velocity);
				const Vec2 neighbor_velocity = fromVelocity(neighbor.state.velocity);
				const Vec2 relative_position =
					relativePosition(context.self_state, neighbor.state);
				const Vec2 relative_velocity =
					subtract(self_velocity, neighbor_velocity);
				const double distance_squared = lengthSquared(relative_position);
				const double radius = std::max(safety_radius_m, config.epsilon);
				const double radius_squared = radius * radius;

				Vec2 direction;
				Vec2 correction;

				if (distance_squared > radius_squared)
				{
					const double inverse_horizon =
						1.0 / std::max(config.time_horizon_s, config.epsilon);
					const Vec2 w = subtract(
						relative_velocity,
						scale(relative_position, inverse_horizon));
					const double w_length_squared = lengthSquared(w);
					const double projection = dot(w, relative_position);

					if (projection < 0.0 &&
						projection * projection >
							radius_squared * w_length_squared)
					{
						const double w_length = std::sqrt(w_length_squared);
						Vec2 unit_w = normalize(w, config.epsilon);
						if (lengthSquared(unit_w) <= config.epsilon * config.epsilon)
						{
							unit_w = normalize(
								scale(relative_position, -1.0),
								config.epsilon);
						}
						direction.east = unit_w.north;
						direction.north = -unit_w.east;
						correction = scale(
							unit_w,
							radius * inverse_horizon - w_length);
					}
					else
					{
						const double leg = std::sqrt(std::max(
							distance_squared - radius_squared,
							0.0));

						if (determinant(relative_position, w) > 0.0)
						{
							direction.east =
								(relative_position.east * leg -
									relative_position.north * radius) /
								distance_squared;
							direction.north =
								(relative_position.east * radius +
									relative_position.north * leg) /
								distance_squared;
						}
						else
						{
							direction.east =
								-(relative_position.east * leg +
									relative_position.north * radius) /
								distance_squared;
							direction.north =
								-(-relative_position.east * radius +
									relative_position.north * leg) /
								distance_squared;
						}

						const double projected_speed =
							dot(relative_velocity, direction);
						correction = subtract(
							scale(direction, projected_speed),
							relative_velocity);
					}
				}
				else
				{
					const double inverse_time_step = 1.0 /
						std::max(config.collision_time_step_s, config.epsilon);
					const Vec2 w = subtract(
						relative_velocity,
						scale(relative_position, inverse_time_step));
					const double w_length = length(w);
					Vec2 unit_w = normalize(w, config.epsilon);

					if (lengthSquared(unit_w) <= config.epsilon * config.epsilon)
					{
						unit_w = deterministicSeparationDirection(
							context.self_state.uav_id,
							neighbor.state.uav_id);
					}

					direction.east = unit_w.north;
					direction.north = -unit_w.east;
					correction = scale(
						unit_w,
						radius * inverse_time_step - w_length);
				}

				if (!isFinite(direction) || !isFinite(correction))
				{
					const Vec2 separation_direction =
						deterministicSeparationDirection(
							context.self_state.uav_id,
							neighbor.state.uav_id);
					direction.east = separation_direction.north;
					direction.north = -separation_direction.east;
					correction = scale(
						separation_direction,
						radius / std::max(
							config.collision_time_step_s,
							config.epsilon));
				}

				OrcaLine line;
				line.point = add(self_velocity, scale(correction, 0.5));
				line.direction = normalize(direction, config.epsilon);
				return line;
			}

			bool satisfies(const OrcaLine& line, const Vec2& velocity, double epsilon)
			{
				return determinant(
					line.direction,
					subtract(line.point, velocity)) <= epsilon;
			}

			Vec2 limitToCircle(const Vec2& value, double radius)
			{
				const double value_length = length(value);
				if (!isFinite(value) || !std::isfinite(value_length))
				{
					return Vec2{};
				}
				if (value_length <= radius || value_length == 0.0)
				{
					return value;
				}
				return scale(value, radius / value_length);
			}

			bool solveOnLine(
				const std::vector<OrcaLine>& lines,
				std::size_t line_index,
				double radius,
				const Vec2& objective,
				bool optimize_direction,
				double epsilon,
				Vec2& result)
			{
				const OrcaLine& line = lines[line_index];
				const double point_projection = dot(line.point, line.direction);
				const double discriminant = point_projection * point_projection +
					radius * radius - lengthSquared(line.point);

				if (discriminant < -epsilon)
				{
					return false;
				}

				const double root = std::sqrt(std::max(discriminant, 0.0));
				double left = -point_projection - root;
				double right = -point_projection + root;

				for (std::size_t index = 0; index < line_index; ++index)
				{
					const double denominator = determinant(
						line.direction,
						lines[index].direction);
					const double numerator = determinant(
						lines[index].direction,
						subtract(line.point, lines[index].point));

					if (std::fabs(denominator) <= epsilon)
					{
						if (numerator < -epsilon)
						{
							return false;
						}
						continue;
					}

					const double parameter = numerator / denominator;
					if (denominator >= 0.0)
					{
						right = std::min(right, parameter);
					}
					else
					{
						left = std::max(left, parameter);
					}

					if (left > right + epsilon)
					{
						return false;
					}
				}

				double selected = 0.0;
				if (optimize_direction)
				{
					selected = dot(objective, line.direction) > 0.0 ?
						right : left;
				}
				else
				{
					const double objective_parameter = dot(
						line.direction,
						subtract(objective, line.point));
					selected = std::max(
						left,
						std::min(right, objective_parameter));
				}
				result = add(line.point, scale(line.direction, selected));
				return isFinite(result);
			}

			std::size_t solveLinearProgram(
				const std::vector<OrcaLine>& lines,
				double radius,
				const Vec2& objective,
				bool optimize_direction,
				double epsilon,
				Vec2& result)
			{
				result = optimize_direction ?
					scale(normalize(objective, epsilon), radius) :
					limitToCircle(objective, radius);
				for (std::size_t index = 0; index < lines.size(); ++index)
				{
					if (satisfies(lines[index], result, epsilon))
					{
						continue;
					}

					const Vec2 previous = result;
					if (!solveOnLine(
							lines,
							index,
							radius,
							objective,
							optimize_direction,
							epsilon,
							result))
					{
						result = previous;
						return index;
					}
				}
				return isFinite(result) ? lines.size() : 0U;
			}

			double constraintViolation(
				const OrcaLine& line,
				const Vec2& velocity)
			{
				return determinant(
					line.direction,
					subtract(line.point, velocity));
			}

			double maximumConstraintViolation(
				const std::vector<OrcaLine>& lines,
				const Vec2& velocity)
			{
				double maximum = 0.0;
				for (const OrcaLine& line : lines)
				{
					const double violation = constraintViolation(line, velocity);
					if (!std::isfinite(violation))
					{
						return std::numeric_limits<double>::infinity();
					}
					maximum = std::max(maximum, violation);
				}
				return maximum;
			}

			void solveMinimumViolation(
				const std::vector<OrcaLine>& lines,
				std::size_t begin_line,
				double radius,
				double epsilon,
				Vec2& result)
			{
				double accepted_violation = 0.0;
				for (std::size_t line_index = begin_line;
					line_index < lines.size();
					++line_index)
				{
					if (constraintViolation(lines[line_index], result) <=
						accepted_violation + epsilon)
					{
						continue;
					}

					std::vector<OrcaLine> projected_lines;
					projected_lines.reserve(line_index);
					for (std::size_t previous_index = 0;
						previous_index < line_index;
						++previous_index)
					{
						OrcaLine projected;
						const double denominator = determinant(
							lines[line_index].direction,
							lines[previous_index].direction);

						if (std::fabs(denominator) <= epsilon)
						{
							if (dot(
									lines[line_index].direction,
									lines[previous_index].direction) > 0.0)
							{
								continue;
							}
							projected.point = scale(
								add(
									lines[line_index].point,
									lines[previous_index].point),
								0.5);
						}
						else
						{
							const double parameter = determinant(
								lines[previous_index].direction,
								subtract(
									lines[line_index].point,
									lines[previous_index].point)) /
								denominator;
							projected.point = add(
								lines[line_index].point,
								scale(lines[line_index].direction, parameter));
						}

						projected.direction = normalize(
							subtract(
								lines[previous_index].direction,
								lines[line_index].direction),
							epsilon);
						if (lengthSquared(projected.direction) >
							epsilon * epsilon &&
							isFinite(projected.point))
						{
							projected_lines.push_back(projected);
						}
					}

					const Vec2 previous_result = result;
					Vec2 objective;
					objective.east = -lines[line_index].direction.north;
					objective.north = lines[line_index].direction.east;
					const std::size_t failed_line = solveLinearProgram(
						projected_lines,
						radius,
						objective,
						true,
						epsilon,
						result);
					if (failed_line < projected_lines.size())
					{
						result = previous_result;
					}

					accepted_violation = constraintViolation(
						lines[line_index],
						result);
				}
			}

			double clamp(double value, double minimum, double maximum)
			{
				return std::max(minimum, std::min(maximum, value));
			}

			bool approximatelyEqual(
				const Vec2& lhs,
				const Vec2& rhs,
				double epsilon)
			{
				return lengthSquared(subtract(lhs, rhs)) <= epsilon * epsilon;
			}

			bool tryProgressBiasedSolution(
				const std::vector<OrcaLine>& lines,
				double horizontal_limit,
				const Vec2& preferred,
				const detail::OrcaSolveParameters& parameters,
				Vec2& result)
			{
				const double preferred_speed = length(preferred);
				if (lines.empty() || preferred_speed <= parameters.epsilon ||
					parameters.minimum_progress_ratio <= 0.0 ||
					parameters.symmetry_break_lateral_speed_mps <=
						parameters.epsilon)
				{
					return false;
				}

				const Vec2 preferred_direction = scale(
					preferred,
					1.0 / preferred_speed);
				const double original_forward = dot(
					result,
					preferred_direction);
				if (original_forward + parameters.epsilon >=
					parameters.minimum_progress_ratio * preferred_speed)
				{
					return false;
				}

				// Right is defined in the UAV's task frame, so this preference is
				// deterministic and rotates with preferred velocity rather than with
				// a fixed world axis. The ORCA half-planes remain unchanged.
				Vec2 right_direction;
				right_direction.east = preferred_direction.north;
				right_direction.north = -preferred_direction.east;
				const Vec2 biased_preferred = add(
					preferred,
					scale(
						right_direction,
						parameters.symmetry_break_lateral_speed_mps));
				Vec2 candidate;
				const std::size_t failed_line = solveLinearProgram(
					lines,
					horizontal_limit,
					biased_preferred,
					false,
					parameters.epsilon,
					candidate);
				if (failed_line < lines.size() || !isFinite(candidate))
				{
					return false;
				}

				const double candidate_forward = dot(
					candidate,
					preferred_direction);
				const double original_right = dot(result, right_direction);
				const double candidate_right = dot(candidate, right_direction);
				if (candidate_forward < -parameters.epsilon ||
					candidate_right <= original_right + parameters.epsilon)
				{
					return false;
				}

				result = candidate;
				return true;
			}

			Vec2 deterministicRecoveryVelocity(
				const AvoidancePlanningContext& context,
				const std::vector<detail::OrcaNeighborConstraintInput>& neighbors,
				double horizontal_limit,
				double epsilon)
			{
				Vec2 away_sum;
				for (const detail::OrcaNeighborConstraintInput& input : neighbors)
				{
					if (input.neighbor == nullptr)
					{
						continue;
					}
					const NeighborAvoidanceInput& neighbor = *input.neighbor;

					const Vec2 toward_neighbor =
						relativePosition(context.self_state, neighbor.state);
					if (lengthSquared(toward_neighbor) > epsilon * epsilon &&
						isFinite(toward_neighbor))
					{
						away_sum = add(away_sum, scale(toward_neighbor, -1.0));
					}
					else
					{
						away_sum = add(
							away_sum,
							deterministicSeparationDirection(
								context.self_state.uav_id,
								neighbor.state.uav_id));
					}
				}

				Vec2 direction = normalize(away_sum, epsilon);
				if (lengthSquared(direction) <= epsilon * epsilon)
				{
					direction = normalize(
						scale(fromVelocity(context.preferred_velocity), -1.0),
						epsilon);
				}
				if (lengthSquared(direction) <= epsilon * epsilon)
				{
					direction.east = -1.0;
				}

				return scale(direction, horizontal_limit);
			}
		}

		OrcaPlanner::OrcaPlanner()
			: config_()
		{
		}

		OrcaPlanner::OrcaPlanner(const OrcaConfig& config)
			: config_(config)
		{
		}

		namespace detail
		{
			core::AvoidanceCommand solveOrca(
				const AvoidancePlanningContext& context,
				const OrcaSolveParameters& parameters,
				const std::vector<OrcaNeighborConstraintInput>& neighbors,
				OrcaSolveDiagnostics* diagnostics)
			{
				const OrcaSolveParameters sanitized =
					sanitizeParameters(parameters);
				if (diagnostics != nullptr)
				{
					diagnostics->half_planes.clear();
					diagnostics->fully_feasible = true;
					diagnostics->used_minimum_violation = false;
					diagnostics->used_progress_bias = false;
					diagnostics->max_constraint_violation = 0.0;
					diagnostics->sanitized_epsilon = sanitized.epsilon;
					diagnostics->sanitized_time_horizon_s =
						sanitized.time_horizon_s;
					diagnostics->sanitized_collision_time_step_s =
						sanitized.collision_time_step_s;
					diagnostics->sanitized_max_speed_mps =
						sanitized.max_speed_mps;
					diagnostics->sanitized_combined_radii_m.clear();
				}

				core::AvoidanceCommand command;
				command.uav_id = context.self_state.uav_id;
				command.timestamp_ms = context.now_ms;
				command.active = false;

				const double max_speed = sanitized.max_speed_mps;
				double up = context.preferred_velocity.up_mps;
				if (!std::isfinite(up))
				{
					up = 0.0;
				}
				up = clamp(up, -max_speed, max_speed);
				const double horizontal_limit = std::sqrt(std::max(
					max_speed * max_speed - up * up,
					0.0));
				const Vec2 raw_preferred = fromVelocity(context.preferred_velocity);
				const Vec2 preferred = limitToCircle(raw_preferred, horizontal_limit);

				std::vector<OrcaLine> lines;
				std::vector<OrcaNeighborConstraintInput> valid_neighbors;
				bool has_degenerate_geometry = false;
				for (const OrcaNeighborConstraintInput& input : neighbors)
				{
					if (input.neighbor == nullptr)
					{
						continue;
					}
					OrcaNeighborConstraintInput sanitized_input = input;
					sanitized_input.safety_radius_m =
						sanitizeCombinedSafetyRadius(input.safety_radius_m);
					if (diagnostics != nullptr)
					{
						diagnostics->sanitized_combined_radii_m.push_back(
							sanitized_input.safety_radius_m);
					}
					const OrcaLine line = constructOrcaConstraint(
						context,
						*input.neighbor,
						sanitized_input.safety_radius_m,
						sanitized);
					valid_neighbors.push_back(sanitized_input);
					if (!isFinite(line.point) || !isFinite(line.direction) ||
						lengthSquared(line.direction) <=
							sanitized.epsilon * sanitized.epsilon)
					{
						has_degenerate_geometry = true;
						continue;
					}
					lines.push_back(line);
					if (diagnostics != nullptr)
					{
						OrcaHalfPlane half_plane;
						half_plane.point_east_mps = line.point.east;
						half_plane.point_north_mps = line.point.north;
						half_plane.direction_east = line.direction.east;
						half_plane.direction_north = line.direction.north;
						diagnostics->half_planes.push_back(half_plane);
					}
				}

				Vec2 result = preferred;
				if (!lines.empty())
				{
					const std::size_t failed_line = solveLinearProgram(
						lines,
						horizontal_limit,
						preferred,
						false,
						sanitized.epsilon,
						result);

					if (failed_line < lines.size())
					{
						// The complete intersection is empty. Continue with a
						// deterministic RVO2-style projected LP that minimizes
						// positive half-plane violation inside the speed circle.
						solveMinimumViolation(
							lines,
							failed_line,
							horizontal_limit,
							sanitized.epsilon,
							result);
						if (diagnostics != nullptr)
						{
							diagnostics->used_minimum_violation = true;
						}
					}
					else if (tryProgressBiasedSolution(
							lines,
							horizontal_limit,
							preferred,
							sanitized,
							result))
					{
						if (diagnostics != nullptr)
						{
							diagnostics->used_progress_bias = true;
						}
					}
					command.active = !approximatelyEqual(
						result,
						preferred,
						sanitized.epsilon) ||
						failed_line < lines.size();
				}
				else if (!valid_neighbors.empty())
				{
					// No finite half-plane could be formed from the supplied
					// neighbors. This is the only path that uses geometric
					// deterministic recovery instead of the ORCA LP.
					result = deterministicRecoveryVelocity(
						context,
						valid_neighbors,
						horizontal_limit,
						sanitized.epsilon);
					command.active = true;
				}

				if (!isFinite(result))
				{
					result = Vec2{};
					command.active = !valid_neighbors.empty();
				}

				const double maximum_violation =
					maximumConstraintViolation(lines, result);
				if (diagnostics != nullptr)
				{
					diagnostics->max_constraint_violation = maximum_violation;
					diagnostics->fully_feasible = !has_degenerate_geometry &&
						maximum_violation <= sanitized.epsilon;
				}
				if (has_degenerate_geometry)
				{
					command.active = true;
				}

				command.desired_velocity.east_mps = result.east;
				command.desired_velocity.north_mps = result.north;
				command.desired_velocity.up_mps = up;
				return command;
			}
		}

		core::AvoidanceCommand OrcaPlanner::plan(
			const AvoidancePlanningContext& context)
		{
			detail::OrcaSolveParameters parameters;
			parameters.time_horizon_s = config_.time_horizon_s;
			parameters.collision_time_step_s = config_.collision_time_step_s;
			parameters.max_speed_mps = config_.max_speed_mps;
			parameters.minimum_progress_ratio =
				config_.minimum_progress_ratio;
			parameters.symmetry_break_lateral_speed_mps =
				config_.symmetry_break_lateral_speed_mps;
			parameters.epsilon = config_.epsilon;

			std::vector<detail::OrcaNeighborConstraintInput> neighbors;
			for (const NeighborAvoidanceInput& neighbor : context.neighbors)
			{
				if (!isValidConflictingNeighbor(context, neighbor))
				{
					continue;
				}
				detail::OrcaNeighborConstraintInput input;
				input.neighbor = &neighbor;
				input.safety_radius_m = config_.safety_radius_m;
				neighbors.push_back(input);
			}

			return detail::solveOrca(context, parameters, neighbors);
		}

		const char* OrcaPlanner::name() const
		{
			return "ORCA";
		}

		const OrcaConfig& OrcaPlanner::config() const
		{
			return config_;
		}

	} // namespace avoidance
} // namespace multi_uav
