#pragma once

#include "multi_uav/avoidance/IAvoidancePlanner.hpp"

namespace multi_uav
{
	namespace avoidance
	{

		enum class VelocityObstacleMode
		{
			VO,
			RVO
		};

		/**
		 * @brief Baseline VO/RVO parameters local to the avoidance module.
		 *
		 * These defaults are deterministic baseline values only. They are not
		 * final experiment parameters.
		 */
		struct VelocityObstacleConfig
		{
			VelocityObstacleMode mode = VelocityObstacleMode::VO;
			double safety_radius_m = 3.0;
			double time_horizon_s = 8.0;
			double max_speed_mps = 8.0;
			int candidate_speed_samples = 8;
			int candidate_angle_samples = 32;
			double epsilon = 1.0e-6;
		};

		/**
		 * @brief Deterministic Velocity Obstacle / Reciprocal Velocity Obstacle baseline.
		 *
		 * The planner samples candidate velocities and selects the safe candidate
		 * nearest to the task preferred velocity.
		 */
		class VelocityObstaclePlanner : public IAvoidancePlanner
		{
		public:
			VelocityObstaclePlanner();
			explicit VelocityObstaclePlanner(
				const VelocityObstacleConfig& config);

			core::AvoidanceCommand plan(
				const AvoidancePlanningContext& context) override;

			const char* name() const override;

			const VelocityObstacleConfig& config() const;

		private:
			VelocityObstacleConfig config_;
		};

	} // namespace avoidance
} // namespace multi_uav
