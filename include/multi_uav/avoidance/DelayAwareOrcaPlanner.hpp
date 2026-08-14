#pragma once

#include <vector>

#include "multi_uav/avoidance/IAvoidancePlanner.hpp"

namespace multi_uav
{
	namespace avoidance
	{

		/**
		 * @brief Communication freshness and quality bound to one neighbor state.
		 *
		 * This avoidance-local type is intended to receive mapped SYSTEM_STATUS
		 * information later; it has no dependency on DDS or transport types.
		 */
		struct CommunicationQuality
		{
			double state_age_s = 0.0;
			double packet_loss_ratio = 0.0;
			bool stale = false;
		};

		struct DelayAwareNeighborInput
		{
			NeighborAvoidanceInput avoidance;
			CommunicationQuality communication;
		};

		struct DelayAwarePlanningContext
		{
			core::UavState self_state;
			core::Velocity3D preferred_velocity;
			std::vector<DelayAwareNeighborInput> neighbors;
			core::TimestampMs now_ms = 0;
		};

		/**
		 * @brief Baseline parameters for communication-aware ORCA.
		 *
		 * The defaults are initial engineering values, not final experiment
		 * parameters. collision_time_step_s remains an overlap-recovery value and
		 * must not be interpreted as StateAge or DDS transport delay.
		 */
		struct DelayAwareOrcaConfig
		{
			double base_safety_radius_m = 3.0;
			double time_horizon_s = 8.0;
			double collision_time_step_s = 0.1;
			double max_speed_mps = 8.0;

			double k_velocity_s = 0.25;
			double k_state_age_mps = 1.0;
			double k_loss_m = 2.0;
			double stale_margin_m = 2.0;

			double max_velocity_margin_m = 3.0;
			double max_age_margin_m = 4.0;
			double max_loss_margin_m = 2.0;
			double max_stale_margin_m = 2.0;

			double minimum_effective_radius_m = 0.5;
			double maximum_effective_radius_m = 12.0;
			double epsilon = 1.0e-6;
		};

		class DelayAwareOrcaPlanner : public IAvoidancePlanner
		{
		public:
			DelayAwareOrcaPlanner();
			explicit DelayAwareOrcaPlanner(
				const DelayAwareOrcaConfig& config);

			core::AvoidanceCommand plan(
				const AvoidancePlanningContext& context) override;

			core::AvoidanceCommand planWithCommunication(
				const DelayAwarePlanningContext& context);

			const char* name() const override;

			const DelayAwareOrcaConfig& config() const;

			double effectiveSafetyRadius(
				double relative_speed_mps,
				const CommunicationQuality& communication) const;

		private:
			DelayAwareOrcaConfig config_;
		};

	} // namespace avoidance
} // namespace multi_uav
