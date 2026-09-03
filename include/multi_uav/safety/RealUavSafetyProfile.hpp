#pragma once

#include "multi_uav/avoidance/DelayAwareOrcaPlanner.hpp"
#include "multi_uav/avoidance/OrcaPlanner.hpp"
#include "multi_uav/avoidance/VelocityObstaclePlanner.hpp"
#include "multi_uav/detection/CpaConflictDetector.hpp"

namespace multi_uav
{
	namespace safety
	{
		/**
		 * @brief Reviewed safety envelope for initial real-aircraft tests.
		 *
		 * Every separation is measured between the two UAV reference-point
		 * centres. The planning distance is therefore a combined pair distance,
		 * not a per-aircraft radius that should be applied twice.
		 */
		struct RealUavSafetyProfile
		{
			double minimum_center_separation_m = 1.0;
			double horizontal_alert_threshold_m = 1.5;
			double vertical_alert_threshold_m = 1.0;
		};

		double minimumRealFlightCenterSeparationM();
		double minimumRealFlightHorizontalAlertThresholdM();
		double minimumRealFlightVerticalAlertThresholdM();

		RealUavSafetyProfile makeInitialFlightSafetyProfile();

		bool isValidRealUavSafetyProfile(
			const RealUavSafetyProfile& profile);

		/**
		 * @brief Map a validated profile into supported detector/planner configs.
		 *
		 * Each factory starts from the algorithm's existing default config and
		 * overrides safety-envelope fields only. Timing, speed, sampling and
		 * communication-inflation defaults therefore remain reproducible.
		 * Invalid profiles throw std::invalid_argument.
		 */
		detection::CpaConflictConfig makeRealUavDetectionConfig(
			const RealUavSafetyProfile& profile);

		avoidance::OrcaConfig makeRealUavOrcaConfig(
			const RealUavSafetyProfile& profile);

		avoidance::DelayAwareOrcaConfig makeRealUavDelayAwareOrcaConfig(
			const RealUavSafetyProfile& profile);

		avoidance::VelocityObstacleConfig makeRealUavVelocityObstacleConfig(
			const RealUavSafetyProfile& profile,
			avoidance::VelocityObstacleMode mode);

	} // namespace safety
} // namespace multi_uav
