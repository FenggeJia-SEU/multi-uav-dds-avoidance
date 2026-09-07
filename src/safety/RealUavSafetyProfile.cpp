#include "multi_uav/safety/RealUavSafetyProfile.hpp"

#include <cmath>
#include <stdexcept>

namespace multi_uav
{
	namespace safety
	{
		namespace
		{
			const double kMinimumCenterSeparationM = 1.0;
			const double kMinimumHorizontalAlertThresholdM = 1.5;
			const double kMinimumVerticalAlertThresholdM = 1.0;

			void requireValid(const RealUavSafetyProfile& profile)
			{
				if (!isValidRealUavSafetyProfile(profile))
				{
					throw std::invalid_argument(
						"real-UAV safety profile violates the reviewed "
						"initial-flight distance floors");
				}
			}
		}

		double minimumRealFlightCenterSeparationM()
		{
			return kMinimumCenterSeparationM;
		}

		double minimumRealFlightHorizontalAlertThresholdM()
		{
			return kMinimumHorizontalAlertThresholdM;
		}

		double minimumRealFlightVerticalAlertThresholdM()
		{
			return kMinimumVerticalAlertThresholdM;
		}

		RealUavSafetyProfile makeInitialFlightSafetyProfile()
		{
			return RealUavSafetyProfile();
		}

		bool isValidRealUavSafetyProfile(
			const RealUavSafetyProfile& profile)
		{
			return
				std::isfinite(profile.minimum_center_separation_m) &&
				std::isfinite(profile.horizontal_alert_threshold_m) &&
				std::isfinite(profile.vertical_alert_threshold_m) &&
				profile.minimum_center_separation_m >=
					kMinimumCenterSeparationM &&
				profile.horizontal_alert_threshold_m >=
					kMinimumHorizontalAlertThresholdM &&
				profile.vertical_alert_threshold_m >=
					kMinimumVerticalAlertThresholdM &&
				profile.horizontal_alert_threshold_m >=
					profile.minimum_center_separation_m &&
				profile.vertical_alert_threshold_m >=
					profile.minimum_center_separation_m;
		}

		detection::CpaConflictConfig makeRealUavDetectionConfig(
			const RealUavSafetyProfile& profile)
		{
			requireValid(profile);
			detection::CpaConflictConfig config;
			config.horizontal_threshold_m =
				profile.horizontal_alert_threshold_m;
			config.vertical_threshold_m =
				profile.vertical_alert_threshold_m;
			return config;
		}

		avoidance::OrcaConfig makeRealUavOrcaConfig(
			const RealUavSafetyProfile& profile)
		{
			requireValid(profile);
			avoidance::OrcaConfig config;
			config.safety_radius_m = profile.minimum_center_separation_m;
			return config;
		}

		avoidance::DelayAwareOrcaConfig makeRealUavDelayAwareOrcaConfig(
			const RealUavSafetyProfile& profile)
		{
			requireValid(profile);
			avoidance::DelayAwareOrcaConfig config;
			config.base_safety_radius_m =
				profile.minimum_center_separation_m;
			config.minimum_effective_radius_m =
				profile.minimum_center_separation_m;
			return config;
		}

		avoidance::VelocityObstacleConfig makeRealUavVelocityObstacleConfig(
			const RealUavSafetyProfile& profile,
			avoidance::VelocityObstacleMode mode)
		{
			requireValid(profile);
			avoidance::VelocityObstacleConfig config;
			config.mode = mode;
			config.safety_radius_m = profile.minimum_center_separation_m;
			return config;
		}

	} // namespace safety
} // namespace multi_uav
