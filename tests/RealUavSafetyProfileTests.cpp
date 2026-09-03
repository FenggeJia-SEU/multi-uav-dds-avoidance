#include "multi_uav/safety/RealUavSafetyProfile.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{
	namespace avoidance = multi_uav::avoidance;
	namespace core = multi_uav::core;
	namespace detection = multi_uav::detection;
	namespace safety = multi_uav::safety;

	bool check(bool condition, const std::string& message)
	{
		if (!condition)
		{
			std::cerr << "[FAIL] " << message << std::endl;
			return false;
		}
		return true;
	}

	bool near(double actual, double expected)
	{
		return std::fabs(actual - expected) <= 1.0e-9;
	}

	core::UavState makeState(
		core::UavId id,
		double east_m,
		double up_m)
	{
		core::UavState result;
		result.uav_id = id;
		result.timestamp_ms = 1000;
		result.position.east_m = east_m;
		result.position.up_m = up_m;
		return result;
	}

	template <typename Factory>
	bool rejects(
		const safety::RealUavSafetyProfile& profile,
		Factory factory)
	{
		try
		{
			factory(profile);
		}
		catch (const std::invalid_argument&)
		{
			return true;
		}
		return false;
	}

	bool testInitialProfileAndMappings()
	{
		const safety::RealUavSafetyProfile profile =
			safety::makeInitialFlightSafetyProfile();
		const detection::CpaConflictConfig detection_config =
			safety::makeRealUavDetectionConfig(profile);
		const avoidance::OrcaConfig orca_config =
			safety::makeRealUavOrcaConfig(profile);
		const avoidance::DelayAwareOrcaConfig delay_config =
			safety::makeRealUavDelayAwareOrcaConfig(profile);
		const avoidance::VelocityObstacleConfig vo_config =
			safety::makeRealUavVelocityObstacleConfig(
				profile, avoidance::VelocityObstacleMode::VO);
		const avoidance::VelocityObstacleConfig rvo_config =
			safety::makeRealUavVelocityObstacleConfig(
				profile, avoidance::VelocityObstacleMode::RVO);

		bool ok = check(safety::isValidRealUavSafetyProfile(profile),
			"initial-flight profile is valid");
		ok = check(near(profile.minimum_center_separation_m, 1.0) &&
			near(profile.horizontal_alert_threshold_m, 1.5) &&
			near(profile.vertical_alert_threshold_m, 1.0),
			"initial-flight distance values are frozen") && ok;
		ok = check(near(detection_config.horizontal_threshold_m, 1.5) &&
			near(detection_config.vertical_threshold_m, 1.0),
			"profile maps to the CPA warning cylinder") && ok;
		ok = check(near(orca_config.safety_radius_m, 1.0),
			"profile maps to the combined ORCA radius") && ok;
		ok = check(near(delay_config.base_safety_radius_m, 1.0) &&
			near(delay_config.minimum_effective_radius_m, 1.0),
			"Delay-aware ORCA cannot shrink below one metre") && ok;
		ok = check(near(vo_config.safety_radius_m, 1.0) &&
			vo_config.mode == avoidance::VelocityObstacleMode::VO &&
			near(rvo_config.safety_radius_m, 1.0) &&
			rvo_config.mode == avoidance::VelocityObstacleMode::RVO,
			"profile maps to VO and RVO") && ok;
		ok = check(
			near(detection_config.lookahead_time_s,
				detection::CpaConflictConfig().lookahead_time_s) &&
			near(orca_config.time_horizon_s,
				avoidance::OrcaConfig().time_horizon_s) &&
			near(delay_config.k_state_age_mps,
				avoidance::DelayAwareOrcaConfig().k_state_age_mps) &&
			vo_config.candidate_angle_samples ==
				avoidance::VelocityObstacleConfig().candidate_angle_samples,
			"mapping preserves non-distance algorithm defaults") && ok;
		return ok;
	}

	bool testAlgorithmDefaultsRemainUnchanged()
	{
		return check(
			near(avoidance::OrcaConfig().safety_radius_m, 3.0) &&
			near(avoidance::DelayAwareOrcaConfig().base_safety_radius_m, 3.0) &&
			near(avoidance::DelayAwareOrcaConfig().minimum_effective_radius_m,
				0.5) &&
			near(avoidance::VelocityObstacleConfig().safety_radius_m, 3.0) &&
			near(detection::CpaConflictConfig().horizontal_threshold_m, 20.0) &&
			near(detection::CpaConflictConfig().vertical_threshold_m, 10.0),
			"simulation and comparison defaults remain unchanged");
	}

	bool testCpaBoundaries()
	{
		const detection::CpaConflictConfig config =
			safety::makeRealUavDetectionConfig(
				safety::makeInitialFlightSafetyProfile());
		detection::CpaConflictDetector detector(config);
		const core::UavState self = makeState(1, 0.0, 0.0);

		bool ok = check(
			detector.detect(self, makeState(2, 1.5, 1.0)).conflict,
			"CPA includes exact horizontal and vertical boundaries");
		ok = check(!detector.detect(
			self, makeState(2, 1.5001, 1.0)).conflict,
			"CPA excludes horizontal separation above 1.5 m") && ok;
		ok = check(!detector.detect(
			self, makeState(2, 1.0, 1.0001)).conflict,
			"CPA excludes vertical separation above 1.0 m") && ok;
		return ok;
	}

	bool testDelayAwareFloor()
	{
		const avoidance::DelayAwareOrcaConfig config =
			safety::makeRealUavDelayAwareOrcaConfig(
				safety::makeInitialFlightSafetyProfile());
		avoidance::DelayAwareOrcaPlanner planner(config);
		avoidance::CommunicationQuality quality;
		quality.available = true;
		return check(
			planner.effectiveSafetyRadius(0.0, quality) >= 1.0,
			"effective Delay-aware ORCA radius respects the hard floor");
	}

	bool testUnsafeProfilesRejected()
	{
		const safety::RealUavSafetyProfile initial =
			safety::makeInitialFlightSafetyProfile();
		bool ok = true;

		safety::RealUavSafetyProfile value = initial;
		value.minimum_center_separation_m = 0.999;
		ok = check(!safety::isValidRealUavSafetyProfile(value) &&
			rejects(value, [](const safety::RealUavSafetyProfile& profile)
			{
				safety::makeRealUavOrcaConfig(profile);
			}), "sub-metre planning distance is rejected") && ok;

		value = initial;
		value.horizontal_alert_threshold_m = 1.499;
		ok = check(!safety::isValidRealUavSafetyProfile(value),
			"horizontal alert below 1.5 m is rejected") && ok;

		value = initial;
		value.vertical_alert_threshold_m = 0.999;
		ok = check(!safety::isValidRealUavSafetyProfile(value),
			"vertical alert below 1.0 m is rejected") && ok;

		value = initial;
		value.minimum_center_separation_m = 2.0;
		ok = check(!safety::isValidRealUavSafetyProfile(value),
			"alert thresholds must cover a widened planning distance") && ok;

		value = initial;
		value.vertical_alert_threshold_m =
			std::numeric_limits<double>::quiet_NaN();
		ok = check(!safety::isValidRealUavSafetyProfile(value) &&
			rejects(value, [](const safety::RealUavSafetyProfile& profile)
			{
				safety::makeRealUavDetectionConfig(profile);
			}), "non-finite profile is rejected") && ok;

		return ok;
	}
}

int main()
{
	bool ok = true;
	ok = testInitialProfileAndMappings() && ok;
	ok = testAlgorithmDefaultsRemainUnchanged() && ok;
	ok = testCpaBoundaries() && ok;
	ok = testDelayAwareFloor() && ok;
	ok = testUnsafeProfilesRejected() && ok;

	if (!ok)
	{
		return 1;
	}

	std::cout << "All real-UAV safety profile checks passed." << std::endl;
	return 0;
}
