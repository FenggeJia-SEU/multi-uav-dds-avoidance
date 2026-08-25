#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "multi_uav/detection/CpaConflictDetector.hpp"
#include "multi_uav/detection/UavStateCache.hpp"

using multi_uav::core::TimestampMs;
using multi_uav::core::UavId;
using multi_uav::core::UavState;
using multi_uav::detection::CpaConflictConfig;
using multi_uav::detection::CpaConflictDetector;
using multi_uav::detection::StateUpdateStatus;
using multi_uav::detection::UavStateCache;

namespace
{

	UavState makeState(
		UavId uav_id,
		TimestampMs timestamp_ms,
		double east_m,
		double east_mps
	)
	{
		UavState state;

		state.uav_id = uav_id;
		state.timestamp_ms = timestamp_ms;

		state.position.east_m = east_m;
		state.position.north_m = 0.0;
		state.position.up_m = 100.0;

		state.velocity.east_mps = east_mps;
		state.velocity.north_mps = 0.0;
		state.velocity.up_mps = 0.0;

		return state;
	}

	bool nearlyEqual(
		double first,
		double second,
		double tolerance = 1.0e-9
	)
	{
		return std::abs(first - second) <= tolerance;
	}

	template<typename Callable>
	bool throwsInvalidArgument(Callable callable)
	{
		try
		{
			callable();
		}
		catch (const std::invalid_argument&)
		{
			return true;
		}
		catch (...)
		{
			return false;
		}

		return false;
	}

	bool checkCase(
		const char* case_name,
		bool passed,
		int& passed_count
	)
	{
		std::cout
			<< (passed ? "[PASS] " : "[FAIL] ")
			<< case_name
			<< std::endl;

		if (passed)
		{
			++passed_count;
		}

		return passed;
	}

} // namespace

int main()
{
	bool all_passed = true;
	int passed_count = 0;

	/*
	 * 场景1：负数预测窗口属于非法配置。
	 */
	{
		CpaConflictConfig config;
		config.lookahead_time_s = -1.0;

		const bool passed =
			throwsInvalidArgument(
				[&config]()
		{
			CpaConflictDetector detector(
				config
			);
		}
		);

		all_passed =
			checkCase(
				"Negative lookahead is rejected",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景2：NaN阈值属于非法配置。
	 */
	{
		CpaConflictConfig config;

		config.horizontal_threshold_m =
			std::numeric_limits<double>::
			quiet_NaN();

		const bool passed =
			throwsInvalidArgument(
				[&config]()
		{
			CpaConflictDetector detector(
				config
			);
		}
		);

		all_passed =
			checkCase(
				"NaN configuration is rejected",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景3：负数相对速度epsilon属于非法配置。
	 */
	{
		CpaConflictConfig config;
		config.relative_speed_epsilon = -0.1;

		const bool passed =
			throwsInvalidArgument(
				[&config]()
		{
			CpaConflictDetector detector(
				config
			);
		}
		);

		all_passed =
			checkCase(
				"Negative speed epsilon is rejected",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景4：缓存拒绝包含NaN的位置状态。
	 */
	{
		UavStateCache cache;

		UavState invalid_state =
			makeState(1, 1000, 0.0, 10.0);

		invalid_state.position.east_m =
			std::numeric_limits<double>::
			quiet_NaN();

		const StateUpdateStatus status =
			cache.update(invalid_state);

		const bool passed =
			status ==
			StateUpdateStatus::InvalidState &&
			cache.size() == 0;

		all_passed =
			checkCase(
				"Cache rejects NaN state",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景5：检测器拒绝包含无穷速度的状态。
	 */
	{
		CpaConflictDetector detector;

		const UavState self =
			makeState(1, 1000, 0.0, 10.0);

		UavState peer =
			makeState(2, 1000, 200.0, -10.0);

		peer.velocity.east_mps =
			std::numeric_limits<double>::
			infinity();

		const bool passed =
			throwsInvalidArgument(
				[&detector, &self, &peer]()
		{
			detector.detect(
				self,
				peer
			);
		}
		);

		all_passed =
			checkCase(
				"Detector rejects infinite velocity",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景6：同一无人机不能与自身执行CPA检测。
	 */
	{
		CpaConflictDetector detector;

		const UavState self =
			makeState(1, 1000, 0.0, 10.0);

		const UavState peer =
			makeState(1, 1000, 200.0, -10.0);

		const bool passed =
			throwsInvalidArgument(
				[&detector, &self, &peer]()
		{
			detector.detect(
				self,
				peer
			);
		}
		);

		all_passed =
			checkCase(
				"Same UAV ID is rejected",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景7：epsilon按照速度而不是速度平方解释。
	 *
	 * 相对速度为0.2米每秒，epsilon为0.1米每秒，
	 * 因此不能被误判为相对静止。
	 */
	{
		CpaConflictConfig config;

		config.lookahead_time_s = 200.0;
		config.horizontal_threshold_m = 1.0;
		config.relative_speed_epsilon = 0.1;

		CpaConflictDetector detector(config);

		const UavState self =
			makeState(1, 1000, 0.0, 0.0);

		const UavState peer =
			makeState(2, 1000, 20.0, -0.2);

		const multi_uav::core::ConflictResult result =
			detector.detect(self, peer);

		const bool passed =
			result.conflict &&
			nearlyEqual(result.tcpa_s, 100.0) &&
			nearlyEqual(
				result.horizontal_separation_m,
				0.0
			);

		all_passed =
			checkCase(
				"Speed epsilon uses consistent units",
				passed,
				passed_count
			) &&
			all_passed;
	}

	if (all_passed)
	{
		std::cout
			<< "All "
			<< passed_count
			<< " detection robustness tests passed."
			<< std::endl;

		return 0;
	}

	std::cerr
		<< "One or more detection robustness tests failed."
		<< std::endl;

	return 1;
}