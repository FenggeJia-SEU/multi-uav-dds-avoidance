#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

#include "multi_uav/detection/ConflictDetectionService.hpp"

using multi_uav::core::ConflictResult;
using multi_uav::core::TimestampMs;
using multi_uav::core::UavId;
using multi_uav::core::UavState;
using multi_uav::detection::ConflictDetectionReport;
using multi_uav::detection::ConflictDetectionService;
using multi_uav::detection::CpaConflictDetector;
using multi_uav::detection::StateReadStatus;
using multi_uav::detection::UavStateCache;
using multi_uav::detection::UavStateCacheConfig;

namespace
{

	/**
	 * @brief 非对称通信延迟组合。
	 */
	struct DelayPair
	{
		TimestampMs self_delay_ms;
		TimestampMs peer_delay_ms;
	};

	/**
	 * @brief 创建延迟实验使用的无人机状态。
	 */
	UavState makeState(
		UavId uav_id,
		TimestampMs timestamp_ms,
		double east_m,
		double north_m,
		double east_mps,
		double north_mps
	)
	{
		UavState state;

		state.uav_id = uav_id;
		state.timestamp_ms = timestamp_ms;

		state.position.east_m = east_m;
		state.position.north_m = north_m;
		state.position.up_m = 100.0;

		state.velocity.east_mps = east_mps;
		state.velocity.north_mps = north_mps;
		state.velocity.up_mps = 0.0;

		return state;
	}

	/**
	 * @brief 判断两个浮点数是否近似相等。
	 */
	bool nearlyEqual(
		double first,
		double second,
		double tolerance = 1.0e-6
	)
	{
		return std::abs(first - second) <= tolerance;
	}

	/**
	 * @brief 输出单个测试场景结果。
	 */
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
	const TimestampMs now_ms = 10000;
	const double expected_tcpa_s = 10.0;

	CpaConflictDetector raw_detector;
	ConflictDetectionService compensated_service;

	bool all_passed = true;
	int passed_count = 0;

	/*
	 * 实验1：两架无人机正面相向飞行。
	 *
	 * 在now_ms时刻：
	 * - 本机真实位置为0米，速度为+10米每秒；
	 * - 对方真实位置为200米，速度为-10米每秒；
	 * - 正确TCPA为10秒。
	 *
	 * 两架无人机使用相同延迟时，未补偿算法会把过去位置
	 * 直接当作当前位置，使TCPA误差等于通信延迟。
	 */
	const std::vector<TimestampMs> symmetric_delays_ms =
	{
			0,
			100,
			300,
			500,
			800,
			1000,
			1001
	};

	bool symmetric_compensation_valid = true;
	bool maximum_age_boundary_valid = false;
	bool stale_boundary_valid = false;

	std::cout
		<< "===== Symmetric head-on delay evaluation ====="
		<< std::endl;

	std::cout
		<< "DelayMs"
		<< '\t'
		<< "RawTCPA"
		<< '\t'
		<< "CompTCPA"
		<< '\t'
		<< "RawError"
		<< '\t'
		<< "CompError"
		<< '\t'
		<< "Status"
		<< std::endl;

	for (const TimestampMs delay_ms :
	symmetric_delays_ms)
	{
		const double delay_s =
			static_cast<double>(delay_ms) /
			1000.0;

		/*
		 * 根据恒速模型还原延迟时刻的位置。
		 *
		 * 本机向东飞行，因此过去位置位于当前位置西侧；
		 * 对方向西飞行，因此过去位置位于当前位置东侧。
		 */
		const UavState delayed_self =
			makeState(
				1,
				now_ms - delay_ms,
				-10.0 * delay_s,
				0.0,
				10.0,
				0.0
			);

		const UavState delayed_peer =
			makeState(
				2,
				now_ms - delay_ms,
				200.0 + 10.0 * delay_s,
				0.0,
				-10.0,
				0.0
			);

		/*
		 * 未补偿结果：直接忽略状态来源时间，
		 * 使用过去位置执行CPA检测。
		 */
		const ConflictResult raw_result =
			raw_detector.detect(
				delayed_self,
				delayed_peer
			);

		UavStateCacheConfig cache_config;
		cache_config.max_state_age_ms = 1000;

		UavStateCache cache(cache_config);

		cache.update(delayed_self);
		cache.update(delayed_peer);

		/*
		 * 补偿结果：ConflictDetectionService先把两条状态
		 * 投影到now_ms，再执行CPA检测。
		 */
		const ConflictDetectionReport report =
			compensated_service.detectAll(
				cache,
				1,
				now_ms
			);

		const double expected_raw_tcpa_s =
			expected_tcpa_s + delay_s;

		const double raw_error_s =
			std::abs(
				raw_result.tcpa_s -
				expected_tcpa_s
			);

		std::cout
			<< delay_ms
			<< '\t'
			<< std::fixed
			<< std::setprecision(3)
			<< raw_result.tcpa_s
			<< '\t';

		if (delay_ms <= 1000)
		{
			const bool has_compensated_result =
				report.self_state_status ==
				StateReadStatus::Fresh &&
				report.peer_evaluations.size() == 1;

			double compensated_tcpa_s = -1.0;

			if (has_compensated_result)
			{
				compensated_tcpa_s =
					report.peer_evaluations.front().
					conflict_result.tcpa_s;
			}

			const double compensated_error_s =
				std::abs(
					compensated_tcpa_s -
					expected_tcpa_s
				);

			symmetric_compensation_valid =
				symmetric_compensation_valid &&
				has_compensated_result &&
				nearlyEqual(
					raw_result.tcpa_s,
					expected_raw_tcpa_s
				) &&
				nearlyEqual(
					compensated_tcpa_s,
					expected_tcpa_s
				) &&
				nearlyEqual(
					compensated_error_s,
					0.0
				);

			if (delay_ms == 1000)
			{
				maximum_age_boundary_valid =
					has_compensated_result &&
					nearlyEqual(
						compensated_tcpa_s,
						expected_tcpa_s
					);
			}

			std::cout
				<< compensated_tcpa_s
				<< '\t'
				<< raw_error_s
				<< '\t'
				<< compensated_error_s
				<< '\t'
				<< "Fresh"
				<< std::endl;
		}
		else
		{
			stale_boundary_valid =
				report.self_state_status ==
				StateReadStatus::Stale &&
				report.peer_evaluations.empty();

			std::cout
				<< "N/A"
				<< '\t'
				<< raw_error_s
				<< '\t'
				<< "N/A"
				<< '\t'
				<< "Stale"
				<< std::endl;
		}
	}

	all_passed =
		checkCase(
			"Symmetric delay compensation removes TCPA error",
			symmetric_compensation_valid,
			passed_count
		) &&
		all_passed;

	all_passed =
		checkCase(
			"Maximum state age boundary remains Fresh",
			maximum_age_boundary_valid,
			passed_count
		) &&
		all_passed;

	all_passed =
		checkCase(
			"State older than maximum age becomes Stale",
			stale_boundary_valid,
			passed_count
		) &&
		all_passed;

	/*
	 * 实验2：两架无人机交叉飞行，且通信延迟不同。
	 *
	 * 在now_ms时刻：
	 * - 本机位于(0, 0)，向东飞行；
	 * - 对方位于(100, -100)，向北飞行；
	 * - 两机将在10秒后同时到达(100, 0)；
	 * - 正确TCPA和DCPA分别为10秒和0米。
	 *
	 * 非对称延迟会让两条状态来自不同历史时刻，
	 * 未补偿算法不仅产生TCPA误差，还会产生虚假的DCPA。
	 */
	const std::vector<DelayPair> asymmetric_delays =
	{
			{ 0, 800 },
			{ 800, 0 },
			{ 300, 900 }
	};

	bool asymmetric_compensation_valid = true;

	std::cout
		<< std::endl
		<< "===== Asymmetric crossing delay evaluation ====="
		<< std::endl;

	std::cout
		<< "SelfDelay"
		<< '\t'
		<< "PeerDelay"
		<< '\t'
		<< "RawTCPA"
		<< '\t'
		<< "CompTCPA"
		<< '\t'
		<< "RawDCPA"
		<< '\t'
		<< "CompDCPA"
		<< std::endl;

	for (const DelayPair& delay_pair :
		asymmetric_delays)
	{
		const double self_delay_s =
			static_cast<double>(
				delay_pair.self_delay_ms
				) /
			1000.0;

		const double peer_delay_s =
			static_cast<double>(
				delay_pair.peer_delay_ms
				) /
			1000.0;

		const UavState delayed_self =
			makeState(
				1,
				now_ms -
				delay_pair.self_delay_ms,
				-10.0 * self_delay_s,
				0.0,
				10.0,
				0.0
			);

		const UavState delayed_peer =
			makeState(
				2,
				now_ms -
				delay_pair.peer_delay_ms,
				100.0,
				-100.0 -
				10.0 * peer_delay_s,
				0.0,
				10.0
			);

		const ConflictResult raw_result =
			raw_detector.detect(
				delayed_self,
				delayed_peer
			);

		UavStateCacheConfig cache_config;
		cache_config.max_state_age_ms = 1000;

		UavStateCache cache(cache_config);

		cache.update(delayed_self);
		cache.update(delayed_peer);

		const ConflictDetectionReport report =
			compensated_service.detectAll(
				cache,
				1,
				now_ms
			);

		const bool has_compensated_result =
			report.self_state_status ==
			StateReadStatus::Fresh &&
			report.peer_evaluations.size() == 1;

		double compensated_tcpa_s = -1.0;
		double compensated_dcpa_m = -1.0;

		if (has_compensated_result)
		{
			compensated_tcpa_s =
				report.peer_evaluations.front().
				conflict_result.tcpa_s;

			compensated_dcpa_m =
				report.peer_evaluations.front().
				conflict_result.dcpa_3d_m;
		}

		/*
		 * 非零且不相等的延迟应使原始结果产生误差，
		 * 而补偿结果应恢复到TCPA=10秒、DCPA=0米。
		 */
		asymmetric_compensation_valid =
			asymmetric_compensation_valid &&
			has_compensated_result &&
			raw_result.tcpa_s >
			expected_tcpa_s &&
			raw_result.dcpa_3d_m > 0.0 &&
			nearlyEqual(
				compensated_tcpa_s,
				expected_tcpa_s
			) &&
			nearlyEqual(
				compensated_dcpa_m,
				0.0
			);

		std::cout
			<< delay_pair.self_delay_ms
			<< '\t'
			<< delay_pair.peer_delay_ms
			<< '\t'
			<< raw_result.tcpa_s
			<< '\t'
			<< compensated_tcpa_s
			<< '\t'
			<< raw_result.dcpa_3d_m
			<< '\t'
			<< compensated_dcpa_m
			<< std::endl;
	}

	all_passed =
		checkCase(
			"Asymmetric compensation removes TCPA and DCPA error",
			asymmetric_compensation_valid,
			passed_count
		) &&
		all_passed;

	if (all_passed)
	{
		std::cout
			<< "All "
			<< passed_count
			<< " delay compensation evaluation tests passed."
			<< std::endl;

		return 0;
	}

	std::cerr
		<< "One or more delay compensation evaluation tests failed."
		<< std::endl;

	return 1;
}