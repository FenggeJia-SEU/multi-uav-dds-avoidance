#include <iostream>
#include <cmath>
#include "multi_uav/detection/ConflictDetectionService.hpp"

using multi_uav::core::UavState;
using multi_uav::detection::ConflictDetectionReport;
using multi_uav::detection::ConflictDetectionService;
using multi_uav::detection::StateReadStatus;
using multi_uav::detection::UavStateCache;
using multi_uav::detection::UavStateCacheConfig;

namespace
{

	/**
	 * @brief 创建批量检测测试所需的无人机状态。
	 */
	UavState makeState(
		unsigned int uav_id,
		unsigned long long timestamp_ms,
		double east_m,
		double north_m,
		double up_m,
		double east_mps,
		double north_mps,
		double up_mps
	)
	{
		UavState state;

		state.uav_id = uav_id;
		state.timestamp_ms = timestamp_ms;

		state.position.east_m = east_m;
		state.position.north_m = north_m;
		state.position.up_m = up_m;

		state.velocity.east_mps = east_mps;
		state.velocity.north_mps = north_mps;
		state.velocity.up_mps = up_mps;

		return state;
	}

	/**
     * @brief 判断两个浮点数是否近似相等。
     */
	bool nearlyEqual(
		double first,
		double second,
		double tolerance = 1.0e-9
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
	ConflictDetectionService service;

	bool all_passed = true;
	int passed_count = 0;

	/*
	 * 场景1：缓存中不存在本机状态。
	 * 没有计算基准，因此不能生成任何检测结果。
	 */
	{
		UavStateCache cache;

		const ConflictDetectionReport report =
			service.detectAll(cache, 1, 1000);

		const bool passed =
			report.self_state_status ==
			StateReadStatus::NotFound &&
			report.peer_evaluations.empty();

		all_passed =
			checkCase(
				"Missing self state stops detection",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景2：本机状态已经过期。
	 * 即使缓存中存在其他无人机，也不能继续计算。
	 */
	{
		UavStateCacheConfig cache_config;
		cache_config.max_state_age_ms = 1000;

		UavStateCache cache(cache_config);

		cache.update(
			makeState(
				1, 0,
				0.0, 0.0, 100.0,
				10.0, 0.0, 0.0
			)
		);

		cache.update(
			makeState(
				2, 2000,
				200.0, 0.0, 100.0,
				-10.0, 0.0, 0.0
			)
		);

		const ConflictDetectionReport report =
			service.detectAll(cache, 1, 2000);

		const bool passed =
			report.self_state_status ==
			StateReadStatus::Stale &&
			report.peer_evaluations.empty();

		all_passed =
			checkCase(
				"Stale self state stops detection",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景3：本机和对方状态均为Fresh，
	 * 两架无人机相向飞行并发生正面冲突。
	 */
	{
		UavStateCache cache;

		cache.update(
			makeState(
				1, 1000,
				0.0, 0.0, 100.0,
				10.0, 0.0, 0.0
			)
		);

		cache.update(
			makeState(
				2, 1000,
				200.0, 0.0, 100.0,
				-10.0, 0.0, 0.0
			)
		);

		const ConflictDetectionReport report =
			service.detectAll(cache, 1, 1000);

		const bool passed =
			report.evaluation_timestamp_ms == 1000 &&
			report.self_state_status ==
			StateReadStatus::Fresh &&
			report.has_aligned_self_state &&
			report.peer_evaluations.size() == 1 &&
			report.peer_evaluations.front().
			conflict_result.self_id == 1 &&
			report.peer_evaluations.front().
			conflict_result.peer_id == 2 &&
			report.peer_evaluations.front().
			conflict_result.conflict;

		all_passed =
			checkCase(
				"Fresh head-on peer produces conflict",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景4：以乱序方式写入多个无人机。
	 * 检测结果仍应按照peer_id升序返回。
	 */
	{
		UavStateCache cache;

		cache.update(
			makeState(
				3, 1000,
				0.0, 100.0, 100.0,
				10.0, 0.0, 0.0
			)
		);

		cache.update(
			makeState(
				2, 1000,
				200.0, 0.0, 100.0,
				-10.0, 0.0, 0.0
			)
		);

		cache.update(
			makeState(
				1, 1000,
				0.0, 0.0, 100.0,
				10.0, 0.0, 0.0
			)
		);

		const ConflictDetectionReport report =
			service.detectAll(cache, 1, 1000);

		const bool passed =
			report.peer_evaluations.size() == 2 &&
			report.peer_evaluations[0].
			conflict_result.peer_id == 2 &&
			report.peer_evaluations[1].
			conflict_result.peer_id == 3 &&
			report.peer_evaluations[0].
			conflict_result.conflict &&
			!report.peer_evaluations[1].
			conflict_result.conflict;

		all_passed =
			checkCase(
				"Multiple peers use stable ID order",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景5：同一检测周期中同时存在Fresh、Stale
	 * 和未来时间戳状态。
	 */
	{
		UavStateCacheConfig cache_config;
		cache_config.max_state_age_ms = 1000;

		UavStateCache cache(cache_config);

		cache.update(
			makeState(
				1, 2000,
				0.0, 0.0, 100.0,
				10.0, 0.0, 0.0
			)
		);

		// 状态年龄为1001毫秒，应判定为Stale。
		cache.update(
			makeState(
				2, 999,
				200.0, 0.0, 100.0,
				-10.0, 0.0, 0.0
			)
		);

		// 时间戳晚于当前时间，应被单独记录。
		cache.update(
			makeState(
				3, 2001,
				200.0, 0.0, 100.0,
				-10.0, 0.0, 0.0
			)
		);

		// 唯一可以进入CPA检测的对方状态。
		cache.update(
			makeState(
				4, 2000,
				0.0, 100.0, 100.0,
				10.0, 0.0, 0.0
			)
		);

		const ConflictDetectionReport report =
			service.detectAll(cache, 1, 2000);

		const bool passed =
			report.peer_evaluations.size() == 1 &&
			report.peer_evaluations.front().
			conflict_result.peer_id == 4 &&
			report.stale_peer_ids.size() == 1 &&
			report.stale_peer_ids.front() == 2 &&
			report.future_peer_ids.size() == 1 &&
			report.future_peer_ids.front() == 3;

		all_passed =
			checkCase(
				"Invalid peer timestamps are skipped",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景6：本机状态时间戳位于未来。
	 * 这种情况下不得使用其他状态进行检测。
	 */
	{
		UavStateCache cache;

		cache.update(
			makeState(
				1, 2001,
				0.0, 0.0, 100.0,
				10.0, 0.0, 0.0
			)
		);

		cache.update(
			makeState(
				2, 2000,
				200.0, 0.0, 100.0,
				-10.0, 0.0, 0.0
			)
		);

		const ConflictDetectionReport report =
			service.detectAll(cache, 1, 2000);

		const bool passed =
			report.self_state_status ==
			StateReadStatus::FutureTimestamp &&
			report.peer_evaluations.empty();

		all_passed =
			checkCase(
				"Future self timestamp stops detection",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
     * 场景7：本机和对方状态来自不同时间。
     *
     * 当前检测时刻为2000毫秒：
     * - 本机状态来自1000毫秒，投影后位置为10米；
     * - 对方状态来自1500毫秒，投影后位置为190米。
     *
     * 对齐后的相对距离为180米，相对接近速度为20米每秒，
     * 因此TCPA应为9秒。如果不做时间对齐，TCPA会错误地变为9.75秒。
     */
	{
		UavStateCache cache;

		cache.update(
			makeState(
				1, 1000,
				0.0, 0.0, 100.0,
				10.0, 0.0, 0.0
			)
		);

		cache.update(
			makeState(
				2, 1500,
				195.0, 0.0, 100.0,
				-10.0, 0.0, 0.0
			)
		);

		const ConflictDetectionReport report =
			service.detectAll(cache, 1, 2000);

		const bool passed =
			report.evaluation_timestamp_ms == 2000 &&
			report.self_state_status ==
			StateReadStatus::Fresh &&
			report.has_aligned_self_state &&
			report.self_source_timestamp_ms == 1000 &&
			report.aligned_self_state.timestamp_ms == 2000 &&
			nearlyEqual(
				report.aligned_self_state.position.east_m,
				10.0
			) &&
			report.peer_evaluations.size() == 1 &&
			report.peer_evaluations.front().
			peer_source_timestamp_ms == 1500 &&
			report.peer_evaluations.front().
			aligned_peer_state.timestamp_ms == 2000 &&
			nearlyEqual(
				report.peer_evaluations.front().
				aligned_peer_state.position.east_m,
				190.0
			) &&
			report.peer_evaluations.front().
			conflict_result.peer_id ==
			report.peer_evaluations.front().
			aligned_peer_state.uav_id &&
			report.peer_evaluations.front().
			conflict_result.conflict &&
			nearlyEqual(
				report.peer_evaluations.front().
				conflict_result.tcpa_s,
				9.0
			);

		all_passed =
			checkCase(
				"Different source timestamps are aligned",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
     * 场景8：检测报告返回后，缓存收到更新状态。
     *
     * 检测报告保存的是本次原子快照和时间对齐后的值。
     * 后续缓存更新不得改变已经返回的状态与冲突结果。
     */
	{
		UavStateCache cache;

		cache.update(
			makeState(
				1, 1000,
				0.0, 0.0, 100.0,
				10.0, 0.0, 0.0
			)
		);

		cache.update(
			makeState(
				2, 1500,
				195.0, 0.0, 100.0,
				-10.0, 0.0, 0.0
			)
		);

		const ConflictDetectionReport report =
			service.detectAll(cache, 1, 2000);

		/*
		 * 报告生成后写入一个位置完全不同的新状态，
		 * 用于确认报告持有独立副本，而不是缓存内部引用。
		 */
		cache.update(
			makeState(
				2, 2500,
				1000.0, 500.0, 300.0,
				0.0, 0.0, 0.0
			)
		);

		const bool passed =
			report.peer_evaluations.size() == 1 &&
			report.peer_evaluations.front().
			peer_source_timestamp_ms == 1500 &&
			report.peer_evaluations.front().
			aligned_peer_state.timestamp_ms == 2000 &&
			nearlyEqual(
				report.peer_evaluations.front().
				aligned_peer_state.position.east_m,
				190.0
			) &&
			report.peer_evaluations.front().
			conflict_result.peer_id == 2 &&
			nearlyEqual(
				report.peer_evaluations.front().
				conflict_result.tcpa_s,
				9.0
			);

		all_passed =
			checkCase(
				"Detection report remains immutable after cache update",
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
			<< " conflict detection service tests passed."
			<< std::endl;

		return 0;
	}

	std::cerr
		<< "One or more conflict detection service tests failed."
		<< std::endl;

	return 1;
}