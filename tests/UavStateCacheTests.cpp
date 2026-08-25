#include <cmath>
#include <iostream>
#include <string>

#include "multi_uav/core/Types.hpp"
#include "multi_uav/detection/UavStateCache.hpp"

using multi_uav::core::TimestampMs;
using multi_uav::core::UavId;
using multi_uav::core::UavState;
using multi_uav::detection::StateReadStatus;
using multi_uav::detection::StateUpdateStatus;
using multi_uav::detection::UavStateCache;
using multi_uav::detection::UavStateCacheConfig;

namespace
{

	/**
	 * @brief 创建状态缓存测试使用的无人机状态。
	 *
	 * 测试主要关注无人机编号、时间戳和状态更新行为，
	 * 因此仅给东向位置设置可区分的数值。
	 */
	UavState makeState(
		UavId uav_id,
		TimestampMs timestamp_ms,
		double east_m
	)
	{
		UavState state;

		state.uav_id = uav_id;
		state.timestamp_ms = timestamp_ms;
		state.position.east_m = east_m;

		return state;
	}

	/**
	 * @brief 判断浮点数是否近似相等。
	 */
	bool nearlyEqual(
		double actual,
		double expected,
		double tolerance = 1.0e-6
	)
	{
		return std::abs(actual - expected) <= tolerance;
	}

	/**
	 * @brief 输出单个检查项的通过或失败结果。
	 */
	bool check(
		const std::string& name,
		bool condition
	)
	{
		std::cout
			<< (condition ? "[PASS] " : "[FAIL] ")
			<< name
			<< std::endl;

		return condition;
	}

} // namespace

/**
 * @brief 验证无人机状态缓存的时间戳处理逻辑。
 *
 * 当前覆盖：
 * 1. 查询不存在的无人机；
 * 2. 首次插入状态；
 * 3. 拒绝重复状态；
 * 4. 拒绝乱序状态；
 * 5. 接受时间戳更新的状态；
 * 6. 拒绝未来时间戳；
 * 7. 最大状态年龄边界；
 * 8. 识别过期状态。
 */
int main()
{
	UavStateCacheConfig config;

	// 状态年龄不超过1000毫秒时视为有效。
	config.max_state_age_ms = 1000;

	UavStateCache cache(config);
	UavState output_state;

	bool all_passed = true;

	/*
	 * 场景1：缓存中不存在指定无人机。
	 */
	all_passed =
		check(
			"Missing UAV returns NotFound",
			cache.readFresh(
				7,
				1000,
				output_state
			) == StateReadStatus::NotFound
		) &&
		all_passed;

	/*
	 * 场景2：首次收到UAV 7的状态。
	 */
	const UavState initial_state =
		makeState(7, 1000, 10.0);

	all_passed =
		check(
			"First state is inserted",
			cache.update(initial_state) ==
			StateUpdateStatus::Inserted
		) &&
		all_passed;

	all_passed =
		check(
			"Cache contains inserted UAV",
			cache.contains(7) &&
			cache.size() == 1
		) &&
		all_passed;

	/*
	 * 场景3：收到相同时间戳的重复状态。
	 *
	 * 即使重复消息携带不同位置，也不允许覆盖缓存。
	 */
	const UavState duplicate_state =
		makeState(7, 1000, 99.0);

	all_passed =
		check(
			"Duplicate timestamp is rejected",
			cache.update(duplicate_state) ==
			StateUpdateStatus::Duplicate
		) &&
		all_passed;

	output_state = UavState();

	const StateReadStatus duplicate_read_status =
		cache.readFresh(
			7,
			1500,
			output_state
		);

	all_passed =
		check(
			"Duplicate does not overwrite cached state",
			duplicate_read_status ==
			StateReadStatus::Fresh &&
			nearlyEqual(
				output_state.position.east_m,
				10.0
			)
		) &&
		all_passed;

	/*
	 * 场景4：收到时间戳更早的乱序状态。
	 */
	const UavState out_of_order_state =
		makeState(7, 900, 88.0);

	all_passed =
		check(
			"Out-of-order state is rejected",
			cache.update(out_of_order_state) ==
			StateUpdateStatus::OutOfOrder
		) &&
		all_passed;

	output_state = UavState();

	const StateReadStatus out_of_order_read_status =
		cache.readFresh(
			7,
			1500,
			output_state
		);

	all_passed =
		check(
			"Out-of-order state does not overwrite cache",
			out_of_order_read_status ==
			StateReadStatus::Fresh &&
			output_state.timestamp_ms == 1000 &&
			nearlyEqual(
				output_state.position.east_m,
				10.0
			)
		) &&
		all_passed;

	/*
	 * 场景5：收到时间戳更新的状态。
	 */
	const UavState updated_state =
		makeState(7, 1600, 20.0);

	all_passed =
		check(
			"Newer state updates cache",
			cache.update(updated_state) ==
			StateUpdateStatus::Updated
		) &&
		all_passed;

	/*
	 * 场景6：缓存时间戳晚于当前系统时间。
	 *
	 * 该状态可能来自时钟不同步或错误时间源，
	 * 不允许直接进入冲突检测。
	 */
	all_passed =
		check(
			"Future timestamp is rejected",
			cache.readFresh(
				7,
				1500,
				output_state
			) == StateReadStatus::FutureTimestamp
		) &&
		all_passed;

	/*
	 * 场景7：状态年龄恰好等于最大允许值。
	 *
	 * 当前规则使用“大于”判断过期，因此边界值仍然有效。
	 */
	output_state = UavState();

	const StateReadStatus boundary_status =
		cache.readFresh(
			7,
			2600,
			output_state
		);

	all_passed =
		check(
			"Maximum age boundary remains Fresh",
			boundary_status ==
			StateReadStatus::Fresh &&
			output_state.timestamp_ms == 1600 &&
			nearlyEqual(
				output_state.position.east_m,
				20.0
			)
		) &&
		all_passed;

	/*
	 * 场景8：状态年龄超过最大允许值1毫秒。
	 */
	all_passed =
		check(
			"Expired state returns Stale",
			cache.readFresh(
				7,
				2601,
				output_state
			) == StateReadStatus::Stale
		) &&
		all_passed;

	if (all_passed)
	{
		std::cout
			<< "All UAV state cache tests passed."
			<< std::endl;

		return 0;
	}

	std::cerr
		<< "One or more UAV state cache tests failed."
		<< std::endl;

	return 1;
}