#include <iostream>
#include <vector>

#include "multi_uav/detection/UavStateCache.hpp"

using multi_uav::core::TimestampMs;
using multi_uav::core::UavId;
using multi_uav::core::UavState;
using multi_uav::detection::StateReadStatus;
using multi_uav::detection::UavStateCache;
using multi_uav::detection::UavStateCacheConfig;
using multi_uav::detection::UavStateSnapshotEntry;

namespace
{

	UavState makeState(
		UavId uav_id,
		TimestampMs timestamp_ms
	)
	{
		UavState state;

		state.uav_id = uav_id;
		state.timestamp_ms = timestamp_ms;

		state.position.east_m =
			static_cast<double>(timestamp_ms);

		state.position.north_m =
			static_cast<double>(uav_id);

		state.position.up_m = 100.0;

		state.velocity.east_mps = 1.0;
		state.velocity.north_mps = 0.0;
		state.velocity.up_mps = 0.0;

		return state;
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
	 * 场景1：空缓存返回空快照。
	 */
	{
		UavStateCache cache;

		const std::vector<UavStateSnapshotEntry> snapshot =
			cache.readSnapshot(1000);

		all_passed =
			checkCase(
				"Empty cache produces empty snapshot",
				snapshot.empty(),
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景2：快照按编号排序，并在同一个now_ms下
	 * 标记Fresh、Stale和FutureTimestamp。
	 */
	{
		UavStateCacheConfig config;
		config.max_state_age_ms = 1000;

		UavStateCache cache(config);

		// 故意不按编号顺序写入。
		cache.update(makeState(3, 2001));
		cache.update(makeState(1, 1000));
		cache.update(makeState(2, 999));

		const std::vector<UavStateSnapshotEntry> snapshot =
			cache.readSnapshot(2000);

		const bool passed =
			snapshot.size() == 3 &&
			snapshot[0].state.uav_id == 1 &&
			snapshot[0].status ==
			StateReadStatus::Fresh &&
			snapshot[1].state.uav_id == 2 &&
			snapshot[1].status ==
			StateReadStatus::Stale &&
			snapshot[2].state.uav_id == 3 &&
			snapshot[2].status ==
			StateReadStatus::FutureTimestamp;

		all_passed =
			checkCase(
				"Snapshot is ordered and classified",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景3：已取得的快照不会因后续缓存更新而改变。
	 */
	{
		UavStateCache cache;

		cache.update(makeState(1, 1000));

		const std::vector<UavStateSnapshotEntry>
			first_snapshot =
			cache.readSnapshot(1000);

		cache.update(makeState(1, 2000));

		const std::vector<UavStateSnapshotEntry>
			second_snapshot =
			cache.readSnapshot(2000);

		const bool passed =
			first_snapshot.size() == 1 &&
			second_snapshot.size() == 1 &&
			first_snapshot.front().
			state.timestamp_ms == 1000 &&
			second_snapshot.front().
			state.timestamp_ms == 2000;

		all_passed =
			checkCase(
				"Snapshot remains immutable after update",
				passed,
				passed_count
			) &&
			all_passed;
	}

	/*
	 * 场景4：最大年龄边界仍然属于Fresh。
	 */
	{
		UavStateCacheConfig config;
		config.max_state_age_ms = 1000;

		UavStateCache cache(config);
		cache.update(makeState(7, 1000));

		const std::vector<UavStateSnapshotEntry> snapshot =
			cache.readSnapshot(2000);

		const bool passed =
			snapshot.size() == 1 &&
			snapshot.front().status ==
			StateReadStatus::Fresh;

		all_passed =
			checkCase(
				"Snapshot keeps maximum age boundary fresh",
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
			<< " UAV state snapshot tests passed."
			<< std::endl;

		return 0;
	}

	std::cerr
		<< "One or more UAV state snapshot tests failed."
		<< std::endl;

	return 1;
}