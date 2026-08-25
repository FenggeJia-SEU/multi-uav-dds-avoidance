#include <atomic>
#include <cmath>
#include <iostream>
#include <thread>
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

	/**
	 * @brief 创建并发测试使用的状态。
	 *
	 * 位置与时间戳之间保持固定关系，读取线程可以据此检查
	 * 是否读到了由不同写入操作拼接而成的不一致状态。
	 */
	UavState makeState(
		UavId uav_id,
		TimestampMs timestamp_ms
	)
	{
		UavState state;

		state.uav_id = uav_id;
		state.timestamp_ms = timestamp_ms;

		state.position.east_m =
			static_cast<double>(timestamp_ms) * 0.5;

		state.position.north_m =
			-static_cast<double>(timestamp_ms) * 0.25;

		state.position.up_m =
			static_cast<double>(uav_id);

		state.velocity.east_mps = 1.0;
		state.velocity.north_mps = -0.5;
		state.velocity.up_mps = 0.0;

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
	 * @brief 等待所有线程准备完成后统一开始。
	 */
	void waitForStart(
		const std::atomic<bool>& start
	)
	{
		while (!start.load())
		{
			std::this_thread::yield();
		}
	}

	/**
	 * @brief 多个写线程同时更新不同无人机。
	 */
	bool testConcurrentIndependentWriters()
	{
		UavStateCacheConfig config;
		config.max_state_age_ms = 1000000;

		UavStateCache cache(config);

		const unsigned int writer_count = 8;
		const TimestampMs updates_per_writer = 2000;

		std::atomic<bool> start(false);
		std::vector<std::thread> writers;

		writers.reserve(writer_count);

		for (UavId uav_id = 1;
			uav_id <= writer_count;
			++uav_id)
		{
			writers.emplace_back(
				[&cache,
				&start,
				uav_id,
				updates_per_writer]()
			{
				waitForStart(start);

				for (
					TimestampMs timestamp_ms = 1;
					timestamp_ms <=
					updates_per_writer;
					++timestamp_ms
					)
				{
					cache.update(
						makeState(
							uav_id,
							timestamp_ms
						)
					);
				}
			}
			);
		}

		start.store(true);

		for (std::thread& writer : writers)
		{
			writer.join();
		}

		bool passed =
			cache.size() == writer_count;

		const std::vector<UavId> known_uav_ids =
			cache.knownUavIds();

		passed =
			passed &&
			known_uav_ids.size() == writer_count;

		/*
		 * knownUavIds应继续保持升序，
		 * 并且每架无人机都应保存最后一次更新时间。
		 */
		for (UavId uav_id = 1;
			uav_id <= writer_count;
			++uav_id)
		{
			if (known_uav_ids.size() >= uav_id)
			{
				passed =
					passed &&
					known_uav_ids[uav_id - 1] ==
					uav_id;
			}

			UavState state;

			const StateReadStatus status =
				cache.readFresh(
					uav_id,
					updates_per_writer,
					state
				);

			passed =
				passed &&
				status == StateReadStatus::Fresh &&
				state.timestamp_ms ==
				updates_per_writer &&
				nearlyEqual(
					state.position.east_m,
					static_cast<double>(
						updates_per_writer
						) * 0.5
				);
		}

		return passed;
	}

	/**
	 * @brief 写线程更新状态时，多个读线程持续读取同一无人机。
	 */
	bool testConcurrentReadersAndWriter()
	{
		UavStateCacheConfig config;
		config.max_state_age_ms = 1000000;

		UavStateCache cache(config);

		const UavId tested_uav_id = 42;
		const TimestampMs final_timestamp = 10000;
		const unsigned int reader_count = 4;
		const unsigned int read_iterations = 15000;

		cache.update(
			makeState(tested_uav_id, 1)
		);

		std::atomic<bool> start(false);
		std::atomic<bool> reader_valid(true);

		std::thread writer(
			[&cache,
			&start,
			tested_uav_id,
			final_timestamp]()
		{
			waitForStart(start);

			for (
				TimestampMs timestamp_ms = 2;
				timestamp_ms <= final_timestamp;
				++timestamp_ms
				)
			{
				cache.update(
					makeState(
						tested_uav_id,
						timestamp_ms
					)
				);
			}
		}
		);

		std::vector<std::thread> readers;
		readers.reserve(reader_count);

		for (unsigned int reader_index = 0;
			reader_index < reader_count;
			++reader_index)
		{
			readers.emplace_back(
				[&cache,
				&start,
				&reader_valid,
				tested_uav_id,
				final_timestamp,
				read_iterations]()
			{
				waitForStart(start);

				for (
					unsigned int read_index = 0;
					read_index <
					read_iterations;
					++read_index
					)
				{
					UavState state;

					const StateReadStatus status =
						cache.readFresh(
							tested_uav_id,
							final_timestamp,
							state
						);

					const double expected_east =
						static_cast<double>(
							state.timestamp_ms
							) * 0.5;

					const double expected_north =
						-static_cast<double>(
							state.timestamp_ms
							) * 0.25;

					/*
					 * 如果读取过程中发生撕裂，
					 * 时间戳和位置之间的关系可能不再成立。
					 */
					if (
						status !=
						StateReadStatus::
						Fresh ||
						state.uav_id !=
						tested_uav_id ||
						!nearlyEqual(
							state.position.
							east_m,
							expected_east
						) ||
						!nearlyEqual(
							state.position.
							north_m,
							expected_north
						) ||
						!cache.contains(
							tested_uav_id
						) ||
						cache.size() != 1
						)
					{
						reader_valid.store(
							false
						);

						return;
					}

					/*
					 * 定期同时调用knownUavIds，
					 * 覆盖所有带锁读取接口。
					 */
					if (read_index % 100 == 0)
					{
						const std::vector<
							UavId
						> ids =
							cache.
							knownUavIds();

						if (
							ids.size() !=
							1 ||
							ids.front() !=
							tested_uav_id
							)
						{
							reader_valid.
								store(
									false
								);

							return;
						}
					}
				}
			}
			);
		}

		start.store(true);

		writer.join();

		for (std::thread& reader : readers)
		{
			reader.join();
		}

		UavState final_state;

		const StateReadStatus final_status =
			cache.readFresh(
				tested_uav_id,
				final_timestamp,
				final_state
			);

		return
			reader_valid.load() &&
			final_status == StateReadStatus::Fresh &&
			final_state.timestamp_ms == final_timestamp &&
			nearlyEqual(
				final_state.position.east_m,
				static_cast<double>(
					final_timestamp
					) * 0.5
			);
	}

	/**
     * @brief 多个写线程更新状态时，读线程持续获取原子快照。
     *
     * 该测试验证：
     * - 快照不会因unordered_map并发更新而损坏；
     * - 快照始终按照uav_id升序排列；
     * - 每条状态的时间戳和位置保持内部一致；
     * - 所有写线程结束后，最终快照包含各无人机最新状态。
     */
	bool testConcurrentSnapshotsAndWriters()
	{
		UavStateCacheConfig config;
		config.max_state_age_ms = 1000000;

		UavStateCache cache(config);

		const unsigned int uav_count = 8;
		const TimestampMs final_timestamp = 3000;
		const unsigned int snapshot_reader_count = 2;
		const unsigned int snapshot_iterations = 5000;

		/*
		 * 在并发测试开始前先插入全部无人机，
		 * 因此每个快照都应包含固定的8条记录。
		 */
		for (UavId uav_id = 1;
			uav_id <= uav_count;
			++uav_id)
		{
			cache.update(
				makeState(uav_id, 1)
			);
		}

		std::atomic<bool> start(false);
		std::atomic<bool> snapshot_valid(true);

		std::vector<std::thread> writers;
		writers.reserve(uav_count);

		/*
		 * 每架无人机由一个独立写线程持续更新，
		 * 模拟多个DDS状态回调并发进入缓存。
		 */
		for (UavId uav_id = 1;
			uav_id <= uav_count;
			++uav_id)
		{
			writers.emplace_back(
				[&cache,
				&start,
				uav_id,
				final_timestamp]()
			{
				waitForStart(start);

				for (
					TimestampMs timestamp_ms = 2;
					timestamp_ms <=
					final_timestamp;
					++timestamp_ms
					)
				{
					cache.update(
						makeState(
							uav_id,
							timestamp_ms
						)
					);
				}
			}
			);
		}

		std::vector<std::thread> snapshot_readers;
		snapshot_readers.reserve(snapshot_reader_count);

		for (unsigned int reader_index = 0;
			reader_index < snapshot_reader_count;
			++reader_index)
		{
			snapshot_readers.emplace_back(
				[&cache,
				&start,
				&snapshot_valid,
				uav_count,
				final_timestamp,
				snapshot_iterations]()
			{
				waitForStart(start);

				for (
					unsigned int iteration = 0;
					iteration <
					snapshot_iterations;
					++iteration
					)
				{
					const std::vector<
						UavStateSnapshotEntry
					> snapshot =
						cache.readSnapshot(
							final_timestamp
						);

					if (snapshot.size() !=
						uav_count)
					{
						snapshot_valid.store(
							false
						);

						return;
					}

					for (
						std::size_t index = 0;
						index < snapshot.size();
						++index
						)
					{
						const UavStateSnapshotEntry&
							entry =
							snapshot[
								index
							];

						const UavId expected_id =
							static_cast<UavId>(
								index + 1
								);

						const double expected_east =
							static_cast<double>(
								entry.state.
								timestamp_ms
								) * 0.5;

						const double expected_north =
							-static_cast<double>(
								entry.state.
								timestamp_ms
								) * 0.25;

						/*
						 * 状态时间戳可能因写线程推进而不同，
						 * 但同一条记录的字段必须来自同一次更新。
						 */
						if (
							entry.state.uav_id !=
							expected_id ||
							entry.status !=
							StateReadStatus::
							Fresh ||
							!nearlyEqual(
								entry.state.
								position.
								east_m,
								expected_east
							) ||
							!nearlyEqual(
								entry.state.
								position.
								north_m,
								expected_north
							)
							)
						{
							snapshot_valid.store(
								false
							);

							return;
						}
					}
				}
			}
			);
		}

		start.store(true);

		for (std::thread& writer : writers)
		{
			writer.join();
		}

		for (std::thread& reader : snapshot_readers)
		{
			reader.join();
		}

		/*
		 * 所有写线程结束后，再检查一次最终快照，
		 * 每架无人机都必须到达final_timestamp。
		 */
		const std::vector<UavStateSnapshotEntry> final_snapshot =
			cache.readSnapshot(final_timestamp);

		bool final_snapshot_valid =
			final_snapshot.size() == uav_count;

		for (const UavStateSnapshotEntry& entry : final_snapshot)
		{
			final_snapshot_valid =
				final_snapshot_valid &&
				entry.status ==
				StateReadStatus::Fresh &&
				entry.state.timestamp_ms ==
				final_timestamp;
		}

		return
			snapshot_valid.load() &&
			final_snapshot_valid;
	}

	/**
	 * @brief 输出单个并发测试结果。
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
	bool all_passed = true;
	int passed_count = 0;

	all_passed =
		checkCase(
			"Concurrent writers preserve all UAV states",
			testConcurrentIndependentWriters(),
			passed_count
		) &&
		all_passed;

	all_passed =
		checkCase(
			"Concurrent readers observe consistent states",
			testConcurrentReadersAndWriter(),
			passed_count
		) &&
		all_passed;

	all_passed =
		checkCase(
			"Concurrent snapshots remain internally consistent",
			testConcurrentSnapshotsAndWriters(),
			passed_count
		) &&
		all_passed;

	if (all_passed)
	{
		std::cout
			<< "All "
			<< passed_count
			<< " UAV state cache concurrency tests passed."
			<< std::endl;

		return 0;
	}

	std::cerr
		<< "One or more UAV state cache concurrency tests failed."
		<< std::endl;

	return 1;
}