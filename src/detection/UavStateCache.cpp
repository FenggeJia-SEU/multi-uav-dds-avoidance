#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/detection/UavStateValidation.hpp"
#include <algorithm>
#include <mutex>

namespace multi_uav
{
	namespace detection
	{
		/**
		 * @brief 判断单个缓存状态相对于当前时间的新鲜度。
		 *
		 * 调用者必须确保状态已经从受保护的缓存中安全读取。
		 */
		StateReadStatus classifyState(
			const core::UavState& state,
			core::TimestampMs now_ms,
			core::TimestampMs max_state_age_ms
		)
		{
			if (state.timestamp_ms > now_ms)
			{
				return StateReadStatus::FutureTimestamp;
			}

			const core::TimestampMs state_age_ms =
				now_ms - state.timestamp_ms;

			if (state_age_ms > max_state_age_ms)
			{
				return StateReadStatus::Stale;
			}

			return StateReadStatus::Fresh;
		}

		UavStateCache::UavStateCache(
			const UavStateCacheConfig& config
		)
			: config_(config)
		{
		}

		StateUpdateStatus UavStateCache::update(
			const core::UavState& state
		)
		{
			/*
             * 无效数值不允许进入共享缓存。
             * 校验只读取传入参数，不需要持有缓存锁。
             */
			if (!hasFiniteKinematics(state))
			{
				return StateUpdateStatus::InvalidState;
			}

			std::lock_guard<std::mutex> lock(mutex_);

			const auto existing =
				latest_states_.find(state.uav_id);

			// 首次收到该无人机状态，直接插入缓存。
			if (existing == latest_states_.end())
			{
				latest_states_.emplace(
					state.uav_id,
					state
				);

				return StateUpdateStatus::Inserted;
			}

			const core::TimestampMs cached_timestamp =
				existing->second.timestamp_ms;

			// 相同时间戳表示重复消息，不更新缓存。
			if (state.timestamp_ms == cached_timestamp)
			{
				return StateUpdateStatus::Duplicate;
			}

			// 更早时间戳表示消息乱序，不允许覆盖最新状态。
			if (state.timestamp_ms < cached_timestamp)
			{
				return StateUpdateStatus::OutOfOrder;
			}

			// 时间戳更新，替换缓存中的旧状态。
			existing->second = state;

			return StateUpdateStatus::Updated;
		}

		StateReadStatus UavStateCache::readFresh(
			core::UavId uav_id,
			core::TimestampMs now_ms,
			core::UavState& out_state
		) const
		{
			std::lock_guard<std::mutex> lock(mutex_);

			const auto existing =
				latest_states_.find(uav_id);

			if (existing == latest_states_.end())
			{
				return StateReadStatus::NotFound;
			}

			const StateReadStatus status =
				classifyState(
					existing->second,
					now_ms,
					config_.max_state_age_ms
				);

			if (status != StateReadStatus::Fresh)
			{
				return status;
			}

			// 只有Fresh状态才复制给调用方。
			out_state = existing->second;

			return StateReadStatus::Fresh;
		}

		bool UavStateCache::contains(
			core::UavId uav_id
		) const
		{
			std::lock_guard<std::mutex> lock(mutex_);

			return latest_states_.find(uav_id) !=
				latest_states_.end();
		}

		std::size_t UavStateCache::size() const
		{
			std::lock_guard<std::mutex> lock(mutex_);

			return latest_states_.size();
		}

		std::vector<core::UavId>
			UavStateCache::knownUavIds() const
		{
			std::lock_guard<std::mutex> lock(mutex_);

			std::vector<core::UavId> uav_ids;

			uav_ids.reserve(latest_states_.size());

			// unordered_map本身没有固定遍历顺序，
			// 因此先收集全部编号，再进行排序。
			for (const auto& state_entry : latest_states_)
			{
				uav_ids.push_back(state_entry.first);
			}

			std::sort(
				uav_ids.begin(),
				uav_ids.end()
			);

			return uav_ids;

		}

		std::vector<UavStateSnapshotEntry>
			UavStateCache::readSnapshot(
				core::TimestampMs now_ms
			) const
		{
			/*
			 * 从开始遍历到全部状态复制完成始终持有同一把锁，
			 * 因此返回值代表缓存的同一个一致时刻。
			 */
			std::lock_guard<std::mutex> lock(mutex_);

			std::vector<UavStateSnapshotEntry> snapshot;

			snapshot.reserve(latest_states_.size());

			for (const auto& state_entry : latest_states_)
			{
				UavStateSnapshotEntry snapshot_entry;

				snapshot_entry.state = state_entry.second;

				snapshot_entry.status =
					classifyState(
						state_entry.second,
						now_ms,
						config_.max_state_age_ms
					);

				snapshot.push_back(snapshot_entry);
			}

			std::sort(
				snapshot.begin(),
				snapshot.end(),
				[](
					const UavStateSnapshotEntry& first,
					const UavStateSnapshotEntry& second
					)
			{
				return
					first.state.uav_id <
					second.state.uav_id;
			}
			);

			return snapshot;
		}
	} // namespace detection
} // namespace multi_uav