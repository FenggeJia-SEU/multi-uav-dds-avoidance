#include "multi_uav/detection/UavStateCache.hpp"
#include <algorithm>

namespace multi_uav
{
	namespace detection
	{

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
			const auto existing =
				latest_states_.find(uav_id);

			if (existing == latest_states_.end())
			{
				return StateReadStatus::NotFound;
			}

			const core::UavState& state =
				existing->second;

			/*
			 * 先判断未来时间戳，避免无符号整数相减时发生下溢。
			 */
			if (state.timestamp_ms > now_ms)
			{
				return StateReadStatus::FutureTimestamp;
			}

			const core::TimestampMs state_age_ms =
				now_ms - state.timestamp_ms;

			if (state_age_ms >
				config_.max_state_age_ms)
			{
				return StateReadStatus::Stale;
			}

			// 只有Fresh状态才复制给调用方。
			out_state = state;

			return StateReadStatus::Fresh;
		}

		bool UavStateCache::contains(
			core::UavId uav_id
		) const
		{
			return latest_states_.find(uav_id) !=
				latest_states_.end();
		}

		std::size_t UavStateCache::size() const
		{
			return latest_states_.size();
		}

		std::vector<core::UavId>
			UavStateCache::knownUavIds() const
		{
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
	} // namespace detection
} // namespace multi_uav