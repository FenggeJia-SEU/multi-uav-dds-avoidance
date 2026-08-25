#pragma once

#include <vector>
#include <cstddef>
#include <unordered_map>
#include <mutex>
#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace detection
	{

		/**
		 * @brief 状态写入缓存时的检查结果。
		 */
		enum class StateUpdateStatus
		{
			// 状态包含NaN或无穷数值，拒绝写入缓存。
			InvalidState,

			// 首次收到该无人机的状态。
			Inserted,

			// 收到时间戳更新的状态，并替换原有状态。
			Updated,

			// 收到与缓存时间戳相同的重复状态。
			Duplicate,

			// 收到时间戳早于缓存值的乱序状态。
			OutOfOrder
		};

		/**
		 * @brief 从缓存读取无人机状态时的检查结果。
		 */
		enum class StateReadStatus
		{
			// 状态存在且时间有效，可以进入冲突检测。
			Fresh,

			// 缓存中不存在该无人机。
			NotFound,

			// 状态存在，但已经超过最大允许年龄。
			Stale,

			// 状态时间戳晚于当前系统时间。
			FutureTimestamp
		};

		/**
         * @brief 原子状态快照中的单架无人机记录。
         *
         * state保存加锁时刻复制出的状态，
         * status表示该状态相对于指定now_ms的新鲜度。
         */
		struct UavStateSnapshotEntry
		{
			core::UavState state;

			StateReadStatus status =
				StateReadStatus::NotFound;
		};

		/**
		 * @brief 无人机状态缓存配置。
		 */
		struct UavStateCacheConfig
		{
			/**
			 * @brief 状态最大允许年龄，单位为毫秒。
			 *
			 * 当 now_ms - timestamp_ms 大于该值时，
			 * 状态被视为过期，不得进入冲突检测。
			 */
			core::TimestampMs max_state_age_ms = 1000;
		};

		/**
		 * @brief 按无人机编号维护最新状态的缓存。
		 *
		 * 该类位于通信层和冲突检测器之间，负责：
		 * - 保存每架无人机的最新状态；
		 * - 拒绝重复状态；
		 * - 拒绝时间戳乱序状态；
		 * - 判断状态是否过期；
		 * - 防止未来时间戳直接进入冲突检测。
		 *
		 * 该类不依赖DDS SDK，可同时用于Mock通信和ZRDDS通信。
		 */
		class UavStateCache
		{
		public:
			explicit UavStateCache(
				const UavStateCacheConfig& config =
				UavStateCacheConfig()
			);

			/**
			 * @brief 将无人机状态写入缓存。
			 *
			 * 只有时间戳大于当前缓存值的状态才会更新缓存。
			 *
			 * @param state 新收到的无人机状态。
			 * @return 插入、更新、重复或乱序状态。
			 */
			StateUpdateStatus update(
				const core::UavState& state
			);

			/**
			 * @brief 读取一架无人机的最新有效状态。
			 *
			 * 只有状态存在、没有过期且时间戳不晚于当前时间时，
			 * 才会把状态复制到out_state。
			 *
			 * @param uav_id 需要读取的无人机编号。
			 * @param now_ms 当前系统时间，单位为毫秒。
			 * @param out_state 用于接收有效状态的输出参数。
			 * @return 状态读取结果。
			 */
			StateReadStatus readFresh(
				core::UavId uav_id,
				core::TimestampMs now_ms,
				core::UavState& out_state
			) const;

			/**
			 * @brief 判断缓存中是否存在指定无人机。
			 */
			bool contains(core::UavId uav_id) const;

			/**
			 * @brief 返回当前缓存的无人机数量。
			 */
			std::size_t size() const;

			/**
             * @brief 返回缓存中所有已知无人机的编号。
             *
             * 返回结果按照无人机编号升序排列，保证批量冲突检测
             * 和自动测试的输出顺序稳定。
             *
             * 此接口只表示缓存中存在这些无人机。状态是否Fresh，
             * 仍然需要通过readFresh进行检查。
             */
			std::vector<core::UavId> knownUavIds() const;

			/**
             * @brief 在一次加锁期间复制全部无人机状态。
             *
             * 返回结果按照uav_id升序排列。每条记录的状态和
             * 新鲜度均基于同一个缓存时刻和同一个now_ms计算，
             * 避免批量检测过程中被并发更新打断。
             */
			std::vector<UavStateSnapshotEntry> readSnapshot(
				core::TimestampMs now_ms
			) const;

		private:
			/**
             * @brief 保护配置和状态容器的互斥锁。
             *
             * mutable允许readFresh、contains、size和knownUavIds
             * 这些const读取接口进行加锁。
             */
			mutable std::mutex mutex_;

			// 状态新鲜度配置。
			UavStateCacheConfig config_;

			// 按uav_id保存每架无人机的最新状态。
			std::unordered_map<
				core::UavId,
				core::UavState
			> latest_states_;
		};

	} // namespace detection
} // namespace multi_uav