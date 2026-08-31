#pragma once

#include <cstdint>
#include <limits>

namespace multi_uav
{
	namespace communication
	{

		/**
		 * @brief 通信实现自上次读取以来的 UAV_STATE 接收统计。
		 *
		 * 这里只统计通信边界已经作出的接收或拒绝决定。已经交付应用层、
		 * 随后又被检测缓存拒绝的数据，应由 UavStateIngestionService 统计，
		 * 从而避免同一条状态在通信层和应用层被重复计数。
		 */
		struct StateReceiveStatistics
		{
			// 已进入应用层接收队列或最新状态缓存的状态数量。
			std::uint64_t accepted_state_count = 0;

			// 在通信层因时间戳相同而拒绝的状态数量。
			std::uint64_t duplicate_state_count = 0;

			// 在通信层因时间戳更早而拒绝的状态数量。
			std::uint64_t out_of_order_state_count = 0;

			// 在通信层因 ID、NaN 或无穷运动学字段而拒绝的状态数量。
			std::uint64_t invalid_state_count = 0;

			/**
			 * @brief 返回通信层拒绝状态总数，溢出时饱和在 uint64_t 最大值。
			 */
			std::uint64_t droppedStateCount() const
			{
				const std::uint64_t maximum =
					std::numeric_limits<std::uint64_t>::max();

				std::uint64_t result = duplicate_state_count;

				if (out_of_order_state_count > maximum - result)
				{
					return maximum;
				}

				result += out_of_order_state_count;

				if (invalid_state_count > maximum - result)
				{
					return maximum;
				}

				return result + invalid_state_count;
			}
		};

		/**
		 * @brief 提供通信层 UAV_STATE 增量统计的独立接口。
		 *
		 * 该接口不属于 ICommunication 的纯虚契约，因此现有 Fake 和测试桩
		 * 无需实现。每次 take 后内部增量清零，但时间戳去重基线保持不变。
		 */
		class IStateReceiveStatisticsSource
		{
		public:
			virtual ~IStateReceiveStatisticsSource() = default;

			virtual StateReceiveStatistics
				takeStateReceiveStatistics() = 0;
		};

	} // namespace communication
} // namespace multi_uav
