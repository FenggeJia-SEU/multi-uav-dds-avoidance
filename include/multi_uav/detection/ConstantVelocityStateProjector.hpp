#pragma once

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace detection
	{

		/**
		 * @brief 无人机状态时间投影结果。
		 */
		enum class StateProjectionStatus
		{
			// 原状态已经位于目标时刻，无需移动位置。
			AlreadyAligned,

			// 已根据恒定速度将状态向前投影到目标时刻。
			Projected,

			// 目标时刻早于原状态，不允许进行反向投影。
			TargetBeforeState
		};

		/**
		 * @brief 基于恒速模型将无人机状态投影到指定时刻。
		 *
		 * 投影公式为：
		 *
		 * position(target) =
		 *     position(source) + velocity * delta_time
		 *
		 * 该类只负责时间对齐，不判断状态是否过期。
		 * 状态新鲜度仍然由UavStateCache负责。
		 */
		class ConstantVelocityStateProjector final
		{
		public:
			/**
			 * @brief 将状态向前投影到目标时间戳。
			 *
			 * @param source_state 原始无人机状态。
			 * @param target_timestamp_ms 目标时间戳，单位为毫秒。
			 * @param out_state 接收投影结果。
			 * @return 投影状态。
			 *
			 * 当目标时间早于原状态时间时，返回
			 * TargetBeforeState，并保持out_state不变。
			 */
			StateProjectionStatus projectTo(
				const core::UavState& source_state,
				core::TimestampMs target_timestamp_ms,
				core::UavState& out_state
			) const;
		};

	} // namespace detection
} // namespace multi_uav