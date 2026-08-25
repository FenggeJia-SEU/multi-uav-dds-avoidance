#include "multi_uav/detection/ConstantVelocityStateProjector.hpp"

namespace multi_uav
{
	namespace detection
	{

		StateProjectionStatus
			ConstantVelocityStateProjector::projectTo(
				const core::UavState& source_state,
				core::TimestampMs target_timestamp_ms,
				core::UavState& out_state
			) const
		{
			/*
			 * 禁止向过去反向推算。
			 * 同时避免无符号时间戳相减发生下溢。
			 */
			if (target_timestamp_ms <
				source_state.timestamp_ms)
			{
				return StateProjectionStatus::
					TargetBeforeState;
			}

			// 合法情况下先完整复制编号、速度和原始位置。
			out_state = source_state;

			if (target_timestamp_ms ==
				source_state.timestamp_ms)
			{
				return StateProjectionStatus::
					AlreadyAligned;
			}

			const core::TimestampMs elapsed_ms =
				target_timestamp_ms -
				source_state.timestamp_ms;

			const double elapsed_s =
				static_cast<double>(elapsed_ms) /
				1000.0;

			/*
			 * 使用恒速运动模型分别更新ENU三个方向的位置。
			 * 速度保持不变，输出时间戳更新为目标时间。
			 */
			out_state.position.east_m +=
				source_state.velocity.east_mps *
				elapsed_s;

			out_state.position.north_m +=
				source_state.velocity.north_mps *
				elapsed_s;

			out_state.position.up_m +=
				source_state.velocity.up_mps *
				elapsed_s;

			out_state.timestamp_ms =
				target_timestamp_ms;

			return StateProjectionStatus::Projected;
		}

	} // namespace detection
} // namespace multi_uav