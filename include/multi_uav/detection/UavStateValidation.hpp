#pragma once

#include <cmath>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace detection
	{

		/**
		 * @brief 判断无人机位置和速度是否全部为有限数值。
		 *
		 * NaN和正负无穷均不能进入状态缓存、时间投影
		 * 或CPA冲突检测。
		 */
		inline bool hasFiniteKinematics(
			const core::UavState& state
		)
		{
			return
				std::isfinite(
					state.position.east_m
				) &&
				std::isfinite(
					state.position.north_m
				) &&
				std::isfinite(
					state.position.up_m
				) &&
				std::isfinite(
					state.velocity.east_mps
				) &&
				std::isfinite(
					state.velocity.north_mps
				) &&
				std::isfinite(
					state.velocity.up_mps
				);
		}

	} // namespace detection
} // namespace multi_uav