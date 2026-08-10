#pragma once

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace detection
	{

		/**
		 * @brief 多无人机冲突检测算法的统一接口。
		 *
		 * 后续不同检测算法都实现该接口，上层程序不直接依赖
		 * 某一种具体算法。
		 */
		class IConflictDetector
		{
		public:
			virtual ~IConflictDetector() = default;

			/**
			 * @brief 检测两架无人机是否存在潜在冲突。
			 *
			 * @param self 本机当前状态。
			 * @param peer 另一架无人机当前状态。
			 * @return TCPA、DCPA及冲突判定结果。
			 */
			virtual core::ConflictResult detect(
				const core::UavState& self,
				const core::UavState& peer
			) const = 0;
		};

	} // namespace detection
} // namespace multi_uav