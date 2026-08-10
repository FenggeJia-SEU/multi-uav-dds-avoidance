#pragma once

#include "multi_uav/detection/IConflictDetector.hpp"

namespace multi_uav
{
	namespace detection
	{

		/**
		 * @brief CPA冲突检测参数。
		 */
		struct CpaConflictConfig
		{
			// 最大预测时间，单位为秒。
			double lookahead_time_s = 30.0;

			// 水平安全间隔阈值，单位为米。
			double horizontal_threshold_m = 20.0;

			// 垂直安全间隔阈值，单位为米。
			double vertical_threshold_m = 10.0;

			// 判断相对速度是否接近零的数值阈值。
			double relative_speed_epsilon = 1.0e-9;
		};

		/**
		 * @brief 基于TCPA和DCPA的匀速冲突检测器。
		 *
		 * 该检测器假定两架无人机在预测窗口内保持当前速度，
		 * 根据相对位置和相对速度计算最近接近点。
		 */
		class CpaConflictDetector final : public IConflictDetector
		{
		public:
			explicit CpaConflictDetector(
				const CpaConflictConfig& config = CpaConflictConfig()
			);

			core::ConflictResult detect(
				const core::UavState& self,
				const core::UavState& peer
			) const override;

		private:
			CpaConflictConfig config_;
		};

	} // namespace detection
} // namespace multi_uav