#pragma once

#include <vector>

#include "multi_uav/detection/CpaConflictDetector.hpp"
#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/detection/ConstantVelocityStateProjector.hpp"

namespace multi_uav
{
	namespace detection
	{

		/**
		 * @brief 一次多无人机冲突检测周期的输出结果。
		 *
		 * self_state_status表示本机状态是否可以参与检测。
		 * 只有本机状态为Fresh时，才会继续检查其他无人机。
		 */
		struct ConflictDetectionReport
		{
			// 本机状态的读取结果。
			StateReadStatus self_state_status =
				StateReadStatus::NotFound;

			/**
			 * @brief 与所有Fresh对方状态之间的CPA检测结果。
			 *
			 * 此处同时保留conflict=true和conflict=false的结果，
			 * 便于后续告警管理器判断“冲突产生”和“冲突解除”。
			 */
			std::vector<core::ConflictResult>
				conflict_results;

			// 因状态过期而跳过的无人机编号。
			std::vector<core::UavId> stale_peer_ids;

			// 因时间戳位于未来而跳过的无人机编号。
			std::vector<core::UavId> future_peer_ids;
		};

		/**
		 * @brief 基于状态缓存执行一次多无人机CPA冲突检测。
		 *
		 * 该服务负责连接UavStateCache和CpaConflictDetector：
		 * - 从缓存读取本机状态；
		 * - 遍历缓存中的其他无人机；
		 * - 排除本机、Stale状态和未来时间戳状态；
		 * - 对所有Fresh状态执行CPA检测；
		 * - 返回结构化检测报告。
		 *
		 * 该服务不依赖Mock通信或ZRDDS，可以独立测试。
		 */
		class ConflictDetectionService final
		{
		public:
			explicit ConflictDetectionService(
				const CpaConflictConfig& config =
				CpaConflictConfig()
			);

			/**
			 * @brief 执行一次批量冲突检测。
			 *
			 * @param state_cache 无人机状态缓存。
			 * @param self_id 当前检测节点所属的本机编号。
			 * @param now_ms 当前系统时间，单位为毫秒。
			 * @return 本次检测周期的状态和检测结果。
			 */
			ConflictDetectionReport detectAll(
				const UavStateCache& state_cache,
				core::UavId self_id,
				core::TimestampMs now_ms
			) const;

		private:
			// 将不同来源时间的状态统一投影到当前检测时刻。
			ConstantVelocityStateProjector state_projector_;

			// 实际执行TCPA和DCPA计算的检测器。
			CpaConflictDetector detector_;
		};

	} // namespace detection
} // namespace multi_uav