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
         * @brief 单架对方无人机的一次冲突检测输出。
         *
         * aligned_peer_state和conflict_result来自同一状态快照，
         * 并使用相同的evaluation_timestamp_ms作为时间基准。
         *
         * peer_source_timestamp_ms保留DDS状态的原始来源时间，
         * 供后续适配层计算通信状态年龄。不能使用
         * aligned_peer_state.timestamp_ms计算消息年龄，因为
         * 对齐后的时间戳已经被更新为本次检测时刻。
         */
		struct PeerConflictEvaluation
		{
			// 对方状态在时间对齐前的原始来源时间。
			core::TimestampMs peer_source_timestamp_ms = 0;

			// 投影到本次检测时刻的对方状态。
			core::UavState aligned_peer_state;

			// 使用上述对齐状态计算得到的冲突结果。
			core::ConflictResult conflict_result;
		};

		/**
         * @brief 一次多无人机冲突检测周期的输出结果。
         *
         * self_state_status表示本机状态是否可以参与检测。
         * 只有本机状态为Fresh并完成时间对齐时，
         * has_aligned_self_state才为true。
         */
		struct ConflictDetectionReport
		{
			// 本次检测周期统一使用的目标时间。
			core::TimestampMs evaluation_timestamp_ms = 0;

			// 本机状态的读取结果。
			StateReadStatus self_state_status =
				StateReadStatus::NotFound;

			/**
			 * @brief 是否包含有效的aligned_self_state。
			 *
			 * 项目使用C++14，不能直接使用std::optional，
			 * 因此通过该字段明确表示对齐本机状态是否有效。
			 */
			bool has_aligned_self_state = false;

			// 本机状态在时间对齐前的原始来源时间。
			core::TimestampMs self_source_timestamp_ms = 0;

			// 投影到本次检测时刻的本机状态。
			core::UavState aligned_self_state;

			/**
			 * @brief 与所有Fresh对方状态之间的检测输出。
			 *
			 * 每个元素将aligned_peer_state与对应的
			 * conflict_result绑定，避免下游模块重新读取缓存
			 * 后混用不同时间基准的数据。
			 *
			 * 此处同时保留conflict=true和conflict=false的结果，
			 * 便于后续告警管理器判断冲突产生和冲突解除。
			 */
			std::vector<PeerConflictEvaluation>
				peer_evaluations;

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