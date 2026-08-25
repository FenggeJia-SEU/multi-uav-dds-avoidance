#include "multi_uav/detection/ConflictDetectionService.hpp"

namespace multi_uav
{
	namespace detection
	{

		ConflictDetectionService::ConflictDetectionService(
			const CpaConflictConfig& config
		)
			: detector_(config)
		{
		}

		ConflictDetectionReport
			ConflictDetectionService::detectAll(
				const UavStateCache& state_cache,
				core::UavId self_id,
				core::TimestampMs now_ms
			) const
		{
			ConflictDetectionReport report;

			// 报告中的全部对齐状态统一使用本次检测时刻。
			report.evaluation_timestamp_ms = now_ms;

			/*
			 * 一次性复制全部状态，后续检测不再重复访问共享缓存。
			 * 即使DDS回调同时更新缓存，本检测周期也使用同一份数据。
			 */
			const std::vector<UavStateSnapshotEntry> snapshot =
				state_cache.readSnapshot(now_ms);

			const UavStateSnapshotEntry* self_entry = nullptr;

			for (const UavStateSnapshotEntry& entry : snapshot)
			{
				if (entry.state.uav_id == self_id)
				{
					self_entry = &entry;
					break;
				}
			}

			if (self_entry == nullptr)
			{
				report.self_state_status =
					StateReadStatus::NotFound;

				return report;
			}

			report.self_state_status =
				self_entry->status;

			/*
             * 即使本机状态随后被判定为Stale或FutureTimestamp，
             * 仍保留它的原始来源时间用于诊断。
             */
			report.self_source_timestamp_ms =
				self_entry->state.timestamp_ms;

			/*
			 * 本机状态不是Fresh时，整个检测周期都不能继续。
			 */
			if (report.self_state_status !=
				StateReadStatus::Fresh)
			{
				return report;
			}

			core::UavState aligned_self_state;

			const StateProjectionStatus self_projection_status =
				state_projector_.projectTo(
					self_entry->state,
					now_ms,
					aligned_self_state
				);

			if (self_projection_status ==
				StateProjectionStatus::TargetBeforeState)
			{
				report.self_state_status =
					StateReadStatus::FutureTimestamp;

				return report;
			}

			/*
             * 只有本机状态Fresh且成功投影后，
             * 下游模块才允许使用aligned_self_state。
             */
			report.aligned_self_state =
				aligned_self_state;

			report.has_aligned_self_state = true;

			for (const UavStateSnapshotEntry& peer_entry : snapshot)
			{
				const core::UavId peer_id =
					peer_entry.state.uav_id;

				// 禁止本机与自身进行冲突检测。
				if (peer_id == self_id)
				{
					continue;
				}

				if (peer_entry.status ==
					StateReadStatus::Stale)
				{
					report.stale_peer_ids.push_back(
						peer_id
					);

					continue;
				}

				if (peer_entry.status ==
					StateReadStatus::FutureTimestamp)
				{
					report.future_peer_ids.push_back(
						peer_id
					);

					continue;
				}

				if (peer_entry.status !=
					StateReadStatus::Fresh)
				{
					continue;
				}

				core::UavState aligned_peer_state;

				const StateProjectionStatus
					peer_projection_status =
					state_projector_.projectTo(
						peer_entry.state,
						now_ms,
						aligned_peer_state
					);

				if (peer_projection_status ==
					StateProjectionStatus::TargetBeforeState)
				{
					report.future_peer_ids.push_back(
						peer_id
					);

					continue;
				}

				/*
                 * 将原始来源时间、对齐后的对方状态和
                 * 使用该状态计算的冲突结果绑定到同一元素。
                 * 下游避障模块不得再从共享缓存重新读取状态。
                 */
				PeerConflictEvaluation evaluation;

				evaluation.peer_source_timestamp_ms =
					peer_entry.state.timestamp_ms;

				evaluation.aligned_peer_state =
					aligned_peer_state;

				evaluation.conflict_result =
					detector_.detect(
						report.aligned_self_state,
						evaluation.aligned_peer_state
					);

				report.peer_evaluations.push_back(
					evaluation
				);
			}

			return report;
		}

	} // namespace detection
} // namespace multi_uav