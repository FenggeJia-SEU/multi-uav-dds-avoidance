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
				 * 同时保留冲突与非冲突结果，
				 * 供后续告警生命周期判断使用。
				 */
				report.conflict_results.push_back(
					detector_.detect(
						aligned_self_state,
						aligned_peer_state
					)
				);
			}

			return report;
		}

	} // namespace detection
} // namespace multi_uav