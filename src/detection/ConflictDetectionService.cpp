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
			core::UavState self_state;

			/*
			 * 本机状态是整个检测周期的计算基准。
			 * 如果本机状态不存在、过期或位于未来，
			 * 就不能继续计算与其他无人机的相对运动。
			 */
			report.self_state_status =
				state_cache.readFresh(
					self_id,
					now_ms,
					self_state
				);

			if (report.self_state_status !=
				StateReadStatus::Fresh)
			{
				return report;
			}

			/*
             * 本机状态虽然Fresh，但它的来源时间可能早于now_ms。
             * 在计算相对位置前，先将其投影到本次检测时刻。
             */
			core::UavState aligned_self_state;

			const StateProjectionStatus self_projection_status =
				state_projector_.projectTo(
					self_state,
					now_ms,
					aligned_self_state
				);

			/*
			 * readFresh已经排除了未来时间戳，因此正常情况下
			 * 不会出现TargetBeforeState。此处保留防御性检查。
			 */
			if (self_projection_status ==
				StateProjectionStatus::TargetBeforeState)
			{
				report.self_state_status =
					StateReadStatus::FutureTimestamp;

				return report;
			}

			const std::vector<core::UavId> known_uav_ids =
				state_cache.knownUavIds();

			for (const core::UavId peer_id : known_uav_ids)
			{
				// 禁止本机与自身进行冲突检测。
				if (peer_id == self_id)
				{
					continue;
				}

				core::UavState peer_state;

				const StateReadStatus peer_status =
					state_cache.readFresh(
						peer_id,
						now_ms,
						peer_state
					);

				if (peer_status == StateReadStatus::Fresh)
				{
					/*
					 * 将对方状态投影到与本机相同的now_ms，
					 * 避免使用不同来源时刻的位置直接计算CPA。
					 */
					core::UavState aligned_peer_state;

					const StateProjectionStatus
						peer_projection_status =
						state_projector_.projectTo(
							peer_state,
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
					 * conflict=false的结果也必须保留，
					 * 后续告警层需要据此生成解除消息。
					 */
					report.conflict_results.push_back(
						detector_.detect(
							aligned_self_state,
							aligned_peer_state
						)
					);
				}
				else if (peer_status ==
					StateReadStatus::Stale)
				{
					report.stale_peer_ids.push_back(
						peer_id
					);
				}
				else if (peer_status ==
					StateReadStatus::FutureTimestamp)
				{
					report.future_peer_ids.push_back(
						peer_id
					);
				}
			}

			return report;
		}

	} // namespace detection
} // namespace multi_uav