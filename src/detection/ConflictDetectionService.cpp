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
					 * Fresh状态进入CPA检测。
					 * conflict=false的结果也必须保留，
					 * 后续告警层需要据此生成解除消息。
					 */
					report.conflict_results.push_back(
						detector_.detect(
							self_state,
							peer_state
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