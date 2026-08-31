#include "multi_uav/application/UavStateIngestionService.hpp"

#include "multi_uav/communication/ICommunication.hpp"
#include "multi_uav/detection/UavStateCache.hpp"
#include "multi_uav/monitoring/SystemStatusDataCollector.hpp"

namespace multi_uav
{
	namespace application
	{

		UavStateIngestionService::UavStateIngestionService(
			communication::ICommunication& communication,
			detection::UavStateCache& state_cache,
			monitoring::SystemStatusDataCollector& monitoring_collector)
			: communication_(communication),
			  state_cache_(state_cache),
			  monitoring_collector_(monitoring_collector)
		{
		}

		UavStateIngestionReport UavStateIngestionService::step()
		{
			// 通信队列具有 take 语义，因此一轮只能在这里统一取数一次。
			const std::vector<core::UavState> states =
				communication_.takeReceivedStates();

			return ingestBatch(states);
		}

		UavStateIngestionReport UavStateIngestionService::ingestBatch(
			const std::vector<core::UavState>& states)
		{
			UavStateIngestionReport report;
			report.received_count = states.size();

			for (const core::UavState& state : states)
			{
				// UavStateCache 当前允许 ID 0；应用层在写入前补充该契约校验。
				if (state.uav_id == 0)
				{
					++report.invalid_count;
					monitoring_collector_.recordDroppedStates();
					continue;
				}

				const detection::StateUpdateStatus update_status =
					state_cache_.update(state);

				switch (update_status)
				{
				case detection::StateUpdateStatus::Inserted:
					++report.inserted_count;
					break;

				case detection::StateUpdateStatus::Updated:
					++report.updated_count;
					break;

				case detection::StateUpdateStatus::Duplicate:
					++report.duplicate_count;
					monitoring_collector_.recordDroppedStates();
					continue;

				case detection::StateUpdateStatus::OutOfOrder:
					++report.out_of_order_count;
					monitoring_collector_.recordDroppedStates();
					continue;

				case detection::StateUpdateStatus::InvalidState:
				default:
					++report.invalid_count;
					monitoring_collector_.recordDroppedStates();
					continue;
				}

				// 只有检测缓存接受的状态才进入监控最新状态表。
				const monitoring::StateObservationResult observation =
					monitoring_collector_.recordState(state);

				if (observation !=
					monitoring::StateObservationResult::Accepted)
				{
					// recordState() 已自动累计该次不一致对应的丢弃数。
					++report.monitoring_mismatch_count;
				}
			}

			return report;
		}

	} // namespace application
} // namespace multi_uav
