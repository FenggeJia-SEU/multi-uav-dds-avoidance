#pragma once

#include "multi_uav/application/StateReceiveStatisticsForwarder.hpp"
#include "multi_uav/application/UavStateIngestionService.hpp"
#include "multi_uav/monitoring/SystemStatusMonitoringApplication.hpp"

namespace multi_uav
{
	namespace application
	{

		/**
		 * @brief 一轮系统状态监控流水线的执行结果。
		 */
		struct SystemStatusMonitoringPipelineReport
		{
			// 本轮从通信队列摄取并写入检测、监控缓存的状态分类结果。
			UavStateIngestionReport ingestion;

			// 本轮从通信实现取出的接收增量统计。
			communication::StateReceiveStatistics receive_statistics;

			// 本轮 SYSTEM_STATUS 周期调度和发布结果。
			monitoring::SystemStatusMonitoringStepResult monitoring_result =
				monitoring::SystemStatusMonitoringStepResult::NotDue;
		};

		/**
		 * @brief 按固定顺序执行 UAV_STATE 摄取、通信统计转发和系统状态发布。
		 *
		 * 主循环可以按 UAV_STATE 接收频率持续调用 step()。监控应用会在内部
		 * 保持 1 Hz 周期，因此未到发布时刻仍会完成状态摄取和统计转发，但
		 * 不会读取监控快照或发布 SYSTEM_STATUS。
		 *
		 * 三个依赖均为非拥有引用，其生命周期必须长于本流水线。
		 */
		class SystemStatusMonitoringPipeline
		{
		public:
			SystemStatusMonitoringPipeline(
				UavStateIngestionService& ingestion_service,
				StateReceiveStatisticsForwarder& statistics_forwarder,
				monitoring::SystemStatusMonitoringApplication&
					monitoring_application);

			SystemStatusMonitoringPipelineReport step(
				core::TimestampMs now_ms);

		private:
			UavStateIngestionService& ingestion_service_;
			StateReceiveStatisticsForwarder& statistics_forwarder_;
			monitoring::SystemStatusMonitoringApplication&
				monitoring_application_;
		};

	} // namespace application
} // namespace multi_uav
