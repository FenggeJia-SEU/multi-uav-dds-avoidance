#include "multi_uav/application/SystemStatusMonitoringPipeline.hpp"

namespace multi_uav
{
	namespace application
	{

		SystemStatusMonitoringPipeline::
			SystemStatusMonitoringPipeline(
				UavStateIngestionService& ingestion_service,
				StateReceiveStatisticsForwarder& statistics_forwarder,
				monitoring::SystemStatusMonitoringApplication&
					monitoring_application)
			: ingestion_service_(ingestion_service),
			  statistics_forwarder_(statistics_forwarder),
			  monitoring_application_(monitoring_application)
		{
		}

		SystemStatusMonitoringPipelineReport
			SystemStatusMonitoringPipeline::step(
				core::TimestampMs now_ms)
		{
			SystemStatusMonitoringPipelineReport report;

			// 先更新最新状态，再转入通信层拒绝数，确保到期快照包含本轮全部输入。
			report.ingestion = ingestion_service_.step();
			report.receive_statistics = statistics_forwarder_.forward();
			report.monitoring_result =
				monitoring_application_.step(now_ms);

			return report;
		}

	} // namespace application
} // namespace multi_uav
