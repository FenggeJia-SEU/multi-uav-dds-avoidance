#pragma once

#include <cstdint>

#include "multi_uav/monitoring/ISystemStatusDataSource.hpp"
#include "multi_uav/monitoring/ISystemStatusSink.hpp"

namespace multi_uav
{
	namespace monitoring
	{

		struct SystemStatusMonitoringConfig
		{
			// 当前监控发布节点的唯一编号，同时对应 SYSTEM_STATUS 的 DDS Key。
			std::uint32_t reporter_id = 0;

			// 相邻两次系统状态发布尝试之间的最小时间间隔。
			core::TimestampMs publish_period_ms = 1000;

			// 状态年龄大于该阈值时，将对应无人机计入 stale_uav_count。
			core::TimestampMs stale_after_ms = 300;

			// 算法最大单帧耗时超过该预算时，系统至少降级为 DEGRADED。
			double compute_time_budget_ms = 100.0;

			// 过期无人机数量达到该值时，系统升级为 CRITICAL。
			std::uint32_t critical_stale_uav_count = 2;
		};

		enum class SystemStatusMonitoringStepResult : std::uint8_t
		{
			// 距离上次发布尚未达到配置周期，本轮不读取也不发布快照。
			NotDue = 0,

			// 已生成并成功发布一条系统状态。
			Published = 1,

			// 已生成状态，但 Sink 未能成功发布。
			PublishFailed = 2
		};

		/**
		 * @brief 汇总系统健康指标，并默认以 1 Hz 发布 SYSTEM_STATUS。
		 *
		 * source 和 sink 均为非拥有引用，其生命周期必须长于本对象。
		 * 首次调用 step() 时立即发布，此后按照配置周期发布；若检测到
		 * 系统时钟倒退，则立即开启一个新的发布周期，避免长时间停发。
		 */
		class SystemStatusMonitoringApplication
		{
		public:
			SystemStatusMonitoringApplication(
				const SystemStatusMonitoringConfig& config,
				ISystemStatusDataSource& source,
				ISystemStatusSink& sink);

			SystemStatusMonitoringStepResult step(
				core::TimestampMs now_ms);

		private:
			core::SystemStatus buildStatus(
				const SystemStatusMonitoringInput& input,
				core::TimestampMs now_ms,
				std::uint64_t sequence_number) const;

			SystemStatusMonitoringConfig config_;
			ISystemStatusDataSource& source_;
			ISystemStatusSink& sink_;
			bool has_publish_attempt_;
			core::TimestampMs last_publish_attempt_ms_;
			std::uint64_t next_sequence_number_;
		};

	} // namespace monitoring
} // namespace multi_uav
