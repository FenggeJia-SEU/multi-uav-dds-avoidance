#pragma once

#include <cstdint>
#include <map>
#include <mutex>

#include "multi_uav/monitoring/ISystemStatusDataSource.hpp"

namespace multi_uav
{
	namespace monitoring
	{

		/**
		 * @brief 监控采集器处理一条无人机状态后的结果。
		 */
		enum class StateObservationResult : std::uint8_t
		{
			// 状态有效且时间戳更新，已写入每机最新状态表。
			Accepted = 0,

			// 状态时间戳与当前缓存值相同，按重复数据丢弃。
			Duplicate = 1,

			// 状态时间戳早于当前缓存值，按乱序数据丢弃。
			OutOfOrder = 2,

			// UAV ID 或运动学字段非法，未写入状态表。
			Invalid = 3
		};

		/**
		 * @brief 线程安全地采集生成 SYSTEM_STATUS 所需的真实运行指标。
		 *
		 * 接收线程可以持续调用 recordState()，检测和避障线程可以记录
		 * 计算耗时，任务控制线程可以更新实验运行状态。监控应用每到发布
		 * 周期调用 readLatest()，取得一个一致快照。
		 *
		 * 无人机最新状态、累计丢弃数量和运行标志会跨读取保留；
		 * max_compute_time_ms 表示相邻两次读取之间的窗口最大值，读取后清零。
		 */
		class SystemStatusDataCollector final :
			public ISystemStatusDataSource
		{
		public:
			SystemStatusDataCollector();

			/**
			 * @brief 记录一条接收到的无人机状态。
			 *
			 * 每架无人机只保留时间戳最新的状态。重复、乱序和非法状态会被
			 * 拒绝，并自动累加到 dropped_state_count。
			 */
			StateObservationResult recordState(
				const core::UavState& state);

			/**
			 * @brief 累加由其他模块识别并丢弃的状态数量。
			 *
			 * 当通信层或状态缓存已经提前拒绝数据时，composition root 可调用
			 * 此接口补充统计。计数溢出时饱和在 uint64_t 最大值。
			 */
			void recordDroppedStates(std::uint64_t count = 1);

			/**
			 * @brief 记录一次算法单帧计算耗时，单位为毫秒。
			 *
			 * 仅保留当前统计窗口的最大值。负数、NaN 和无穷值会被拒绝。
			 */
			bool recordComputeTime(double compute_time_ms);

			// 更新任务或实验主循环是否正在运行。
			void setExperimentRunning(bool running);

			// 更新通信链路当前是否健康。
			void setCommunicationHealthy(bool healthy);

			/**
			 * @brief 返回一致的监控输入快照。
			 *
			 * 读取后只清零计算耗时窗口，不清除最新状态、运行标志和累计丢弃数。
			 */
			SystemStatusMonitoringInput readLatest() override;

			/**
			 * @brief 清空当前进程会话的全部采集状态。
			 *
			 * 监控节点重新启动或开始全新实验会话时调用。
			 */
			void reset();

		private:
			std::mutex mutex_;
			bool experiment_running_;
			bool communication_healthy_;
			std::map<core::UavId, core::UavState> latest_states_;
			std::uint64_t dropped_state_count_;
			double max_compute_time_ms_;
		};

	} // namespace monitoring
} // namespace multi_uav
