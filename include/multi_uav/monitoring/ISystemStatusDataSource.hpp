#pragma once

#include <cstdint>
#include <vector>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace monitoring
	{

		/**
		 * @brief 系统监控的一次传输无关输入快照。
		 *
		 * latest_uav_states 中每架无人机至多保留一条最新状态；监控应用以
		 * step() 传入的当前时刻为基准计算状态年龄。dropped_state_count
		 * 表示当前进程会话内累计丢弃的状态数量，不会在每次读取后清零。
		 */
		struct SystemStatusMonitoringInput
		{
			// 当前任务或实验主循环是否正在运行。
			bool experiment_running = false;

			// 通信链路当前是否能够正常收发数据。
			bool communication_healthy = false;

			// 每架已知无人机的最新状态，由监控应用统一计算新鲜度。
			std::vector<core::UavState> latest_uav_states;

			// 当前进程会话内重复、乱序或无效状态的累计丢弃数量。
			std::uint64_t dropped_state_count = 0;

			// 当前统计周期内算法单帧计算耗时的最大值，单位为毫秒。
			double max_compute_time_ms = 0.0;
		};

		/**
		 * @brief 监控应用读取最新监控数据的输入接口。
		 *
		 * 具体实现可以从状态缓存、通信统计和算法计时器中构造快照，
		 * 但该接口本身不依赖 Mock、ZRDDS 或具体仿真实现。
		 */
		class ISystemStatusDataSource
		{
		public:
			virtual ~ISystemStatusDataSource() = default;

			virtual SystemStatusMonitoringInput readLatest() = 0;
		};

	} // namespace monitoring
} // namespace multi_uav
