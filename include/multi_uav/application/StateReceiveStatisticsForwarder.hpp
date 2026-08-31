#pragma once

#include "multi_uav/communication/IStateReceiveStatisticsSource.hpp"

namespace multi_uav
{
	namespace monitoring
	{
		class SystemStatusDataCollector;
	}

	namespace application
	{

		/**
		 * @brief 将通信层内部拒绝的 UAV_STATE 增量转入系统监控采集器。
		 *
		 * source 和 collector 均为非拥有引用，其生命周期必须长于本对象。
		 */
		class StateReceiveStatisticsForwarder
		{
		public:
			StateReceiveStatisticsForwarder(
				communication::IStateReceiveStatisticsSource& source,
				monitoring::SystemStatusDataCollector& collector);

			/**
			 * @brief 读取一次通信增量，并把其中的拒绝数量累加到监控采集器。
			 */
			communication::StateReceiveStatistics forward();

		private:
			communication::IStateReceiveStatisticsSource& source_;
			monitoring::SystemStatusDataCollector& collector_;
		};

	} // namespace application
} // namespace multi_uav
