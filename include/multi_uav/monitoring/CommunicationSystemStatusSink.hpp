#pragma once

#include "multi_uav/monitoring/ISystemStatusSink.hpp"

namespace multi_uav
{
	namespace communication
	{
		class ICommunication;
	}

	namespace monitoring
	{

		/**
		 * @brief 将系统状态快照原样转发给统一通信接口。
		 *
		 * 该适配器不修改状态字段，也不参与健康等级计算，只负责调用
		 * ICommunication::publishSystemStatus() 并返回通信层结果。
		 */
		class CommunicationSystemStatusSink final :
			public ISystemStatusSink
		{
		public:
			explicit CommunicationSystemStatusSink(
				communication::ICommunication& communication);

			bool publish(
				const core::SystemStatus& status) override;

		private:
			communication::ICommunication& communication_;
		};

	} // namespace monitoring
} // namespace multi_uav
