#pragma once

#include "multi_uav/application/IMissionCommandSink.hpp"

namespace multi_uav
{
	namespace communication
	{
		class ICommunication;
	}

	namespace application
	{

		/**
         * @brief 将应用层任务指令转发给公共通信接口。
         *
         * 该适配器不负责校验、缓存或路由任务指令，只负责把
         * publish() 调用转发到 ICommunication。
         *
         * communication 为非拥有型引用，其生命周期必须长于本对象。
         */
		class CommunicationMissionCommandSink final :
			public IMissionCommandSink
		{
		public:
			explicit CommunicationMissionCommandSink(
				communication::ICommunication& communication);

			bool publish(
				const core::MissionCommand& command) override;

		private:
			// 实际执行任务指令发布的公共通信对象。
			communication::ICommunication& communication_;
		};

	} // namespace application
} // namespace multi_uav