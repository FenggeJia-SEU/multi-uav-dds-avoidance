#include "multi_uav/application/CommunicationMissionCommandSink.hpp"

#include "multi_uav/communication/ICommunication.hpp"

namespace multi_uav
{
	namespace application
	{
		/**
         * @brief 创建任务指令发布适配器。
         */
		CommunicationMissionCommandSink::
			CommunicationMissionCommandSink(
				communication::ICommunication& communication)
			: communication_(communication)
		{
		}

		/**
         * @brief 原样转发任务指令和通信层返回值。
         */
		bool CommunicationMissionCommandSink::publish(
			const core::MissionCommand& command)
		{
			return communication_.publishMissionCommand(command);
		}

	} // namespace application
} // namespace multi_uav