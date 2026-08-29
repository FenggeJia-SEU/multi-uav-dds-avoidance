#include "multi_uav/application/CommunicationMissionCommandSource.hpp"

#include "multi_uav/communication/ICommunication.hpp"

namespace multi_uav
{
	namespace application
	{
		/**
		 * @brief 创建任务指令接收适配器。
		 */
		CommunicationMissionCommandSource::
			CommunicationMissionCommandSource(
				communication::ICommunication& communication)
			: communication_(communication)
		{
		}

		/**
		 * @brief 原样转发业务时钟、输出对象和通信层返回值。
		 */
		bool CommunicationMissionCommandSource::takeLatest(
			core::TimestampMs now_ms,
			core::MissionCommand& output_command)
		{
			return communication_.takeLatestMissionCommand(
				now_ms,
				output_command);
		}

	} // namespace application
} // namespace multi_uav