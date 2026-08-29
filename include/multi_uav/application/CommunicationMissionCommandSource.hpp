#pragma once

#include "multi_uav/application/IMissionCommandSource.hpp"

namespace multi_uav
{
	namespace communication
	{
		class ICommunication;
	}

	namespace application
	{

		/**
		 * @brief 从公共通信接口获取最新任务指令。
		 *
		 * 该适配器不重复实现有效期、序列号和一次性消费逻辑，
		 * 这些行为统一由 ICommunication 的具体实现负责。
		 *
		 * communication 为非拥有型引用，其生命周期必须长于本对象。
		 */
		class CommunicationMissionCommandSource final :
			public IMissionCommandSource
		{
		public:
			explicit CommunicationMissionCommandSource(
				communication::ICommunication& communication);

			bool takeLatest(
				core::TimestampMs now_ms,
				core::MissionCommand& output_command) override;

		private:
			// 实际提供任务指令接收能力的公共通信对象。
			communication::ICommunication& communication_;
		};

	} // namespace application
} // namespace multi_uav