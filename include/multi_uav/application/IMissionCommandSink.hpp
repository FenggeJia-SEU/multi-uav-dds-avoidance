#pragma once

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace application
	{

		/**
         * @brief 与具体传输方式无关的任务指令发布端口。
         *
         * 上层业务只依赖该接口，不直接依赖 Mock、ZRDDS
         * 或其他具体通信实现。
         */
		class IMissionCommandSink
		{
		public:
			virtual ~IMissionCommandSink() = default;

			virtual bool publish(
				const core::MissionCommand& command) = 0;
		};

	} // namespace application
} // namespace multi_uav