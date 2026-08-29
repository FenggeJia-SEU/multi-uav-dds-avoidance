#pragma once

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace application
	{

		/**
         * @brief 与具体传输方式无关的任务指令接收端口。
         *
         * 接收端只返回当前尚未处理且在 now_ms 时刻有效的
         * 最新任务指令。
         */
		class IMissionCommandSource
		{
		public:
			virtual ~IMissionCommandSource() = default;

			/**
             * @brief 取出当前最新的有效任务指令。
             *
             * 该接口采用一次性消费语义。成功返回后，同一条指令
             * 不会再次返回。来自未来或已经过期的指令由通信层拒绝。
             *
             * @param now_ms 当前业务时钟，单位为毫秒。
             * @param output_command 用于接收任务指令的输出对象。
             * @return 成功取出有效指令返回 true，否则返回 false。
             */
			virtual bool takeLatest(
				core::TimestampMs now_ms,
				core::MissionCommand& output_command) = 0;
		};

	} // namespace application
} // namespace multi_uav