#pragma once

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace monitoring
	{

		/**
		 * @brief 监控应用发布单次系统状态快照的输出接口。
		 *
		 * 返回值直接表示本次发布是否成功，监控应用据此向调用方报告
		 * Published 或 PublishFailed。
		 */
		class ISystemStatusSink
		{
		public:
			virtual ~ISystemStatusSink() = default;

			virtual bool publish(
				const core::SystemStatus& status) = 0;
		};

	} // namespace monitoring
} // namespace multi_uav
