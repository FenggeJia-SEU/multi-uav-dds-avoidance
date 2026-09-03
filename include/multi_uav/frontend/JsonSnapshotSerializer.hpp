#pragma once

#include <string>

#include "multi_uav/frontend/ReadonlyFrontendGateway.hpp"

namespace multi_uav
{
	namespace frontend
	{

		class JsonSnapshotSerializer
		{
		public:

			/**
			 * @brief 将 FrontendSnapshot 转换为 JSON 字符串。
			 *
			 * 当前为只读展示用途，不负责网络传输。
			 */
			static std::string serialize(
				const FrontendSnapshot& snapshot);

		};


	} // namespace frontend
} // namespace multi_uav