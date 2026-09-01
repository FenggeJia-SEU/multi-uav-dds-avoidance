#pragma once

#include <vector>

#include "multi_uav/core/Types.hpp"

namespace multi_uav
{
	namespace simulation
	{

		// 只描述初始几何，不包含 Planner、任务生命周期或通信策略。
		enum class ScenarioType
		{
			HeadOn,
			Crossing,
			Overtaking,
			ThreeUavConvergence
		};

		struct ScenarioConfig
		{
			core::TimestampMs initial_timestamp_ms = 0;
			core::Position3D center;

			// 对头/交叉/汇聚：起点到中心的距离；追越：后机到前机的距离。
			double initial_distance_m = 20.0;

			// 初始实际速度大小，不代表运行期间持续提供 preferred velocity。
			double speed_mps = 2.0;

			// 仅追越场景使用；必须满足 0 < lead_speed_mps < speed_mps。
			double lead_speed_mps = 1.0;
		};

		class ScenarioFactory final
		{
		public:
			/**
			 * @brief 生成可直接传入 KinematicSimulator 的初始状态。
			 *
			 * uav_ids 顺序保持不变；三机汇聚要求 3 个 ID，其他场景要求 2 个。
			 * ID 必须非零且互不相同，所有无人机共用初始时间戳和 ENU 高度。
			 * 追越场景中第一个 ID 是后机，第二个 ID 是前机。
			 *
			 * 不创建/推进模拟器，不生成 AvoidanceCommand 或 MissionCommand。
			 * dt 和速度限幅仍由 KinematicSimulatorConfig 决定；若限速小于
			 * 初始速度，实际相遇时间会改变。任务恢复由 application/mission 负责。
			 *
			 * @throws std::invalid_argument 配置、ID 或场景类型无效。
			 * @throws std::overflow_error 生成坐标溢出。
			 */
			static std::vector<core::UavState> create(
				ScenarioType type,
				const std::vector<core::UavId>& uav_ids,
				const ScenarioConfig& config);
		};

	} // namespace simulation
} // namespace multi_uav
