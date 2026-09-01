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

		// 恢复场景包含任务目标，不属于仅描述初始几何的 ScenarioType。
		struct RecoveryScenarioConfig
		{
			core::TimestampMs initial_timestamp_ms = 0;
			core::Position3D center;
			double start_distance_m = 50.0;
			double goal_distance_m = 50.0;
			double cruise_speed_mps = 5.0;
		};

		struct RecoveryScenarioUav
		{
			core::UavState initial_state;
			core::Velocity3D preferred_velocity;
			core::Position3D goal_position;
		};

		struct RecoveryScenario
		{
			std::vector<RecoveryScenarioUav> uavs;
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

			/**
			 * @brief 生成双机对头、避障后继续飞向对侧目标的标准任务场景。
			 *
			 * 要求两个非零且互不相同的 ID。返回顺序与 uav_ids 一致；第一架
			 * 从中心西侧向东飞，第二架从东侧向西飞，目标位于中心对侧。
			 * 工厂只提供确定性初始状态、期望速度和目标，不运行 Planner、
			 * 仿真时钟或任务状态机。
			 *
			 * @throws std::invalid_argument 配置或 ID 无效，或坐标精度导致重合。
			 * @throws std::overflow_error 生成坐标溢出。
			 */
			static RecoveryScenario createPostAvoidanceRecovery(
				const std::vector<core::UavId>& uav_ids,
				const RecoveryScenarioConfig& config = RecoveryScenarioConfig());
		};

	} // namespace simulation
} // namespace multi_uav
