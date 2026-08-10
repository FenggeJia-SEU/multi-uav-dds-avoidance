#pragma once

#include <cstdint>

namespace multi_uav
{
	namespace core
	{

		/**
		 * @brief 无人机唯一编号类型。
		 *
		 * 每架无人机在同一任务中必须拥有不同的编号。
		 */
		using UavId = std::uint32_t;

		/**
		 * @brief 毫秒级时间戳类型。
		 *
		 * 所有通信、状态和指令统一使用毫秒作为时间单位。
		 */
		using TimestampMs = std::uint64_t;

		/**
		 * @brief 局部 ENU 坐标系中的三维位置。
		 *
		 * 核心算法统一使用局部直角坐标系：
		 * - east_m：向东为正，单位为米；
		 * - north_m：向北为正，单位为米；
		 * - up_m：向上为正，单位为米。
		 *
		 * GPS、经纬度等外部坐标必须先转换为 ENU 坐标，
		 * 再传入冲突检测和避障模块。
		 */
		struct Position3D
		{
			double east_m = 0.0;
			double north_m = 0.0;
			double up_m = 0.0;
		};

		/**
		 * @brief 局部 ENU 坐标系中的三维速度。
		 *
		 * 三个方向的速度单位均为米每秒。
		 */
		struct Velocity3D
		{
			double east_mps = 0.0;
			double north_mps = 0.0;
			double up_mps = 0.0;
		};

		/**
		 * @brief 单架无人机在某个时刻的运动状态。
		 *
		 * 该结构是 DDS 通信、Mock 通信、冲突检测和
		 * 避障决策共同使用的基础数据类型。
		 */
		struct UavState
		{
			// 无人机唯一编号。
			UavId uav_id = 0;

			// 状态生成时刻，单位为毫秒。
			TimestampMs timestamp_ms = 0;

			// 无人机当前位置，单位为米。
			Position3D position;

			// 无人机当前速度，单位为米每秒。
			Velocity3D velocity;
		};

		/**
		 * @brief 两架无人机之间的冲突检测结果。
		 */
		struct ConflictResult
		{
			// 本机编号。
			UavId self_id = 0;

			// 对方无人机编号。
			UavId peer_id = 0;

			// 是否满足设定的冲突判定条件。
			bool conflict = false;

			// 到达最近点所需时间，单位为秒。
			double tcpa_s = 0.0;

			// 最近点处的三维距离，单位为米。
			double dcpa_3d_m = 0.0;

			// 最近点处的水平间隔，单位为米。
			double horizontal_separation_m = 0.0;

			// 最近点处的垂直间隔绝对值，单位为米。
			double vertical_separation_m = 0.0;
		};

		/**
		 * @brief 避障模块生成的速度控制指令。
		 *
		 * 当前阶段采用“期望速度”作为算法输出。
		 * 后续可由飞控适配层转换成具体的飞控命令。
		 */
		struct AvoidanceCommand
		{
			// 接收该指令的无人机编号。
			UavId uav_id = 0;

			// 指令生成时刻，单位为毫秒。
			TimestampMs timestamp_ms = 0;

			// 是否需要执行避障动作。
			bool active = false;

			// ORCA等避障算法计算得到的期望速度。
			Velocity3D desired_velocity;
		};

	} // namespace core
} // namespace multi_uav