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
         * @brief 碰撞告警风险等级。
         */
		enum class CollisionRiskLevel : std::uint8_t
		{
			NONE = 0,
			WARNING = 1,
			CRITICAL = 2
		};

		/**
		 * @brief 通过通信层发布的无人机碰撞告警。
		 *
		 * 每个 self_id 和 peer_id 组合表示一个独立告警实例。
		 * sequence_number 用于识别更新、重复消息和乱序消息。
		 */
		struct CollisionAlert
		{
			// 发布告警的本机无人机编号，同时是 DDS Key。
			UavId self_id = 0;

			// 与本机存在潜在冲突的对方无人机编号，同时是 DDS Key。
			UavId peer_id = 0;

			// 当前告警实例的单调递增序号。
			std::uint64_t sequence_number = 0;

			// 告警生成时刻，单位为毫秒。
			TimestampMs alert_timestamp_ms = 0;

			// 本机状态数据的来源时间，单位为毫秒。
			TimestampMs self_state_timestamp_ms = 0;

			// 对方状态数据的来源时间，单位为毫秒。
			TimestampMs peer_state_timestamp_ms = 0;

			// 当前冲突是否仍然存在。
			bool active = false;

			// 当前告警的风险等级。
			CollisionRiskLevel risk_level =
				CollisionRiskLevel::NONE;

			// 预计到达最近点的时间，单位为秒。
			double tcpa_s = 0.0;

			// 最近点处的三维间隔，单位为米。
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

		/**
         * @brief 任务生命周期控制类型。
         *
         * MISSION_COMMAND 只负责任务级控制，不承载速度或航点，
         * 避免与 AVOIDANCE_COMMAND 的实时速度控制职责重叠。
         */
		enum class MissionCommandType : std::uint8_t
		{
			NONE = 0,
			START = 1,
			PAUSE = 2,
			RESUME = 3,
			ABORT = 4,
			RETURN_HOME = 5
		};

		/**
		 * @brief 队长节点发布的任务生命周期控制指令。
		 *
		 * target_uav_id 为 0 时表示广播，非 0 时表示指定无人机。
		 * sequence_number 在同一队长发布会话中全局单调递增，
		 * 接收端据此拒绝重复或乱序指令。
		 */
		struct MissionCommand
		{
			// 目标无人机编号；0 表示广播给全部无人机。
			UavId target_uav_id = 0;

			// 当前指令所属的任务编号；0 表示无有效任务。
			std::uint64_t mission_id = 0;

			// 队长发布会话中的全局递增序号。
			std::uint64_t sequence_number = 0;

			// 指令生成时间，单位为毫秒。
			TimestampMs timestamp_ms = 0;

			// 指令失效时间，单位为毫秒。
			TimestampMs valid_until_ms = 0;

			// 任务生命周期控制类型。
			MissionCommandType command_type =
				MissionCommandType::NONE;
		};

		/**
         * @brief 系统整体健康等级。
         */
		enum class SystemHealthLevel : std::uint8_t
		{
			UNKNOWN = 0,
			HEALTHY = 1,
			DEGRADED = 2,
			CRITICAL = 3
		};

		/**
		 * @brief 监控节点周期发布的系统运行状态。
		 *
		 * 本结构只描述通信和实验运行健康状态，不重复承载无人机轨迹、
		 * 碰撞告警详情或任务控制状态。
		 *
		 * 每个 reporter_id 表示一个独立状态发布实例。
		 * sequence_number 在同一个 reporter_id 下必须单调递增。
		 */
		struct SystemStatus
		{
			// 状态发布节点标识，同时作为 DDS Key；0 表示无效发布者。
			std::uint32_t reporter_id = 0;

			// 当前发布节点单调递增的状态序列号。
			std::uint64_t sequence_number = 0;

			// 当前系统状态生成时间，单位为毫秒。
			TimestampMs timestamp_ms = 0;

			// 系统整体健康等级。
			SystemHealthLevel health_level =
				SystemHealthLevel::UNKNOWN;

			// 实验或仿真主循环当前是否正在运行。
			bool experiment_running = false;

			// DDS 通信链路当前是否健康。
			bool communication_healthy = false;

			// 当前能够正常提供状态的无人机数量。
			std::uint32_t active_uav_count = 0;

			// 当前状态数据已经过期的无人机数量。
			std::uint32_t stale_uav_count = 0;

			// 累计丢弃、重复或乱序的 UAV_STATE 样本数量。
			std::uint64_t dropped_state_count = 0;

			// 当前所有无人机状态中的最大数据年龄，单位为毫秒。
			TimestampMs max_state_age_ms = 0;

			// 当前统计窗口内最大的单帧计算耗时，单位为毫秒。
			double max_compute_time_ms = 0.0;
		};

	} // namespace core
} // namespace multi_uav
