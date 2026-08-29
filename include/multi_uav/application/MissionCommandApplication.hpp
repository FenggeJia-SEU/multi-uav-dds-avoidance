#pragma once

#include <cstdint>

#include "multi_uav/application/IMissionCommandSource.hpp"

namespace multi_uav
{
	namespace application
	{

		/**
		 * @brief 当前节点的任务生命周期状态。
		 */
		enum class MissionExecutionState : std::uint8_t
		{
			Idle = 0,
			Running = 1,
			Paused = 2,
			ReturningHome = 3,
			Aborted = 4
		};

		/**
		 * @brief 单次任务指令处理结果。
		 */
		enum class MissionCommandStepStatus : std::uint8_t
		{
			// 当前没有可处理的有效任务指令。
			NoCommand = 0,

			// 指令符合当前状态转换规则并已应用。
			Applied = 1,

			// 收到了指令，但其状态转换或任务编号不合法。
			Rejected = 2
		};

		/**
		 * @brief 处理任务生命周期指令的应用层状态机。
		 *
		 * 该类不直接控制仿真器或真实无人机，只维护任务状态。
		 * 上层节点可根据 state() 的结果决定是否继续推进仿真、
		 * 暂停业务循环、返航或终止任务。
		 *
		 * source 为非拥有型引用，其生命周期必须长于本对象。
		 */
		class MissionCommandApplication
		{
		public:
			explicit MissionCommandApplication(
				IMissionCommandSource& source);

			/**
			 * @brief 取出并处理当前最新的有效任务指令。
			 *
			 * @param now_ms 当前业务时钟，单位为毫秒。
			 * @return 本次处理结果。
			 */
			MissionCommandStepStatus step(
				core::TimestampMs now_ms);

			/**
			 * @brief 返回当前任务生命周期状态。
			 */
			MissionExecutionState state() const;

			/**
			 * @brief 返回当前任务编号。
			 *
			 * 尚未开始任何任务时返回 0。
			 */
			std::uint64_t missionId() const;

		private:
			/**
			 * @brief 根据当前状态应用一条已经通过通信层校验的指令。
			 */
			bool apply(
				const core::MissionCommand& command);

			IMissionCommandSource& source_;
			MissionExecutionState state_;
			std::uint64_t mission_id_;
		};

	} // namespace application
} // namespace multi_uav