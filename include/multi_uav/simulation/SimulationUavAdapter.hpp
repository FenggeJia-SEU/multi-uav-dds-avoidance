#pragma once

#include "multi_uav/platform/IUavPlatform.hpp"
#include "multi_uav/simulation/ISimulationControl.hpp"
#include "multi_uav/simulation/KinematicSimulator.hpp"

namespace multi_uav
{
	namespace simulation
	{

		/**
		 * @brief Platform adapter backed by a deterministic kinematic simulator.
		 *
		 * Commands are accepted independently from simulation time advancement.
		 * Both active and inactive commands execute their desired_velocity.
		 */
		class SimulationUavAdapter final :
			public platform::IUavPlatform,
			public ISimulationControl
		{
		public:
			explicit SimulationUavAdapter(KinematicSimulator& simulator);

			bool readState(core::UavState& state) override;

			bool applyCommand(
				const core::AvoidanceCommand& command
			) override;

            /**
             * @brief 使用统一业务时钟接收命令，适用于暂停后仿真时钟落后的节点。
             *
             * 不改写命令的检测时间戳，不推进时间；旧的单参数接口保持原有语义。
             */
            bool applyCommand(
                const core::AvoidanceCommand& command,
                core::TimestampMs now_ms);

            // 只读检查缓存，复用接收时的校验规则；不续期、不自行实施停车策略。
            bool hasFreshCommand(core::TimestampMs now_ms) const;

			bool reset(
				const core::UavState& state
			) override;

			bool step() override;

        private:
            bool isCommandAcceptable(
                const core::AvoidanceCommand& command,
                core::TimestampMs now_ms) const;

			KinematicSimulator& simulator_;
			core::AvoidanceCommand latest_command_;
		};

	} // namespace simulation
} // namespace multi_uav
