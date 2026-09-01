#include "multi_uav/simulation/SimulationUavAdapter.hpp"

#include <cmath>
#include <exception>

namespace multi_uav
{
	namespace simulation
	{

		namespace
		{
			// 必须与 AVOIDANCE_COMMAND 的 DDS Lifespan 保持一致。
			const core::TimestampMs kMaxAvoidanceCommandAgeMs = 300;

			bool isFiniteVelocity(const core::Velocity3D& velocity)
			{
				return std::isfinite(velocity.east_mps) &&
					std::isfinite(velocity.north_mps) &&
					std::isfinite(velocity.up_mps);
			}

			core::AvoidanceCommand commandFromState(
				const core::UavState& state)
			{
				core::AvoidanceCommand command;
				command.uav_id = state.uav_id;
				command.timestamp_ms = state.timestamp_ms;
				command.active = false;
				command.desired_velocity = state.velocity;
				return command;
			}

		} // namespace

		SimulationUavAdapter::SimulationUavAdapter(
			KinematicSimulator& simulator)
			: simulator_(simulator),
			latest_command_(commandFromState(simulator.state()))
		{
		}

		bool SimulationUavAdapter::readState(core::UavState& state)
		{
			state = simulator_.state();
			return true;
		}

        bool SimulationUavAdapter::applyCommand(
            const core::AvoidanceCommand& command)
        {
            // 保留 IUavPlatform 原接口：未显式提供业务时钟时，仍以仿真时间校验。
            return applyCommand(command, simulator_.state().timestamp_ms);
        }

        bool SimulationUavAdapter::applyCommand(
            const core::AvoidanceCommand& command,
            core::TimestampMs now_ms)
        {
            if (!isCommandAcceptable(command, now_ms))
            {
                return false;
            }
            latest_command_ = command;
            return true;
        }

        bool SimulationUavAdapter::hasFreshCommand(core::TimestampMs now_ms) const
        {
            return isCommandAcceptable(latest_command_, now_ms);
        }

        bool SimulationUavAdapter::isCommandAcceptable(
            const core::AvoidanceCommand& command,
            core::TimestampMs now_ms) const
        {
            if (command.uav_id != simulator_.state().uav_id ||
                !isFiniteVelocity(command.desired_velocity))
            {
                return false;
            }

            // 先拒绝未来指令，再做无符号减法，避免下溢。
            // 接收与缓存检查共用这一处规则，300 ms 仍有效，301 ms 起失效。
            if (command.timestamp_ms > now_ms)
            {
                return false;
            }
            return now_ms - command.timestamp_ms <= kMaxAvoidanceCommandAgeMs;
        }

		bool SimulationUavAdapter::reset(const core::UavState& state)
		{
			try
			{
				simulator_.reset(state);
				latest_command_ = commandFromState(state);
				return true;
			}
			catch (const std::exception&)
			{
				return false;
			}
		}

		bool SimulationUavAdapter::step()
		{
			try
			{
				simulator_.step(latest_command_.desired_velocity);
				return true;
			}
			catch (const std::exception&)
			{
				return false;
			}
		}

	} // namespace simulation
} // namespace multi_uav
