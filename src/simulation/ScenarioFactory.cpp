#include "multi_uav/simulation/ScenarioFactory.hpp"

#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace multi_uav
{
	namespace simulation
	{
		namespace
		{
			bool finitePosition(const core::Position3D& position)
			{
				return std::isfinite(position.east_m) &&
					std::isfinite(position.north_m) &&
					std::isfinite(position.up_m);
			}

			std::size_t requiredUavCount(ScenarioType type)
			{
				switch (type)
				{
				case ScenarioType::HeadOn:
				case ScenarioType::Crossing:
				case ScenarioType::Overtaking:
					return 2;
				case ScenarioType::ThreeUavConvergence:
					return 3;
				default:
					throw std::invalid_argument("unknown scenario type");
				}
			}

			void validate(
				ScenarioType type,
				const std::vector<core::UavId>& ids,
				const ScenarioConfig& config)
			{
				if (ids.size() != requiredUavCount(type))
				{
					throw std::invalid_argument("incorrect UAV count for scenario");
				}
				for (std::size_t i = 0; i < ids.size(); ++i)
				{
					if (ids[i] == 0)
					{
						throw std::invalid_argument("uav_id must be non-zero");
					}
					for (std::size_t j = 0; j < i; ++j)
					{
						if (ids[i] == ids[j])
						{
							throw std::invalid_argument("uav_ids must be distinct");
						}
					}
				}
				if (!finitePosition(config.center) ||
					!std::isfinite(config.initial_distance_m) ||
					config.initial_distance_m <= 0.0 ||
					!std::isfinite(config.speed_mps) || config.speed_mps <= 0.0)
				{
					throw std::invalid_argument("invalid scenario geometry or speed");
				}
				if (type == ScenarioType::Overtaking &&
					(!std::isfinite(config.lead_speed_mps) ||
					 config.lead_speed_mps <= 0.0 ||
					 config.lead_speed_mps >= config.speed_mps))
				{
					throw std::invalid_argument("overtaking requires a slower lead UAV");
				}
			}

			void validateRecovery(
				const std::vector<core::UavId>& ids,
				const RecoveryScenarioConfig& config)
			{
				if (ids.size() != 2)
				{
					throw std::invalid_argument("recovery scenario requires two UAVs");
				}
				if (ids[0] == 0 || ids[1] == 0)
				{
					throw std::invalid_argument("uav_id must be non-zero");
				}
				if (ids[0] == ids[1])
				{
					throw std::invalid_argument("uav_ids must be distinct");
				}
				if (!finitePosition(config.center) ||
					!std::isfinite(config.start_distance_m) ||
					config.start_distance_m <= 0.0 ||
					!std::isfinite(config.goal_distance_m) ||
					config.goal_distance_m <= 0.0 ||
					!std::isfinite(config.cruise_speed_mps) ||
					config.cruise_speed_mps <= 0.0)
				{
					throw std::invalid_argument("invalid recovery scenario configuration");
				}
			}

			bool sameHorizontalPosition(
				const core::Position3D& first,
				const core::Position3D& second)
			{
				return first.east_m == second.east_m &&
					first.north_m == second.north_m;
			}
		} // namespace

		std::vector<core::UavState> ScenarioFactory::create(
			ScenarioType type,
			const std::vector<core::UavId>& uav_ids,
			const ScenarioConfig& config)
		{
			validate(type, uav_ids, config);
			std::vector<core::UavState> states(uav_ids.size());
			for (std::size_t i = 0; i < states.size(); ++i)
			{
				states[i].uav_id = uav_ids[i];
				states[i].timestamp_ms = config.initial_timestamp_ms;
				states[i].position = config.center;
			}

			const double distance = config.initial_distance_m;
			const double speed = config.speed_mps;
			states[0].position.east_m -= distance;
			states[0].velocity.east_mps = speed;

			switch (type)
			{
			case ScenarioType::HeadOn:
				states[1].position.east_m += distance;
				states[1].velocity.east_mps = -speed;
				break;
			case ScenarioType::Crossing:
				states[1].position.north_m -= distance;
				states[1].velocity.north_mps = speed;
				break;
			case ScenarioType::Overtaking:
				states[1].velocity.east_mps = config.lead_speed_mps;
				break;
			case ScenarioType::ThreeUavConvergence:
			{
				// 等边三角形三个顶点以相同速度指向中心，无随机数或墙上时钟。
				const double sin60 = std::sqrt(3.0) / 2.0;
				states[1].position.east_m += distance / 2.0;
				states[1].position.north_m -= distance * sin60;
				states[1].velocity.east_mps = -speed / 2.0;
				states[1].velocity.north_mps = speed * sin60;
				states[2].position.east_m += distance / 2.0;
				states[2].position.north_m += distance * sin60;
				states[2].velocity.east_mps = -speed / 2.0;
				states[2].velocity.north_mps = -speed * sin60;
				break;
			}
			default:
				throw std::invalid_argument("unknown scenario type");
			}

			for (std::size_t i = 0; i < states.size(); ++i)
			{
				if (!finitePosition(states[i].position))
				{
					throw std::overflow_error("scenario position overflow");
				}
				for (std::size_t j = 0; j < i; ++j)
				{
					// 防止过大的中心坐标吞掉小偏移，生成重合的起点。
					if (states[i].position.east_m == states[j].position.east_m &&
						states[i].position.north_m == states[j].position.north_m)
					{
						throw std::invalid_argument("scenario start positions overlap");
					}
				}
			}
			return states;
		}

		RecoveryScenario ScenarioFactory::createPostAvoidanceRecovery(
			const std::vector<core::UavId>& uav_ids,
			const RecoveryScenarioConfig& config)
		{
			validateRecovery(uav_ids, config);

			RecoveryScenario scenario;
			scenario.uavs.resize(2);
			for (std::size_t index = 0; index < scenario.uavs.size(); ++index)
			{
				scenario.uavs[index].initial_state.uav_id = uav_ids[index];
				scenario.uavs[index].initial_state.timestamp_ms =
					config.initial_timestamp_ms;
				scenario.uavs[index].initial_state.position = config.center;
				scenario.uavs[index].goal_position = config.center;
			}

			scenario.uavs[0].initial_state.position.east_m -=
				config.start_distance_m;
			scenario.uavs[0].goal_position.east_m += config.goal_distance_m;
			scenario.uavs[0].preferred_velocity.east_mps =
				config.cruise_speed_mps;

			scenario.uavs[1].initial_state.position.east_m +=
				config.start_distance_m;
			scenario.uavs[1].goal_position.east_m -= config.goal_distance_m;
			scenario.uavs[1].preferred_velocity.east_mps =
				-config.cruise_speed_mps;

			for (RecoveryScenarioUav& uav : scenario.uavs)
			{
				uav.initial_state.velocity = uav.preferred_velocity;
				if (!finitePosition(uav.initial_state.position) ||
					!finitePosition(uav.goal_position))
				{
					throw std::overflow_error("recovery scenario position overflow");
				}
				if (sameHorizontalPosition(
					uav.initial_state.position, uav.goal_position))
				{
					throw std::invalid_argument("recovery start and goal overlap");
				}
			}

			if (sameHorizontalPosition(
				scenario.uavs[0].initial_state.position,
				scenario.uavs[1].initial_state.position) ||
				sameHorizontalPosition(
				scenario.uavs[0].goal_position,
				scenario.uavs[1].goal_position))
			{
				throw std::invalid_argument("recovery positions overlap");
			}

			return scenario;
		}

	} // namespace simulation
} // namespace multi_uav
