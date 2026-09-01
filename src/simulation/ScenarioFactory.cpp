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

	} // namespace simulation
} // namespace multi_uav
