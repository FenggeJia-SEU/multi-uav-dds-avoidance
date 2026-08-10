#include "multi_uav/detection/CpaConflictDetector.hpp"

#include <algorithm>
#include <cmath>

namespace multi_uav
{
	namespace detection
	{

		CpaConflictDetector::CpaConflictDetector(
			const CpaConflictConfig& config
		)
			: config_(config)
		{
		}

		core::ConflictResult CpaConflictDetector::detect(
			const core::UavState& self,
			const core::UavState& peer
		) const
		{
			core::ConflictResult result;

			result.self_id = self.uav_id;
			result.peer_id = peer.uav_id;

			// 相对位置：对方位置减去本机位置。
			const double relative_east_m =
				peer.position.east_m - self.position.east_m;

			const double relative_north_m =
				peer.position.north_m - self.position.north_m;

			const double relative_up_m =
				peer.position.up_m - self.position.up_m;

			// 相对速度：对方速度减去本机速度。
			const double relative_east_mps =
				peer.velocity.east_mps - self.velocity.east_mps;

			const double relative_north_mps =
				peer.velocity.north_mps - self.velocity.north_mps;

			const double relative_up_mps =
				peer.velocity.up_mps - self.velocity.up_mps;

			const double relative_speed_squared =
				relative_east_mps * relative_east_mps +
				relative_north_mps * relative_north_mps +
				relative_up_mps * relative_up_mps;

			double tcpa_s = 0.0;

			if (relative_speed_squared >
				config_.relative_speed_epsilon)
			{
				const double position_velocity_dot =
					relative_east_m * relative_east_mps +
					relative_north_m * relative_north_mps +
					relative_up_m * relative_up_mps;

				// TCPA = -(相对位置 · 相对速度) / |相对速度|?。
				tcpa_s =
					-position_velocity_dot /
					relative_speed_squared;

				// 只检测从当前时刻到预测时间范围内的冲突。
				tcpa_s = std::max(0.0, tcpa_s);
				tcpa_s = std::min(
					config_.lookahead_time_s,
					tcpa_s
				);
			}

			// 计算到达最近点时的相对位置。
			const double closest_east_m =
				relative_east_m +
				relative_east_mps * tcpa_s;

			const double closest_north_m =
				relative_north_m +
				relative_north_mps * tcpa_s;

			const double closest_up_m =
				relative_up_m +
				relative_up_mps * tcpa_s;

			result.tcpa_s = tcpa_s;

			result.horizontal_separation_m = std::sqrt(
				closest_east_m * closest_east_m +
				closest_north_m * closest_north_m
			);

			result.vertical_separation_m =
				std::abs(closest_up_m);

			result.dcpa_3d_m = std::sqrt(
				closest_east_m * closest_east_m +
				closest_north_m * closest_north_m +
				closest_up_m * closest_up_m
			);

			// 水平和垂直间隔同时小于阈值时判定为冲突。
			result.conflict =
				result.horizontal_separation_m <=
				config_.horizontal_threshold_m &&
				result.vertical_separation_m <=
				config_.vertical_threshold_m;

			return result;
		}

	} // namespace detection
} // namespace multi_uav