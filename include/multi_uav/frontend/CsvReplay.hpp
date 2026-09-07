#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "multi_uav/frontend/ReadonlyFrontendGateway.hpp"

namespace multi_uav
{
	namespace frontend
	{

		class CsvReplay
		{
		public:
			CsvReplay();

			bool load(
				const std::string& filename,
				std::string& error);

			void pause();

			void resume();

			bool paused() const;

			bool setSpeed(double speed);

			double speed() const;

			bool seek(std::uint64_t timestamp_ms);

			FrontendSnapshot snapshot() const;

			FrontendSnapshot advance(
				std::uint64_t elapsed_real_ms);

			bool finished() const;

			std::uint64_t currentTimestampMs() const;

		private:
			struct Frame
			{
				std::uint64_t timestamp_ms = 0;

				std::vector<monitoring::UAVStatus> uavs;
			};

			std::vector<Frame> frames_;

			std::size_t current_frame_index_;

			double playback_speed_;

			bool paused_;

			bool finished_;

			double playback_time_ms_;
		};

	} // namespace frontend
} // namespace multi_uav