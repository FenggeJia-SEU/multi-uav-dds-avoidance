#include "multi_uav/frontend/CsvReplay.hpp"

#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>


namespace
{
	const char* kExpectedHeader =
		"timestamp_ms,uav_id,"
		"pos_east_m,pos_north_m,pos_up_m,"
		"vel_east_mps,vel_north_mps,vel_up_mps,"
		"target_east_m,target_north_m,target_up_m,"
		"planner,mode,conflict,"
		"tcpa_s,dcpa_m,min_separation_m,state_age_ms,"
		"drop,compute_time_ms";


	void stripTrailingCarriageReturn(
		std::string& value)
	{
		if (!value.empty() &&
			value.back() == '\r')
		{
			value.pop_back();
		}
	}


	std::vector<std::string> splitCsvLine(
		const std::string& line)
	{
		std::vector<std::string> fields;

		std::size_t start = 0;

		while (true)
		{
			const std::size_t comma =
				line.find(',', start);

			if (comma == std::string::npos)
			{
				fields.push_back(
					line.substr(start));

				break;
			}

			fields.push_back(
				line.substr(
					start,
					comma - start));

			start = comma + 1;
		}

		return fields;
	}


	bool parseUint64(
		const std::string& text,
		std::uint64_t& value)
	{
		if (text.empty() ||
			text[0] == '-')
		{
			return false;
		}

		try
		{
			std::size_t consumed = 0;

			const unsigned long long parsed =
				std::stoull(
					text,
					&consumed,
					10);

			if (consumed != text.size())
			{
				return false;
			}

			if (parsed >
				static_cast<unsigned long long>(
					std::numeric_limits<
					std::uint64_t>::max()))
			{
				return false;
			}

			value =
				static_cast<std::uint64_t>(
					parsed);

			return true;
		}
		catch (...)
		{
			return false;
		}
	}


	bool parseUavId(
		const std::string& text,
		multi_uav::core::UavId& value)
	{
		std::uint64_t parsed = 0;

		if (!parseUint64(text, parsed) ||
			parsed == 0 ||
			parsed >
			std::numeric_limits<
			multi_uav::core::UavId>::max())
		{
			return false;
		}

		value =
			static_cast<
			multi_uav::core::UavId>(
				parsed);

		return true;
	}


	bool parseByte(
		const std::string& text,
		std::uint8_t& value)
	{
		std::uint64_t parsed = 0;

		if (!parseUint64(text, parsed) ||
			parsed > 255)
		{
			return false;
		}

		value =
			static_cast<std::uint8_t>(
				parsed);

		return true;
	}


	bool parseInt64(
		const std::string& text,
		std::int64_t& value)
	{
		if (text.empty())
		{
			return false;
		}

		try
		{
			std::size_t consumed = 0;

			const long long parsed =
				std::stoll(
					text,
					&consumed,
					10);

			if (consumed != text.size())
			{
				return false;
			}

			value =
				static_cast<std::int64_t>(
					parsed);

			return true;
		}
		catch (...)
		{
			return false;
		}
	}


	bool parseInt32(
		const std::string& text,
		std::int32_t& value)
	{
		std::int64_t parsed = 0;

		if (!parseInt64(text, parsed) ||
			parsed <
			std::numeric_limits<
			std::int32_t>::min() ||
			parsed >
			std::numeric_limits<
			std::int32_t>::max())
		{
			return false;
		}

		value =
			static_cast<std::int32_t>(
				parsed);

		return true;
	}


	bool parseFiniteDouble(
		const std::string& text,
		double& value)
	{
		if (text.empty())
		{
			return false;
		}

		try
		{
			std::size_t consumed = 0;

			const double parsed =
				std::stod(
					text,
					&consumed);

			if (consumed != text.size() ||
				!std::isfinite(parsed))
			{
				return false;
			}

			value = parsed;

			return true;
		}
		catch (...)
		{
			return false;
		}
	}


	bool setLineError(
		std::string& error,
		std::size_t line_number,
		const std::string& message)
	{
		std::ostringstream ss;

		ss << "CSV line "
			<< line_number
			<< ": "
			<< message;

		error = ss.str();

		return false;
	}
}


namespace multi_uav
{
	namespace frontend
	{

		CsvReplay::CsvReplay()
			:
			current_frame_index_(0),
			playback_speed_(1.0),
			paused_(true),
			finished_(false),
			playback_time_ms_(0.0)
		{
		}

		bool CsvReplay::load(
			const std::string& filename,
			std::string& error)
		{
			error.clear();

			frames_.clear();

			current_frame_index_ = 0;

			finished_ = false;

			playback_time_ms_ = 0.0;

			std::ifstream file(filename);

			if (!file.is_open())
			{
				error =
					"failed to open CSV file: " +
					filename;

				return false;
			}


			std::string header;

			if (!std::getline(file, header))
			{
				error = "CSV file is empty";

				return false;
			}

			stripTrailingCarriageReturn(header);

			if (header != kExpectedHeader)
			{
				error =
					"CSV header does not match "
					"the expected 20-column schema";

				return false;
			}


			std::vector<Frame> parsed_frames;

			std::string line;

			std::size_t line_number = 1;

			bool has_previous_timestamp = false;

			std::uint64_t previous_timestamp = 0;


			while (std::getline(file, line))
			{
				++line_number;

				stripTrailingCarriageReturn(line);

				if (line.empty())
				{
					continue;
				}


				const std::vector<std::string> fields =
					splitCsvLine(line);

				if (fields.size() != 20)
				{
					return setLineError(
						error,
						line_number,
						"expected exactly "
						"20 columns");
				}


				monitoring::UAVStatus status;


				if (!parseUint64(
					fields[0],
					status.state.timestamp_ms))
				{
					return setLineError(
						error,
						line_number,
						"invalid timestamp_ms");
				}


				if (!parseUavId(
					fields[1],
					status.state.uav_id))
				{
					return setLineError(
						error,
						line_number,
						"invalid uav_id");
				}


				if (has_previous_timestamp &&
					status.state.timestamp_ms <
					previous_timestamp)
				{
					return setLineError(
						error,
						line_number,
						"out-of-order "
						"timestamp_ms");
				}

				previous_timestamp =
					status.state.timestamp_ms;

				has_previous_timestamp = true;


				if (!parseFiniteDouble(
					fields[2],
					status.state.position.east_m) ||
					!parseFiniteDouble(
						fields[3],
						status.state.position.north_m) ||
					!parseFiniteDouble(
						fields[4],
						status.state.position.up_m))
				{
					return setLineError(
						error,
						line_number,
						"invalid position");
				}


				if (!parseFiniteDouble(
					fields[5],
					status.state.velocity.east_mps) ||
					!parseFiniteDouble(
						fields[6],
						status.state.velocity.north_mps) ||
					!parseFiniteDouble(
						fields[7],
						status.state.velocity.up_mps))
				{
					return setLineError(
						error,
						line_number,
						"invalid velocity");
				}


				if (!parseFiniteDouble(
					fields[8],
					status.target_position.east_m) ||
					!parseFiniteDouble(
						fields[9],
						status.target_position.north_m) ||
					!parseFiniteDouble(
						fields[10],
						status.target_position.up_m))
				{
					return setLineError(
						error,
						line_number,
						"invalid target position");
				}


				if (fields[11].empty())
				{
					return setLineError(
						error,
						line_number,
						"planner must not be empty");
				}

				status.planner = fields[11];


				if (!parseByte(
					fields[12],
					status.mode))
				{
					return setLineError(
						error,
						line_number,
						"invalid mode");
				}


				if (!parseByte(
					fields[13],
					status.conflict) ||
					(status.conflict != 0 &&
						status.conflict != 1 &&
						status.conflict != 2 &&
						status.conflict != 255))
				{
					return setLineError(
						error,
						line_number,
						"invalid conflict value");
				}


				if (status.conflict <= 2)
				{
					status.risk_level =
						status.conflict;
				}


				if (!parseFiniteDouble(
					fields[14],
					status.tcpa_s) ||
					status.tcpa_s < -1.0)
				{
					return setLineError(
						error,
						line_number,
						"invalid tcpa_s");
				}


				if (!parseFiniteDouble(
					fields[15],
					status.dcpa_m) ||
					status.dcpa_m < -1.0)
				{
					return setLineError(
						error,
						line_number,
						"invalid dcpa_m");
				}


				if (!parseFiniteDouble(
					fields[16],
					status.min_separation_m) ||
					status.min_separation_m < -1.0)
				{
					return setLineError(
						error,
						line_number,
						"invalid "
						"min_separation_m");
				}


				if (!parseInt64(
					fields[17],
					status.state_age_ms) ||
					status.state_age_ms < 0)
				{
					return setLineError(
						error,
						line_number,
						"invalid state_age_ms");
				}


				if (!parseInt32(
					fields[18],
					status.drop_count) ||
					status.drop_count < -1)
				{
					return setLineError(
						error,
						line_number,
						"invalid drop count");
				}


				if (!parseFiniteDouble(
					fields[19],
					status.compute_time_ms) ||
					status.compute_time_ms < -1.0)
				{
					return setLineError(
						error,
						line_number,
						"invalid compute_time_ms");
				}


				if (parsed_frames.empty() ||
					parsed_frames.back().timestamp_ms !=
					status.state.timestamp_ms)
				{
					Frame frame;

					frame.timestamp_ms =
						status.state.timestamp_ms;

					parsed_frames.push_back(
						std::move(frame));
				}


				Frame& current_frame =
					parsed_frames.back();


				for (const auto& existing :
					current_frame.uavs)
				{
					if (existing.state.uav_id ==
						status.state.uav_id)
					{
						return setLineError(
							error,
							line_number,
							"duplicate uav_id "
							"within one timestamp");
					}
				}


				current_frame.uavs.push_back(
					status);
			}


			if (parsed_frames.empty())
			{
				error =
					"CSV contains no data rows";

				return false;
			}


			frames_ = std::move(parsed_frames);

			current_frame_index_ = 0;

			playback_speed_ = 1.0;

			paused_ = true;

			finished_ =
				frames_.size() == 1;

			playback_time_ms_ =
				static_cast<double>(
					frames_.front().timestamp_ms);


			return true;
		}


		void CsvReplay::pause()
		{
			paused_ = true;
		}


		void CsvReplay::resume()
		{
			paused_ = false;
		}


		bool CsvReplay::paused() const
		{
			return paused_;
		}


		bool CsvReplay::setSpeed(
			double speed)
		{
			if (!std::isfinite(speed) ||
				speed <= 0.0)
			{
				return false;
			}

			playback_speed_ = speed;

			return true;
		}


		double CsvReplay::speed() const
		{
			return playback_speed_;
		}


		bool CsvReplay::seek(
			std::uint64_t timestamp_ms)
		{
			if (frames_.empty())
			{
				return false;
			}


			const std::uint64_t first_timestamp =
				frames_.front().timestamp_ms;

			const std::uint64_t last_timestamp =
				frames_.back().timestamp_ms;


			if (timestamp_ms <= first_timestamp)
			{
				current_frame_index_ = 0;

				playback_time_ms_ =
					static_cast<double>(
						first_timestamp);

				finished_ =
					frames_.size() == 1;

				return true;
			}


			if (timestamp_ms >= last_timestamp)
			{
				current_frame_index_ =
					frames_.size() - 1;

				playback_time_ms_ =
					static_cast<double>(
						last_timestamp);

				finished_ = true;

				return true;
			}


			std::size_t selected_index = 0;

			for (std::size_t i = 1;
				i < frames_.size();
				++i)
			{
				if (frames_[i].timestamp_ms >
					timestamp_ms)
				{
					break;
				}

				selected_index = i;
			}


			current_frame_index_ =
				selected_index;

			playback_time_ms_ =
				static_cast<double>(
					timestamp_ms);

			finished_ = false;

			return true;
		}


		FrontendSnapshot CsvReplay::snapshot() const
		{
			FrontendSnapshot result;

			result.data_mode =
				FrontendDataMode::REPLAY;


			result.field_availability.avoidance_active =
				false;

			result.field_availability.system_communication_health =
				false;

			result.field_availability.system_dropped_state_count =
				false;

			result.field_availability.system_compute_time_ms =
				false;


			result.safety_envelope.available =
				false;


			if (frames_.empty())
			{
				return result;
			}


			result.timestamp_ms =
				currentTimestampMs();

			result.uavs =
				frames_[current_frame_index_].uavs;


			// The existing 20-column monitoring CSV does not
			// contain enough information to reconstruct a
			// complete CollisionAlert.
			result.alerts.clear();


			return result;
		}


		FrontendSnapshot CsvReplay::advance(
			std::uint64_t elapsed_real_ms)
		{
			if (frames_.empty() ||
				paused_ ||
				finished_ ||
				elapsed_real_ms == 0)
			{
				return snapshot();
			}


			const double elapsed_playback_ms =
				static_cast<double>(
					elapsed_real_ms) *
				playback_speed_;


			if (!std::isfinite(
				elapsed_playback_ms))
			{
				current_frame_index_ =
					frames_.size() - 1;

				playback_time_ms_ =
					static_cast<double>(
						frames_.back().timestamp_ms);

				finished_ = true;

				return snapshot();
			}


			playback_time_ms_ +=
				elapsed_playback_ms;


			const double last_timestamp =
				static_cast<double>(
					frames_.back().timestamp_ms);


			if (playback_time_ms_ >=
				last_timestamp)
			{
				current_frame_index_ =
					frames_.size() - 1;

				playback_time_ms_ =
					last_timestamp;

				finished_ = true;

				return snapshot();
			}


			while (current_frame_index_ + 1 <
				frames_.size() &&
				static_cast<double>(
					frames_[
						current_frame_index_ + 1]
					.timestamp_ms) <=
				playback_time_ms_)
			{
				++current_frame_index_;
			}


						return snapshot();
		}


		bool CsvReplay::finished() const
		{
			return finished_;
		}


		std::uint64_t
			CsvReplay::currentTimestampMs() const
		{
			if (frames_.empty())
			{
				return 0;
			}

			if (playback_time_ms_ <= 0.0)
			{
				return 0;
			}

			return static_cast<std::uint64_t>(
				playback_time_ms_);
		}


	} // namespace frontend
} // namespace multi_uav