#include "multi_uav/frontend/JsonSnapshotSerializer.hpp"

#include <cmath>
#include <sstream>


namespace
{
	const char* dataModeToString(
		multi_uav::frontend::FrontendDataMode mode)
	{
		using multi_uav::frontend::FrontendDataMode;

		switch (mode)
		{
		case FrontendDataMode::REALTIME:
			return "REALTIME";

		case FrontendDataMode::REPLAY:
			return "REPLAY";

		case FrontendDataMode::DEMO:
			return "DEMO";
		}

		return "UNKNOWN";
	}


	const char* alertRiskLevelToString(
		multi_uav::core::CollisionRiskLevel level)
	{
		using multi_uav::core::CollisionRiskLevel;

		switch (level)
		{
		case CollisionRiskLevel::NONE:
			return "NONE";

		case CollisionRiskLevel::WARNING:
			return "WARNING";

		case CollisionRiskLevel::CRITICAL:
			return "CRITICAL";
		}

		return "UNKNOWN";
	}


	const char* uavRiskLevelToString(
		const multi_uav::monitoring::UAVStatus& uav)
	{
		// No alert has ever been received for this UAV.
		if (uav.conflict == 255)
		{
			return "UNKNOWN";
		}

		switch (uav.risk_level)
		{
		case 0:
			return "NONE";

		case 1:
			return "WARNING";

		case 2:
			return "CRITICAL";

		default:
			return "UNKNOWN";
		}
	}


	void appendNullableNumber(
		std::ostringstream& ss,
		double value,
		bool available = true)
	{
		if (available && std::isfinite(value))
		{
			ss << value;
		}
		else
		{
			ss << "null";
		}
	}


	bool validPosition(
		const multi_uav::core::Position3D& position)
	{
		return
			std::isfinite(position.east_m) &&
			std::isfinite(position.north_m) &&
			std::isfinite(position.up_m);
	}

	bool validTargetPosition(
		const multi_uav::core::Position3D& position)
	{
		return
			validPosition(position) &&
			position.east_m != -999.0 &&
			position.north_m != -999.0 &&
			position.up_m != -999.0;
	}

	bool validVelocity(
		const multi_uav::core::Velocity3D& velocity)
	{
		return
			std::isfinite(velocity.east_mps) &&
			std::isfinite(velocity.north_mps) &&
			std::isfinite(velocity.up_mps);
	}

	void appendJsonString(
		std::ostringstream& ss,
		const std::string& value)
	{
		ss << "\"";

		for (const char ch : value)
		{
			switch (ch)
			{
			case '"':
				ss << "\\\"";
				break;

			case '\\':
				ss << "\\\\";
				break;

			case '\b':
				ss << "\\b";
				break;

			case '\f':
				ss << "\\f";
				break;

			case '\n':
				ss << "\\n";
				break;

			case '\r':
				ss << "\\r";
				break;

			case '\t':
				ss << "\\t";
				break;

			default:
				ss << ch;
				break;
			}
		}

		ss << "\"";
	}
}


namespace multi_uav
{
	namespace frontend
	{

		std::string JsonSnapshotSerializer::serialize(
			const FrontendSnapshot& snapshot)
		{
			std::ostringstream ss;


			ss << "{";


			ss << "\"schema_version\":";
			appendJsonString(ss, snapshot.schema_version);
			ss << ",";


			ss << "\"timestamp_ms\":"
				<< snapshot.timestamp_ms
				<< ",";


			ss << "\"data_mode\":\""
				<< dataModeToString(snapshot.data_mode)
				<< "\",";


			ss << "\"uavs\":[";


			for (std::size_t i = 0;
				i < snapshot.uavs.size();
				++i)
			{
				const auto& uav = snapshot.uavs[i];


				if (i != 0)
				{
					ss << ",";
				}


				ss << "{";


				ss << "\"uav_id\":"
					<< uav.state.uav_id
					<< ",";


				ss << "\"timestamp_ms\":"
					<< uav.state.timestamp_ms
					<< ",";


				ss << "\"position_enu_m\":";

				if (validPosition(uav.state.position))
				{
					ss << "{";

					ss << "\"east_m\":"
						<< uav.state.position.east_m
						<< ",";

					ss << "\"north_m\":"
						<< uav.state.position.north_m
						<< ",";

					ss << "\"up_m\":"
						<< uav.state.position.up_m;

					ss << "}";
				}
				else
				{
					ss << "null";
				}

				ss << ",";


				ss << "\"velocity_enu_mps\":";

				if (validVelocity(uav.state.velocity))
				{
					ss << "{";

					ss << "\"east_mps\":"
						<< uav.state.velocity.east_mps
						<< ",";

					ss << "\"north_mps\":"
						<< uav.state.velocity.north_mps
						<< ",";

					ss << "\"up_mps\":"
						<< uav.state.velocity.up_mps;

					ss << "}";
				}
				else
				{
					ss << "null";
				}

				ss << ",";


				ss << "\"target_enu_m\":";

				const bool target_available =
					validTargetPosition(uav.target_position) &&
					(snapshot.data_mode == FrontendDataMode::REPLAY ||
						uav.avoidance_active);

				if (target_available)
				{
					ss << "{";

					ss << "\"east_m\":"
						<< uav.target_position.east_m
						<< ",";

					ss << "\"north_m\":"
						<< uav.target_position.north_m
						<< ",";

					ss << "\"up_m\":"
						<< uav.target_position.up_m;

					ss << "}";
				}
				else
				{
					ss << "null";
				}

				ss << ",";


				// Current production path does not provide
				// a verified per-UAV mission mode.
				ss << "\"mission_mode\":\"UNKNOWN\",";


				ss << "\"planner\":";
				appendJsonString(ss, uav.planner);
				ss << ",";


				ss << "\"avoidance_active\":";

				if (snapshot.field_availability.avoidance_active)
				{
					ss << (uav.avoidance_active ?
						"true" : "false");
				}
				else
				{
					ss << "null";
				}

				ss << ",";


				ss << "\"risk_level\":\""
					<< uavRiskLevelToString(uav)
					<< "\",";


				ss << "\"tcpa_s\":";

				appendNullableNumber(
					ss,
					uav.tcpa_s,
					uav.tcpa_s >= 0.0);

				ss << ",";


				ss << "\"dcpa_m\":";

				appendNullableNumber(
					ss,
					uav.dcpa_m,
					uav.dcpa_m >= 0.0);

				ss << ",";


				ss << "\"minimum_separation_m\":";

				appendNullableNumber(
					ss,
					uav.min_separation_m,
					uav.min_separation_m >= 0.0);

				ss << ",";


				ss << "\"state_age_ms\":"
					<< uav.state_age_ms
					<< ",";


				ss <<
					"\"communication_health\":\"UNKNOWN\"";


				ss << "}";
			}


			ss << "],";


			ss << "\"alerts\":[";


			for (std::size_t i = 0;
				i < snapshot.alerts.size();
				++i)
			{
				const auto& alert = snapshot.alerts[i];


				if (i != 0)
				{
					ss << ",";
				}


				ss << "{";


				ss << "\"self_uav_id\":"
					<< alert.self_id
					<< ",";


				ss << "\"peer_uav_id\":"
					<< alert.peer_id
					<< ",";


				ss << "\"sequence_number\":"
					<< alert.sequence_number
					<< ",";


				ss << "\"alert_timestamp_ms\":"
					<< alert.alert_timestamp_ms
					<< ",";


				ss << "\"active\":"
					<< (alert.active ?
						"true" : "false")
					<< ",";


				ss << "\"risk_level\":\""
					<< alertRiskLevelToString(
						alert.risk_level)
					<< "\",";


				ss << "\"tcpa_s\":";

				appendNullableNumber(
					ss,
					alert.tcpa_s);

				ss << ",";


				ss << "\"dcpa_3d_m\":";

				appendNullableNumber(
					ss,
					alert.dcpa_3d_m);

				ss << ",";


				ss << "\"horizontal_separation_m\":";

				appendNullableNumber(
					ss,
					alert.horizontal_separation_m);

				ss << ",";


				ss << "\"vertical_separation_m\":";

				appendNullableNumber(
					ss,
					alert.vertical_separation_m);


				ss << "}";
			}


			ss << "],";


			ss << "\"system_status\":{";


			ss << "\"communication_health\":";

			if (snapshot.field_availability.system_communication_health)
			{
				ss << (snapshot.system_status.communication_health ?
					"true" : "false");
			}
			else
			{
				ss << "null";
			}

			ss << ",";


			ss << "\"dropped_state_count\":";

			if (snapshot.field_availability.system_dropped_state_count)
			{
				ss << snapshot.system_status.dropped_state_count;
			}
			else
			{
				ss << "null";
			}

			ss << ",";


			ss << "\"compute_time_ms\":";

			if (snapshot.field_availability.system_compute_time_ms)
			{
				appendNullableNumber(
					ss,
					snapshot.system_status.compute_time_ms);
			}
			else
			{
				ss << "null";
			}


			ss << "},";


			ss << "\"safety_envelope\":{";

			ss << "\"available\":"
				<< (snapshot.safety_envelope.available ?
					"true" : "false");

			ss << "}";


			ss << "}";


			return ss.str();
		}


	} // namespace frontend
} // namespace multi_uav