#include "multi_uav/frontend/JsonSnapshotSerializer.hpp"

#include <sstream>


namespace multi_uav
{
	namespace frontend
	{


		std::string JsonSnapshotSerializer::serialize(
			const FrontendSnapshot& snapshot)
		{
			std::ostringstream ss;


			ss << "{";

			ss << "\"timestamp_ms\":"
				<< snapshot.timestamp_ms
				<< ",";


			ss << "\"schema_version\":\""
				<< snapshot.schema_version
				<< "\",";


			ss << "\"data_mode\":\"REALTIME\",";


			ss << "\"system_status\":{";

			ss << "\"communication_health\":"
				<< (snapshot.system_status.communication_health ? "true" : "false")
				<< ",";

			ss << "\"dropped_state_count\":"
				<< snapshot.system_status.dropped_state_count
				<< ",";

			ss << "\"compute_time_ms\":"
				<< snapshot.system_status.compute_time_ms;

			ss << "},";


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


				ss << "\"conflict\":"
					<< static_cast<int>(uav.conflict)
					<< ",";


				ss << "\"tcpa_s\":"
					<< uav.tcpa_s
					<< ",";


				ss << "\"dcpa_m\":"
					<< uav.dcpa_m
					<< ",";


				ss << "\"state_age_ms\":"
					<< uav.state_age_ms;


				ss << "}";
			}


			ss << "]";

			ss << "}";


			return ss.str();
		}


	} // namespace frontend
} // namespace multi_uav