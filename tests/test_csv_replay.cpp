#include <cassert>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>

#include "multi_uav/frontend/CsvReplay.hpp"
#include "multi_uav/frontend/JsonSnapshotSerializer.hpp"


namespace
{
	const char* kHeader =
		"timestamp_ms,uav_id,"
		"pos_east_m,pos_north_m,pos_up_m,"
		"vel_east_mps,vel_north_mps,vel_up_mps,"
		"target_east_m,target_north_m,target_up_m,"
		"planner,mode,conflict,"
		"tcpa_s,dcpa_m,min_separation_m,state_age_ms,"
		"drop,compute_time_ms";


	void writeFile(
		const std::string& filename,
		const std::string& contents)
	{
		std::ofstream file(filename);

		assert(file.is_open());

		file << contents;
	}


	void testNormalReplay()
	{
		using namespace multi_uav;

		const std::string filename =
			"test_csv_replay_valid.csv";


		writeFile(
			filename,
			std::string(kHeader) + "\n" +
			"1000,1,"
			"10,20,5,"
			"1,0,0,"
			"-999,-999,-999,"
			"UNKNOWN,255,0,"
			"-1,-1,8,10,-1,-1\n" +

			"1000,2,"
			"30,40,5,"
			"-1,0,0,"
			"-999,-999,-999,"
			"UNKNOWN,255,0,"
			"-1,-1,8,10,-1,-1\n" +

			"1100,1,"
			"11,20,5,"
			"1,0,0,"
			"12,20,5,"
			"ORCA,0,1,"
			"4,6,5,20,0,1.5\n" +

			"1100,2,"
			"29,40,5,"
			"-1,0,0,"
			"-999,-999,-999,"
			"UNKNOWN,255,0,"
			"-1,-1,5,20,0,1.0\n");


		frontend::CsvReplay replay;

		std::string error;

		assert(replay.load(filename, error));

		assert(error.empty());

		assert(replay.paused());

		assert(replay.speed() == 1.0);

		assert(!replay.finished());


		auto first =
			replay.snapshot();


		assert(
			first.data_mode ==
			frontend::FrontendDataMode::REPLAY);

		assert(first.timestamp_ms == 1000);

		assert(first.uavs.size() == 2);

		assert(first.alerts.empty());

		assert(
			!first.field_availability
			.avoidance_active);

		assert(
			!first.field_availability
			.system_communication_health);

		assert(
			!first.field_availability
			.system_dropped_state_count);

		assert(
			!first.field_availability
			.system_compute_time_ms);


		assert(
			first.uavs[0].state.uav_id == 1);

		assert(
			first.uavs[0].state.position.east_m ==
			10.0);

		assert(
			first.uavs[0].min_separation_m ==
			8.0);


		const std::string first_json =
			frontend::JsonSnapshotSerializer::serialize(
				first);


		assert(
			first_json.find(
				"\"data_mode\":\"REPLAY\"") !=
			std::string::npos);

		assert(
			first_json.find(
				"\"avoidance_active\":null") !=
			std::string::npos);

		assert(
			first_json.find(
				"\"communication_health\":null") !=
			std::string::npos);

		assert(
			first_json.find(
				"\"alerts\":[]") !=
			std::string::npos);


		replay.resume();

		auto halfway =
			replay.advance(50);

		assert(halfway.timestamp_ms == 1050);

		assert(halfway.uavs.size() == 2);

		assert(
			halfway.uavs[0].state.timestamp_ms ==
			1000);

		assert(!replay.finished());


		auto last =
			replay.advance(50);

		assert(last.timestamp_ms == 1100);

		assert(last.uavs.size() == 2);

		assert(
			last.uavs[0].state.timestamp_ms ==
			1100);

		assert(
			last.uavs[0].state.position.east_m ==
			11.0);

		assert(
			last.uavs[0].planner ==
			"ORCA");

		assert(replay.finished());


		auto held =
			replay.advance(5000);

		assert(held.timestamp_ms == 1100);

		assert(
			held.uavs[0].state.position.east_m ==
			11.0);


		std::remove(filename.c_str());
	}


	void testPauseSpeedAndSeek()
	{
		using namespace multi_uav;

		const std::string filename =
			"test_csv_replay_controls.csv";


		writeFile(
			filename,
			std::string(kHeader) + "\n" +

			"1000,1,"
			"0,0,0,"
			"1,0,0,"
			"-999,-999,-999,"
			"UNKNOWN,255,0,"
			"-1,-1,-1,0,-1,-1\n" +

			"1200,1,"
			"2,0,0,"
			"1,0,0,"
			"-999,-999,-999,"
			"UNKNOWN,255,0,"
			"-1,-1,-1,0,-1,-1\n" +

			"1400,1,"
			"4,0,0,"
			"1,0,0,"
			"-999,-999,-999,"
			"UNKNOWN,255,0,"
			"-1,-1,-1,0,-1,-1\n");


		frontend::CsvReplay replay;

		std::string error;

		assert(replay.load(filename, error));


		replay.pause();

		auto paused =
			replay.advance(500);

		assert(paused.timestamp_ms == 1000);


		assert(!replay.setSpeed(0.0));

		assert(!replay.setSpeed(-1.0));

		assert(
			!replay.setSpeed(
				std::numeric_limits<
				double>::infinity()));

		assert(replay.setSpeed(2.0));

		assert(replay.speed() == 2.0);


		replay.resume();

		auto at_1100 =
			replay.advance(50);

		assert(at_1100.timestamp_ms == 1100);

		assert(
			at_1100.uavs[0].state.timestamp_ms ==
			1000);


		auto at_1200 =
			replay.advance(50);

		assert(at_1200.timestamp_ms == 1200);

		assert(
			at_1200.uavs[0].state.timestamp_ms ==
			1200);


		assert(replay.seek(1300));

		auto seek_middle =
			replay.snapshot();

		assert(seek_middle.timestamp_ms == 1300);

		assert(
			seek_middle.uavs[0].state.timestamp_ms ==
			1200);

		assert(!replay.finished());


		assert(replay.seek(0));

		auto seek_before =
			replay.snapshot();

		assert(seek_before.timestamp_ms == 1000);

		assert(
			seek_before.uavs[0].state.timestamp_ms ==
			1000);


		assert(replay.seek(999999));

		auto seek_after =
			replay.snapshot();

		assert(seek_after.timestamp_ms == 1400);

		assert(
			seek_after.uavs[0].state.timestamp_ms ==
			1400);

		assert(replay.finished());


		std::remove(filename.c_str());
	}


	void testMissingColumns()
	{
		using namespace multi_uav;

		const std::string filename =
			"test_csv_replay_missing_columns.csv";


		writeFile(
			filename,
			"timestamp_ms,uav_id,pos_east_m\n"
			"1000,1,10\n");


		frontend::CsvReplay replay;

		std::string error;

		assert(!replay.load(filename, error));

		assert(!error.empty());


		std::remove(filename.c_str());
	}


	void testInvalidNumber()
	{
		using namespace multi_uav;

		const std::string filename =
			"test_csv_replay_invalid_number.csv";


		writeFile(
			filename,
			std::string(kHeader) + "\n" +

			"1000,1,"
			"abc,20,5,"
			"1,0,0,"
			"-999,-999,-999,"
			"UNKNOWN,255,0,"
			"-1,-1,-1,0,-1,-1\n");


		frontend::CsvReplay replay;

		std::string error;

		assert(!replay.load(filename, error));

		assert(!error.empty());


		std::remove(filename.c_str());
	}


	void testOutOfOrderTimestamp()
	{
		using namespace multi_uav;

		const std::string filename =
			"test_csv_replay_out_of_order.csv";


		writeFile(
			filename,
			std::string(kHeader) + "\n" +

			"1100,1,"
			"0,0,0,"
			"1,0,0,"
			"-999,-999,-999,"
			"UNKNOWN,255,0,"
			"-1,-1,-1,0,-1,-1\n" +

			"1000,1,"
			"1,0,0,"
			"1,0,0,"
			"-999,-999,-999,"
			"UNKNOWN,255,0,"
			"-1,-1,-1,0,-1,-1\n");


		frontend::CsvReplay replay;

		std::string error;

		assert(!replay.load(filename, error));

		assert(
			error.find("out-of-order") !=
			std::string::npos);


		std::remove(filename.c_str());
	}
}


int main()
{
	testNormalReplay();

	testPauseSpeedAndSeek();

	testMissingColumns();

	testInvalidNumber();

	testOutOfOrderTimestamp();


	std::cout
		<< "test_csv_replay passed"
		<< std::endl;


	return 0;
}