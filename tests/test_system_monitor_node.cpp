#include <iostream>
#include <vector>
#include <fstream>
#include <sstream>
#include <string>
#include <cstdlib>

#include "multi_uav/monitoring/system_monitor_node.hpp"
#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/communication/IMonitoringEventSource.hpp"

// 定义全模式（Debug/Release）生效的断言宏
#define ENSURE(cond) \
    do { \
        if (!(cond)) { \
            std::cerr << "Assertion failed: " #cond << " at " << __FILE__ << ":" << __LINE__ << std::endl; \
            std::exit(EXIT_FAILURE); \
        } \
    } while(0)

// 辅助函数：读取 CSV 校验行数及核心字段
void verifyCsvOutput(const std::string& filename, size_t expected_data_rows, uint32_t expected_uav_id, int64_t expected_age_ms) {
	std::ifstream file(filename);
	ENSURE(file.is_open() && "Failed to open CSV log file for verification");

	std::string line;
	// 校验第一行 Header
	ENSURE(std::getline(file, line) && "CSV file is empty");

	size_t row_count = 0;
	while (std::getline(file, line)) {
		if (line.empty()) continue;
		row_count++;
		std::stringstream ss(line);
		std::string item;
		std::vector<std::string> tokens;
		while (std::getline(ss, item, ',')) {
			tokens.push_back(item);
		}
		// 校验 20 字段规范
		ENSURE(tokens.size() == 20 && "CSV row field count mismatch");

		// 清理 Windows 行尾可能的 \r 换行符
		if (!tokens.back().empty() && tokens.back().back() == '\r') {
			tokens.back().pop_back();
		}

		uint32_t csv_uav_id = 0;
		int64_t csv_state_age = 0;

		try {
			csv_uav_id = static_cast<uint32_t>(std::stoul(tokens[1]));
			csv_state_age = std::stoll(tokens[17]);
		}
		catch (const std::exception&) {
			ENSURE(false && "Failed to parse numeric value from CSV row");
		}

		ENSURE(csv_uav_id == expected_uav_id && "CSV uav_id mismatch");
		ENSURE(csv_state_age == expected_age_ms && "CSV state_age_ms mismatch");
	}

	ENSURE(row_count == expected_data_rows && "CSV data rows count mismatch");
	file.close();
}

// 基础单架无人机 State Age 计算与落盘断言测试
void testSystemMonitorNodeBasic() {
	using namespace multi_uav;

	const std::string csv_file = "test_monitor_node_basic.csv";
	monitoring::CsvLogger logger;
	logger.init(csv_file);

	monitoring::SystemMonitorNode monitor(&logger);

	core::UavState state1;
	state1.uav_id = 101;
	state1.timestamp_ms = 1000;
	state1.position.east_m = 10.0;
	state1.position.north_m = 20.0;
	state1.position.up_m = 5.0;

	std::vector<core::UavState> states = { state1 };

	auto results = monitor.processStates(states, 1080);

	ENSURE(results.size() == 1);
	ENSURE(results[0].state.uav_id == 101);
	ENSURE(results[0].state_age_ms == 80);
	ENSURE(results[0].planner == "UNKNOWN");
	ENSURE(results[0].mode == 255);
	ENSURE(results[0].target_position.east_m == -999.0);
	ENSURE(results[0].drop_count == -1);
	ENSURE(results[0].compute_time_ms == -1.0);

	logger.close();

	verifyCsvOutput(csv_file, 1, 101, 80);

	std::cout << "[PASS] Test 1: SystemMonitorNode Basic StateAge & CSV Integration Test Passed!\n";
}

// 多无人机批量接收测试
void testSystemMonitorNodeMultiUavBatchProcess() {
	using namespace multi_uav;

	monitoring::SystemMonitorNode monitor(nullptr);

	core::UavState s1, s2, s3;
	s1.uav_id = 101; s1.timestamp_ms = 2000;
	s2.uav_id = 102; s2.timestamp_ms = 2020;
	s3.uav_id = 103; s3.timestamp_ms = 2050;

	std::vector<core::UavState> states = { s1, s2, s3 };

	auto results = monitor.processStates(states, 2100);

	ENSURE(results.size() == 3);

	for (const auto& status : results) {
		if (status.state.uav_id == 101) {
			ENSURE(status.state_age_ms == 100);
		}
		else if (status.state.uav_id == 102) {
			ENSURE(status.state_age_ms == 80);
		}
		else if (status.state.uav_id == 103) {
			ENSURE(status.state_age_ms == 50);
		}
	}

	std::cout << "[PASS] Test 2: SystemMonitorNode Multi-UAV Batch Process Test Passed!\n";
}

// 未来时间戳防护测试
void testSystemMonitorNodeFutureTimestamp() {
	using namespace multi_uav;

	monitoring::SystemMonitorNode monitor(nullptr);

	core::UavState future_state;
	future_state.uav_id = 101;
	future_state.timestamp_ms = 1500;

	std::vector<core::UavState> states = { future_state };

	auto results = monitor.processStates(states, 1000);

	ENSURE(results.size() == 1);
	ENSURE(results[0].state_age_ms == 0);

	std::cout << "[PASS] Test 3: SystemMonitorNode Future Timestamp Defense Test Passed!\n";
}

// 状态流转测试：UNKNOWN -> WARNING -> clear -> NONE
void testUnknownToWarningToClearToNone() {
	using namespace multi_uav;

	monitoring::SystemMonitorNode monitor(nullptr);

	core::UavState state1;
	state1.uav_id = 1;
	state1.timestamp_ms = 1000;

	// 1. 未收到过任何告警 -> 255 (UNKNOWN)
	auto res1 = monitor.processStates({ state1 }, 1000);
	ENSURE(res1.size() == 1);
	ENSURE(res1[0].conflict == 255);
	ENSURE(monitor.activeAlerts().empty());

	// 2. 收到 active WARNING 告警 -> 1 (WARNING)
	core::CollisionAlert alert;
	alert.self_id = 1;
	alert.peer_id = 2;
	alert.sequence_number = 1;
	alert.active = true;
	alert.risk_level = core::CollisionRiskLevel::WARNING;
	alert.tcpa_s = 5.0;
	alert.dcpa_3d_m = 10.0;
	monitor.processAlert(alert);

	const auto active_alerts = monitor.activeAlerts();
	ENSURE(active_alerts.size() == 1);
	ENSURE(active_alerts[0].self_id == 1);
	ENSURE(active_alerts[0].peer_id == 2);

	auto res2 = monitor.processStates({ state1 }, 1050);
	ENSURE(res2.size() == 1);
	ENSURE(res2[0].conflict == static_cast<uint8_t>(core::CollisionRiskLevel::WARNING));

	// 3. 收到 clear 告警 -> 转为 0 (NONE)
	alert.active = false;
	alert.risk_level = core::CollisionRiskLevel::NONE;
	alert.sequence_number = 2;
	monitor.processAlert(alert);

	ENSURE(monitor.activeAlerts().empty());

	auto res3 = monitor.processStates({ state1 }, 1100);
	ENSURE(res3.size() == 1);
	ENSURE(res3[0].conflict == 0);

	// 乱序旧告警不能在 clear 后重新激活。
	alert.active = true;
	alert.risk_level = core::CollisionRiskLevel::WARNING;
	alert.sequence_number = 1;
	monitor.processAlert(alert);
	auto res4 = monitor.processStates({ state1 }, 1150);
	ENSURE(res4[0].conflict == 0);

	std::cout << "[PASS] Test 4: State Transition (UNKNOWN -> WARNING -> Clear -> NONE) Test Passed!\n";
}

// 多 UAV 1/2/3 -> Reporter 9000 组装闭环测试
void testReporterCompositionLoop() {
	using namespace multi_uav;

	communication::MockCommunication uav1;
	communication::MockCommunication uav2;
	communication::MockCommunication uav3;
	communication::MockCommunication reporter;

	ENSURE(uav1.start(1));
	ENSURE(uav2.start(2));
	ENSURE(uav3.start(3));
	ENSURE(reporter.start(9000));

	auto* event_source =
		dynamic_cast<communication::IMonitoringEventSource*>(&reporter);
	ENSURE(event_source != nullptr);

	monitoring::SystemMonitorNode monitor(nullptr);

	core::CollisionAlert alert1;
	alert1.self_id = 1;
	alert1.peer_id = 2;
	alert1.sequence_number = 1;
	alert1.active = true;
	alert1.risk_level = core::CollisionRiskLevel::WARNING;
	alert1.tcpa_s = 3.5;
	alert1.dcpa_3d_m = 8.0;

	ENSURE(uav1.publishCollisionAlert(alert1));

	core::AvoidanceCommand cmd2;
	cmd2.uav_id = 2;
	cmd2.timestamp_ms = 2000;
	cmd2.active = true;
	cmd2.desired_velocity.east_mps = 1.0;
	cmd2.desired_velocity.north_mps = 2.0;
	cmd2.desired_velocity.up_mps = 0.0;

	ENSURE(uav1.publishAvoidanceCommand(cmd2));

	// Reporter 9000 不冒充目标 UAV，普通定向消费接口必须保持为空。
	ENSURE(reporter.takeReceivedCollisionAlerts().empty());
	core::AvoidanceCommand unexpected_command;
	ENSURE(!reporter.takeLatestAvoidanceCommand(unexpected_command));

	// 旁路观察接口必须能取得 UAV 1/2/3 的业务事件。
	const auto observed_alerts =
		event_source->takeObservedCollisionAlerts();
	const auto observed_commands =
		event_source->takeObservedAvoidanceCommands();
	ENSURE(observed_alerts.size() == 1);
	ENSURE(observed_alerts.front().self_id == 1);
	ENSURE(observed_alerts.front().peer_id == 2);
	ENSURE(observed_commands.size() == 1);
	ENSURE(observed_commands.front().uav_id == 2);

	for (const auto& alert : observed_alerts) {
		monitor.processAlert(alert);
	}
	for (const auto& command : observed_commands) {
		monitor.processAvoidanceCommand(command);
	}

	core::UavState state1, state2, state3;
	state1.uav_id = 1; state1.timestamp_ms = 2000;
	state2.uav_id = 2; state2.timestamp_ms = 2000;
	state2.position.east_m = 10.0; state2.position.north_m = 10.0; state2.position.up_m = 5.0;
	state3.uav_id = 3; state3.timestamp_ms = 2000;
	ENSURE(uav1.publishState(state1));
	ENSURE(uav2.publishState(state2));
	ENSURE(uav3.publishState(state3));

	const auto received_states = reporter.takeReceivedStates();
	ENSURE(received_states.size() == 3);
	auto results = monitor.processStates(received_states, 2000);

	ENSURE(results.size() == 3);

	// UAV 1 应当处于 WARNING 状态
	ENSURE(results[0].state.uav_id == 1);
	ENSURE(results[0].conflict == static_cast<uint8_t>(core::CollisionRiskLevel::WARNING));

	// UAV 2 目标位置按 1s 预测时域计算: 10 + 1*1 = 11, 10 + 2*1 = 12
	ENSURE(results[1].state.uav_id == 2);
	ENSURE(results[1].target_position.east_m == 11.0);
	ENSURE(results[1].target_position.north_m == 12.0);
	ENSURE(results[1].avoidance_active);

	// UAV 3 未收到过任何告警，保持 UNKNOWN
	ENSURE(results[2].state.uav_id == 3);
	ENSURE(results[2].conflict == 255);

	// 与执行链一致：300 ms 仍有效，301 ms 起恢复 UNKNOWN。
	auto at_boundary = monitor.processStates({ state2 }, 2300);
	ENSURE(at_boundary[0].target_position.east_m == 11.0);
	ENSURE(at_boundary[0].avoidance_active);

	auto after_boundary = monitor.processStates({ state2 }, 2301);
	ENSURE(after_boundary[0].target_position.east_m == -999.0);
	ENSURE(!after_boundary[0].avoidance_active);
	reporter.stop();
	uav3.stop();
	uav2.stop();
	uav1.stop();

	std::cout << "[PASS] Test 5: Reporter Composition Loop Test Passed!\n";
}

// 主入口函数：统一执行所有测试
int main(int argc, char** argv) {
	std::cout << "================ Running System Monitor Node Tests ================\n";

	testSystemMonitorNodeBasic();
	testSystemMonitorNodeMultiUavBatchProcess();
	testSystemMonitorNodeFutureTimestamp();
	testUnknownToWarningToClearToNone();
	testReporterCompositionLoop();

	std::cout << "================ All Tests Passed Successfully! ================\n";
	return 0;
}
