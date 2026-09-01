#include <iostream>
#include <vector>
#include <fstream>
#include <sstream>
#include <string>
#include <cstdlib>

#include "multi_uav/monitoring/system_monitor_node.hpp"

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

		// 清理 Windows 行尾可能的 \r 换行符，防止解析异常
		if (!tokens.back().empty() && tokens.back().back() == '\r') {
			tokens.back().pop_back();
		}

		uint32_t csv_uav_id = 0;
		int64_t csv_state_age = 0;

		try {
			// token[1] 为 uav_id, token[17] 为 state_age_ms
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

	// 核心：传入外部统一 take 的状态，当前系统时间 1080ms，定义 results 变量
	auto results = monitor.processStates(states, 1080);

	ENSURE(results.size() == 1);
	ENSURE(results[0].state.uav_id == 101);
	ENSURE(results[0].state_age_ms == 80);
	// 验证未知字段使用明确的 UNKNOWN/-1 语义，不与合法 0 值混淆
	ENSURE(results[0].planner == "UNKNOWN");
	ENSURE(results[0].mode == 255);
	ENSURE(results[0].target_position.east_m == -999.0);
	ENSURE(results[0].drop_count == -1);
	ENSURE(results[0].compute_time_ms == -1.0);

	logger.close();

	// 落盘断言校验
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

// 未来时间戳/时钟异常防护测试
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

// PR3 新增测试：多 Peer 冲突告警融合与单个 Pair 清除测试
void testMultiPeerAlertsAndClear() {
	using namespace multi_uav;

	monitoring::SystemMonitorNode monitor(nullptr);

	// 1. 构造 UAV 1 与 UAV 2 (WARNING) 以及 UAV 1 与 UAV 3 (CRITICAL) 的告警
	core::CollisionAlert alert12;
	alert12.self_id = 1;
	alert12.peer_id = 2;
	alert12.active = true;
	alert12.risk_level = core::CollisionRiskLevel::WARNING; // 修正：基于真实头文件使用 core::CollisionRiskLevel::WARNING
	alert12.tcpa_s = 5.0;
	alert12.dcpa_3d_m = 12.0;

	core::CollisionAlert alert13;
	alert13.self_id = 1;
	alert13.peer_id = 3;
	alert13.active = true;
	alert13.risk_level = core::CollisionRiskLevel::CRITICAL; // 修正：基于真实头文件使用 core::CollisionRiskLevel::CRITICAL
	alert13.tcpa_s = 2.0;
	alert13.dcpa_3d_m = 4.0;

	monitor.processAlert(alert12);
	monitor.processAlert(alert13);

	core::UavState state1;
	state1.uav_id = 1;
	state1.timestamp_ms = 1000;

	// 2. 验证多告警并行时保留最高的 RiskLevel (CRITICAL)
	auto res1 = monitor.processStates({ state1 }, 1000);
	ENSURE(res1.size() == 1);
	ENSURE(res1[0].conflict == static_cast<uint8_t>(core::CollisionRiskLevel::CRITICAL));
	ENSURE(res1[0].risk_level == static_cast<uint8_t>(core::CollisionRiskLevel::CRITICAL));
	ENSURE(res1[0].tcpa_s == 2.0);
	ENSURE(res1[0].dcpa_m == 4.0);

	// 3. 清除 (Clear) UAV 1-3 的冲突，验证 UAV 1-2 的 WARNING 仍然保留，不会被整体误覆盖
	alert13.active = false;
	monitor.processAlert(alert13);

	auto res2 = monitor.processStates({ state1 }, 1050);
	ENSURE(res2.size() == 1);
	ENSURE(res2[0].conflict == static_cast<uint8_t>(core::CollisionRiskLevel::WARNING));
	ENSURE(res2[0].risk_level == static_cast<uint8_t>(core::CollisionRiskLevel::WARNING));
	ENSURE(res2[0].tcpa_s == 5.0);
	ENSURE(res2[0].dcpa_m == 12.0);

	std::cout << "[PASS] Test 4: Multi-Peer Collision Alerts & Independent Clear Test Passed!\n";
}

// PR3 新增测试：AvoidanceCommand 接入、目标点预测与超时失效测试
void testAvoidanceCommandAndFreshness() {
	using namespace multi_uav;

	monitoring::SystemMonitorNode monitor(nullptr);

	core::UavState state1;
	state1.uav_id = 1;
	state1.timestamp_ms = 1000;
	state1.position.east_m = 100.0;
	state1.position.north_m = 200.0;
	state1.position.up_m = 50.0;

	// 1. 发送 AvoidanceCommand (在 1000ms 产生)
	core::AvoidanceCommand cmd;
	cmd.uav_id = 1;
	cmd.timestamp_ms = 1000;
	cmd.active = true;
	cmd.desired_velocity.east_mps = 2.0;
	cmd.desired_velocity.north_mps = 3.0;
	cmd.desired_velocity.up_mps = 0.0;

	monitor.processAvoidanceCommand(cmd, "APF_Planner", 0, 1.25);

	// 2. 并在时效内 (1500ms <= 1000 + 2000) 融合该指令
	auto res1 = monitor.processStates({ state1 }, 1500);
	ENSURE(res1.size() == 1);
	ENSURE(res1[0].planner == "APF_Planner");
	ENSURE(res1[0].mode == 0);
	ENSURE(res1[0].compute_time_ms == 1.25);
	ENSURE(res1[0].command_timestamp_ms == 1000);
	// 验证 1s 位置预测
	ENSURE(res1[0].target_position.east_m == 102.0);
	ENSURE(res1[0].target_position.north_m == 203.0);
	ENSURE(res1[0].target_position.up_m == 50.0);

	// 3. 超过 COMMAND_TIMEOUT_MS (2000ms)，系统时间在 3500ms 时，指令应失效回退
	auto res2 = monitor.processStates({ state1 }, 3500);
	ENSURE(res2.size() == 1);
	ENSURE(res2[0].planner == "UNKNOWN");
	ENSURE(res2[0].mode == 255);
	ENSURE(res2[0].compute_time_ms == -1.0);
	ENSURE(res2[0].target_position.east_m == -999.0);

	std::cout << "[PASS] Test 5: AvoidanceCommand Ingestion & Timeout Freshness Test Passed!\n";
}

// PR3 新增测试：255 UNKNOWN 与 0 NONE 语义区分校验
void testUnknownVersusNoneSemantics() {
	using namespace multi_uav;

	monitoring::SystemMonitorNode monitor(nullptr);

	core::UavState state1;
	state1.uav_id = 1;
	state1.timestamp_ms = 1000;

	// 1. 从未收到任何 CollisionAlert 告警时，应当保持 conflict = 255 (UNKNOWN)
	auto res1 = monitor.processStates({ state1 }, 1000);
	ENSURE(res1.size() == 1);
	ENSURE(res1[0].conflict == 255);
	ENSURE(res1[0].risk_level == 0);

	std::cout << "[PASS] Test 6: UNKNOWN (255) vs NONE (0) Semantics Test Passed!\n";
}

// PR3 新增测试：全字段真实融合与 CSV 20 字段完整落盘校验
void testFullFusionCsvLogging() {
	using namespace multi_uav;

	const std::string csv_file = "test_monitor_node_fusion.csv";
	monitoring::CsvLogger logger;
	ENSURE(logger.init(csv_file));

	monitoring::SystemMonitorNode monitor(&logger);

	// 填充飞行状态
	core::UavState state;
	state.uav_id = 1;
	state.timestamp_ms = 1000;
	state.position.east_m = 10.0;
	state.position.north_m = 20.0;
	state.position.up_m = 30.0;
	state.velocity.east_mps = 1.0;
	state.velocity.north_mps = 2.0;
	state.velocity.up_mps = 0.0;

	// 填充告警
	core::CollisionAlert alert;
	alert.self_id = 1;
	alert.peer_id = 2;
	alert.active = true;
	alert.risk_level = core::CollisionRiskLevel::WARNING; // 修正：基于真实头文件使用 core::CollisionRiskLevel::WARNING
	alert.tcpa_s = 3.5;
	alert.dcpa_3d_m = 8.0;

	// 填充避障指令
	core::AvoidanceCommand cmd;
	cmd.uav_id = 1;
	cmd.timestamp_ms = 1000;
	cmd.active = true;
	cmd.desired_velocity.east_mps = 0.5;
	cmd.desired_velocity.north_mps = 0.5;
	cmd.desired_velocity.up_mps = 0.0;

	monitor.processAlert(alert);
	monitor.processAvoidanceCommand(cmd, "APF", 0, 2.5);

	// 执行融合与 CSV 落盘
	auto res = monitor.processStates({ state }, 1100);
	ENSURE(res.size() == 1);

	logger.close();

	// 读取 CSV 文件并全面断言 20 字段
	std::ifstream file(csv_file);
	ENSURE(file.is_open());

	std::string line;
	ENSURE(std::getline(file, line)); // Header

	ENSURE(std::getline(file, line)); // Data Row
	std::stringstream ss(line);
	std::string item;
	std::vector<std::string> tokens;
	while (std::getline(ss, item, ',')) {
		tokens.push_back(item);
	}

	ENSURE(tokens.size() == 20);

	// 校验核心融合字段
	ENSURE(std::stoul(tokens[1]) == 1);                        // uav_id
	ENSURE(tokens[11] == "APF");                                // planner (第11列)
	ENSURE(std::stoul(tokens[12]) == 0);                       // mode (第12列)
	ENSURE(std::stoul(tokens[13]) == 1);                       // conflict (WARNING=1, 第13列)
	ENSURE(std::stod(tokens[14]) == 3.5);                      // tcpa_s (第14列)
	ENSURE(std::stod(tokens[15]) == 8.0);                      // dcpa_m (第15列)
	ENSURE(std::stoll(tokens[17]) == 100);                     // state_age_ms (第17列)
	ENSURE(std::stod(tokens[19]) == 2.5);                      // compute_time_ms (第19列)

	file.close();

	std::cout << "[PASS] Test 7: Full Fusion CSV Logging & 20-Field Verification Test Passed!\n";
}

int main() {
	testSystemMonitorNodeBasic();
	testSystemMonitorNodeMultiUavBatchProcess();
	testSystemMonitorNodeFutureTimestamp();
	testMultiPeerAlertsAndClear();
	testAvoidanceCommandAndFreshness();
	testUnknownVersusNoneSemantics();
	testFullFusionCsvLogging();

	std::cout << "\n=========================================\n";
	std::cout << " All SystemMonitorNode PR3 Tests Passed! \n";
	std::cout << "=========================================\n";
	return 0;
}