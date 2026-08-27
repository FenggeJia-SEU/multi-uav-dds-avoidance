#include "multi_uav/monitoring/csv_logger.hpp"
#include "multi_uav/monitoring/mock_provider.hpp"
#include "multi_uav/monitoring/metrics_calculator.hpp"
#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <cassert>

using namespace multi_uav::monitoring;

// 1. 保留原有功能流程，并补充 CSV 落盘表头与数据断言
void test_normal_logging() {
	std::cout << "=================== [监控模块功能验证] ===================" << std::endl;

	// 1. 验证 CSV Logger 初始化
	CsvLogger logger;
	std::string csv_file = "mock_uav_status.csv";
	bool init_ok = logger.init(csv_file);
	assert(init_ok && "[断言失败] CSV 日志文件创建失败！");

	if (!init_ok) {
		std::cerr << "[错误] CSV 日志文件创建失败！" << std::endl;
		return;
	}
	std::cout << "[1/4] CSV Logger 初始化成功，写入文件: " << csv_file << std::endl;

	// 2. 验证 Mock 数据生成与写入
	std::vector<UAVStatus> history_data;
	int64_t current_time = 1700000000000;

	for (int step = 0; step < 100; ++step) {
		double angle = step * 0.1;
		for (int uav_id = 1; uav_id <= 3; ++uav_id) {
			UAVStatus status = MockProvider::generateUAVStatus(uav_id, current_time, angle);

			// 模拟在第 50 步触发一次冲突，以便验证 Metrics 统计
			if (step == 50 && uav_id == 1) {
				status.conflict = 1;
			}

			// 保存日志
			logger.logStatus(status);
			// 存入历史数组供 Metrics 计算
			history_data.push_back(status);
		}
		current_time += 100;
	}
	logger.close();

	assert(history_data.size() == 300 && "[断言失败] 数据条数不符合预期的 300 条");
	std::cout << "[2/4] Mock 数据生成完毕，已写入 " << history_data.size() << " 条轨迹帧数据。" << std::endl;

	// 3. 【新增】落盘断言：重新读取 CSV 文件，校验表头 20 字段、行数及 conflict 标志
	std::ifstream in_file(csv_file);
	assert(in_file.is_open() && "[断言失败] 无法重新打开生成的 CSV 文件！");

	std::string header_line;
	std::getline(in_file, header_line);

	// 校验字段数是否为 20 个
	int field_count = 0;
	std::stringstream ss(header_line);
	std::string field;
	while (std::getline(ss, field, ',')) {
		field_count++;
	}
	assert(field_count == 20 && "[断言失败] CSV 落盘表头字段数不是 20 个！");

	// 校验数据总行数 (应为 300 行) 以及第 50 步冲突位的正确落盘
	int line_count = 0;
	bool found_conflict_in_file = false;
	std::string data_line;
	while (std::getline(in_file, data_line)) {
		if (data_line.empty()) continue;
		line_count++;
		// 简单校验包含 conflict 标志 1 的记录
		if (data_line.find(",1,") != std::string::npos || data_line.rfind(",1") == data_line.length() - 2) {
			found_conflict_in_file = true;
		}
	}
	in_file.close();

	assert(line_count == 300 && "[断言失败] CSV 实测落盘数据行数不是 300 行！");
	assert(found_conflict_in_file && "[断言失败] CSV 落盘文件中未检测到写入的冲突标志！");
	std::cout << "[3/4] CSV 落盘断言通过：成功验证 20 字段表头、300 行数据及冲突标志落盘。" << std::endl;

	// 4. 验证 Metrics 指标计算
	PerformanceMetrics metrics = MetricsCalculator::evaluate(history_data);
	std::cout << "[4/4] Metrics 指标计算结果:" << std::endl;
	std::cout << "      - 接收总数据包数: " << metrics.total_records << " 个" << std::endl;
	std::cout << "      - 冲突警告总帧数: " << metrics.total_conflicts << " 帧" << std::endl;
	std::cout << "      - 最小安全距离:   " << metrics.min_safety_margin << " m [MOCK PLACEHOLDER]" << std::endl;
	MetricsCalculator::printReport(metrics);

	std::cout << "=================== [所有功能验证全部通过] ===================" << std::endl;
}

// 2. 健壮性与边界测试 (修复 > 999m Bug 并补充断言)
void test_robustness() {
	std::cout << "\n=================== [异常与边界测试] ===================" << std::endl;

	// 测试 A: 空历史数据传入 MetricsCalculator（防除以零崩溃）
	std::vector<UAVStatus> empty_history;
	auto empty_metrics = MetricsCalculator::evaluate(empty_history);
	assert(empty_metrics.total_records == 0);
	assert(empty_metrics.avg_compute_time_ms == 0.0);
	assert(empty_metrics.min_safety_margin == 0.0);
	std::cout << "[PASS] 空数据计算防御测试通过。" << std::endl;

	// 测试 B: 未调用 init() 直接 logStatus（防内存/指针非法访问）
	CsvLogger uninit_logger;
	UAVStatus dummy_status;
	uninit_logger.logStatus(dummy_status);
	std::cout << "[PASS] 未初始化 Logger 安全写入防御测试通过。" << std::endl;

	// 测试 C: 【队长反馈补测】所有真实间距都 > 999 m 的情况 (如 1500m 与 2000m)
	UAVStatus far_status1;
	far_status1.min_separation_m = 1500.0;
	UAVStatus far_status2;
	far_status2.min_separation_m = 2000.0;

	std::vector<UAVStatus> far_history = { far_status1, far_status2 };
	auto far_metrics = MetricsCalculator::evaluate(far_history);
	assert(far_metrics.min_safety_margin == 1500.0 && "[断言失败] 间距大于999m时最小值更新错误，保持了默认值！");
	std::cout << "[PASS] 全过程安全间距 > 999m (1500m/2000m) 边界计算测试通过。" << std::endl;

	// 测试 D: 极端小数据与高耗时
	UAVStatus extreme_status;
	extreme_status.min_separation_m = 0.001;
	extreme_status.compute_time_ms = 999.0;
	extreme_status.conflict = 2;

	std::vector<UAVStatus> extreme_history = { extreme_status };
	auto extreme_metrics = MetricsCalculator::evaluate(extreme_history);
	assert(extreme_metrics.min_safety_margin == 0.001);
	assert(extreme_metrics.max_compute_time_ms == 999.0);
	assert(extreme_metrics.total_conflicts == 1);
	std::cout << "[PASS] 极限边界值更新与统计测试通过。" << std::endl;

	std::cout << "=================== [边界测试全部通过] ===================" << std::endl;
}

int main() {
	test_normal_logging();
	test_robustness();
	return 0;
}