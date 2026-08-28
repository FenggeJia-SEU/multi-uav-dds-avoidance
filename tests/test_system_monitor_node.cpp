#include <iostream>
#include <cassert>
#include <vector>

#include "multi_uav/monitoring/system_monitor_node.hpp"
#include "multi_uav/communication/MockCommunication.hpp"

// 基础单架无人机 State Age 计算测试
void testSystemMonitorNodeBasic() {
	using namespace multi_uav;

	// 1. 创建接收节点 (监控节点挂载该通信实例，分配本机 ID 100)
	communication::MockCommunication receiver_comm;
	receiver_comm.start(100);

	// 2. 创建发送节点 (模拟全网其他无人机，分配 ID 101)
	communication::MockCommunication sender_comm;
	sender_comm.start(101);

	monitoring::CsvLogger logger;
	logger.init("test_monitor_node_output.csv");

	// 将接收节点传入监控组件
	monitoring::SystemMonitorNode monitor(&receiver_comm, &logger);

	// 3. 构造一帧时间戳为 1000ms 的测试状态数据
	core::UavState state1;
	state1.uav_id = 101;
	state1.timestamp_ms = 1000;
	state1.position.east_m = 10.0;
	state1.position.north_m = 20.0;
	state1.position.up_m = 5.0;

	// 4. 发送节点发布状态，数据会自动流转到接收节点的队列中
	sender_comm.publishState(state1);

	// 5. 传入当前系统时间 1080ms 运行单次轮询
	auto results = monitor.spinOnce(1080);

	// 6. 校验结果
	assert(results.size() == 1);
	assert(results[0].state.uav_id == 101);
	// 校验 State Age：1080 - 1000 = 80ms
	assert(results[0].state_age_ms == 80);

	logger.close();
	receiver_comm.stop();
	sender_comm.stop();

	std::cout << "[PASS] Test 1: SystemMonitorNode Basic StateAge Test Passed!\n";
}

// 扩展测试 1：多无人机并发接收测试
void testSystemMonitorNodeMultiUav() {
	using namespace multi_uav;

	communication::MockCommunication receiver_comm;
	receiver_comm.start(100);

	// 创建 3 个无人机发送节点 (ID: 101, 102, 103)
	communication::MockCommunication sender1, sender2, sender3;
	sender1.start(101);
	sender2.start(102);
	sender3.start(103);

	monitoring::CsvLogger logger;
	logger.init("test_monitor_multi_uav_output.csv");

	monitoring::SystemMonitorNode monitor(&receiver_comm, &logger);

	// 构造 3 架无人机的状态数据
	core::UavState s1, s2, s3;
	s1.uav_id = 101; s1.timestamp_ms = 2000;
	s2.uav_id = 102; s2.timestamp_ms = 2020;
	s3.uav_id = 103; s3.timestamp_ms = 2050;

	// 并发发布状态数据
	sender1.publishState(s1);
	sender2.publishState(s2);
	sender3.publishState(s3);

	// 传入当前系统时间 2100ms
	auto results = monitor.spinOnce(2100);

	// 校验接收数量
	assert(results.size() == 3);

	// 校验每架无人机的延迟计算
	for (const auto& status : results) {
		if (status.state.uav_id == 101) {
			assert(status.state_age_ms == 100); // 2100 - 2000
		}
		else if (status.state.uav_id == 102) {
			assert(status.state_age_ms == 80);  // 2100 - 2020
		}
		else if (status.state.uav_id == 103) {
			assert(status.state_age_ms == 50);  // 2100 - 2050
		}
	}

	logger.close();
	receiver_comm.stop();
	sender1.stop();
	sender2.stop();
	sender3.stop();

	std::cout << "[PASS] Test 2: SystemMonitorNode Multi-UAV Concurrent Test Passed!\n";
}

// 扩展测试 2：未来时间戳/时钟异常防护测试
void testSystemMonitorNodeFutureTimestamp() {
	using namespace multi_uav;

	communication::MockCommunication receiver_comm;
	receiver_comm.start(100);

	communication::MockCommunication sender_comm;
	sender_comm.start(101);

	monitoring::SystemMonitorNode monitor(&receiver_comm, nullptr);

	// 构造未来时间戳数据 (1500ms > 当前系统时间 1000ms)
	core::UavState future_state;
	future_state.uav_id = 101;
	future_state.timestamp_ms = 1500;

	sender_comm.publishState(future_state);

	auto results = monitor.spinOnce(1000);

	assert(results.size() == 1);
	// 防护机制触发，state_age_ms 强制归零
	assert(results[0].state_age_ms == 0);

	receiver_comm.stop();
	sender_comm.stop();

	std::cout << "[PASS] Test 3: SystemMonitorNode Future Timestamp Defense Test Passed!\n";
}

int main() {
	testSystemMonitorNodeBasic();
	testSystemMonitorNodeMultiUav();
	testSystemMonitorNodeFutureTimestamp();
	return 0;
}