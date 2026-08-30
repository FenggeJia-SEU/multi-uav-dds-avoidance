#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/monitoring/CommunicationSystemStatusSink.hpp"
#include "multi_uav/monitoring/SystemStatusMonitoringApplication.hpp"

#include <iostream>
#include <vector>

namespace
{
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;
	namespace monitoring = multi_uav::monitoring;

	class MutableMonitoringSource final :
		public monitoring::ISystemStatusDataSource
	{
	public:
		monitoring::SystemStatusMonitoringInput readLatest() override
		{
			return input;
		}

		monitoring::SystemStatusMonitoringInput input;
	};

	core::UavState makeState(
		core::UavId uav_id,
		core::TimestampMs timestamp_ms)
	{
		core::UavState state;
		state.uav_id = uav_id;
		state.timestamp_ms = timestamp_ms;
		return state;
	}

	int fail(
		const char* message,
		communication::MockCommunication& monitor_node,
		communication::MockCommunication& observer_node)
	{
		observer_node.stop();
		monitor_node.stop();

		std::cerr << "[FAIL] " << message << std::endl;
		return 1;
	}
}

int main()
{
	// 监控节点编号必须与 SYSTEM_STATUS 中的 reporter_id 保持一致。
	const core::UavId reporter_id = 9000;

	communication::MockCommunication monitor_node;
	communication::MockCommunication observer_node;

	if (!monitor_node.start(reporter_id) ||
		!observer_node.start(10))
	{
		return fail(
			"failed to start Mock communication nodes",
			monitor_node,
			observer_node);
	}

	MutableMonitoringSource source;
	source.input.experiment_running = true;
	source.input.communication_healthy = true;
	source.input.latest_uav_states.push_back(
		makeState(1, 900));
	source.input.latest_uav_states.push_back(
		makeState(2, 950));
	source.input.dropped_state_count = 4;
	source.input.max_compute_time_ms = 8.0;

	monitoring::CommunicationSystemStatusSink sink(monitor_node);

	monitoring::SystemStatusMonitoringConfig config;
	config.reporter_id = reporter_id;
	config.publish_period_ms = 1000;
	config.stale_after_ms = 300;
	config.compute_time_budget_ms = 50.0;
	config.critical_stale_uav_count = 2;

	monitoring::SystemStatusMonitoringApplication application(
		config, source, sink);

	if (application.step(1000) !=
		monitoring::SystemStatusMonitoringStepResult::Published)
	{
		return fail(
			"first system status was not published",
			monitor_node,
			observer_node);
	}

	std::vector<core::SystemStatus> received =
		observer_node.takeReceivedSystemStatuses();

	if (received.size() != 1 ||
		received.front().reporter_id != reporter_id ||
		received.front().sequence_number != 1 ||
		received.front().timestamp_ms != 1000 ||
		received.front().health_level !=
			core::SystemHealthLevel::HEALTHY ||
		received.front().active_uav_count != 2 ||
		received.front().stale_uav_count != 0 ||
		received.front().dropped_state_count != 4 ||
		received.front().max_state_age_ms != 100 ||
		received.front().max_compute_time_ms != 8.0)
	{
		return fail(
			"observer received an incorrect healthy snapshot",
			monitor_node,
			observer_node);
	}

	if (application.step(1999) !=
		monitoring::SystemStatusMonitoringStepResult::NotDue ||
		!observer_node.takeReceivedSystemStatuses().empty())
	{
		return fail(
			"monitor published before the 1 Hz period elapsed",
			monitor_node,
			observer_node);
	}

	source.input.latest_uav_states.clear();
	source.input.latest_uav_states.push_back(
		makeState(1, 2000));
	source.input.latest_uav_states.push_back(
		makeState(2, 1500));

	if (application.step(2000) !=
		monitoring::SystemStatusMonitoringStepResult::Published)
	{
		return fail(
			"second system status was not published",
			monitor_node,
			observer_node);
	}

	received = observer_node.takeReceivedSystemStatuses();

	if (received.size() != 1 ||
		received.front().sequence_number != 2 ||
		received.front().health_level !=
			core::SystemHealthLevel::DEGRADED ||
		received.front().active_uav_count != 1 ||
		received.front().stale_uav_count != 1 ||
		received.front().max_state_age_ms != 500)
	{
		return fail(
			"observer received an incorrect degraded snapshot",
			monitor_node,
			observer_node);
	}

	// 通信节点停止后会拒绝写入，但监控应用仍消耗序列号 3，确保通信恢复后
	// 接收端看到的下一条有效消息继续保持严格单调递增。
	monitor_node.stop();

	if (application.step(3000) !=
		monitoring::SystemStatusMonitoringStepResult::PublishFailed ||
		!observer_node.takeReceivedSystemStatuses().empty())
	{
		return fail(
			"stopped communication did not report publish failure",
			monitor_node,
			observer_node);
	}

	if (!monitor_node.start(reporter_id))
	{
		return fail(
			"failed to restart monitor communication node",
			monitor_node,
			observer_node);
	}

	source.input.latest_uav_states.clear();
	source.input.latest_uav_states.push_back(
		makeState(1, 4000));
	source.input.latest_uav_states.push_back(
		makeState(2, 4000));

	if (application.step(4000) !=
		monitoring::SystemStatusMonitoringStepResult::Published)
	{
		return fail(
			"system status was not published after restart",
			monitor_node,
			observer_node);
	}

	received = observer_node.takeReceivedSystemStatuses();

	if (received.size() != 1 ||
		received.front().sequence_number != 4 ||
		received.front().health_level !=
			core::SystemHealthLevel::HEALTHY)
	{
		return fail(
			"sequence did not remain monotonic across a failed write",
			monitor_node,
			observer_node);
	}

	observer_node.stop();
	monitor_node.stop();

	std::cout
		<< "System status monitoring Mock integration test passed."
		<< std::endl;
	return 0;
}
