#include "multi_uav/monitoring/SystemStatusMonitoringApplication.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
	namespace core = multi_uav::core;
	namespace monitoring = multi_uav::monitoring;

	bool check(bool condition, const std::string& name)
	{
		if (!condition)
		{
			std::cerr << "[FAIL] " << name << std::endl;
			return false;
		}

		return true;
	}

	core::UavState makeState(
		core::UavId uav_id,
		core::TimestampMs timestamp_ms)
	{
		core::UavState state;
		state.uav_id = uav_id;
		state.timestamp_ms = timestamp_ms;
		return state;
	}

	monitoring::SystemStatusMonitoringConfig makeConfig()
	{
		monitoring::SystemStatusMonitoringConfig config;
		config.reporter_id = 9000;
		config.publish_period_ms = 1000;
		config.stale_after_ms = 300;
		config.compute_time_budget_ms = 50.0;
		config.critical_stale_uav_count = 2;
		return config;
	}

	class StubSource final :
		public monitoring::ISystemStatusDataSource
	{
	public:
		monitoring::SystemStatusMonitoringInput readLatest() override
		{
			++read_calls;
			return input;
		}

		monitoring::SystemStatusMonitoringInput input;
		int read_calls = 0;
	};

	class RecordingSink final : public monitoring::ISystemStatusSink
	{
	public:
		bool publish(const core::SystemStatus& status) override
		{
			statuses.push_back(status);
			return publish_succeeds;
		}

		bool publish_succeeds = true;
		std::vector<core::SystemStatus> statuses;
	};

	// 验证健康快照的字段汇总、首次立即发布和 1 Hz 周期控制。
	bool testHealthyAggregationAndCadence()
	{
		StubSource source;
		RecordingSink sink;
		monitoring::SystemStatusMonitoringApplication application(
			makeConfig(), source, sink);

		source.input.experiment_running = true;
		source.input.communication_healthy = true;
		source.input.latest_uav_states.push_back(
			makeState(1, 900));
		source.input.latest_uav_states.push_back(
			makeState(2, 850));
		source.input.dropped_state_count = 3;
		source.input.max_compute_time_ms = 12.5;

		if (!check(
			application.step(1000) ==
				monitoring::SystemStatusMonitoringStepResult::Published,
			"first step publishes immediately") ||
			!check(sink.statuses.size() == 1,
				"healthy snapshot was published once"))
		{
			return false;
		}

		const core::SystemStatus& status = sink.statuses.front();

		if (!check(status.reporter_id == 9000,
			"reporter ID is copied from configuration") ||
			!check(status.sequence_number == 1,
				"first sequence number is one") ||
			!check(status.timestamp_ms == 1000,
				"status uses application step time") ||
			!check(status.health_level ==
				core::SystemHealthLevel::HEALTHY,
				"fresh states produce HEALTHY") ||
			!check(status.active_uav_count == 2,
				"fresh UAVs are counted as active") ||
			!check(status.stale_uav_count == 0,
				"healthy snapshot has no stale UAV") ||
			!check(status.max_state_age_ms == 150,
				"maximum state age is calculated from timestamps") ||
			!check(status.dropped_state_count == 3,
				"cumulative dropped count is preserved") ||
			!check(std::fabs(status.max_compute_time_ms - 12.5) < 1e-9,
				"real maximum compute time is preserved"))
		{
			return false;
		}

		return
			check(
				application.step(1999) ==
					monitoring::SystemStatusMonitoringStepResult::NotDue,
				"publication is throttled before one second") &&
			check(source.read_calls == 1,
				"not-due step does not read a new snapshot") &&
			check(
				application.step(2000) ==
					monitoring::SystemStatusMonitoringStepResult::Published,
				"publication is due at one second") &&
			check(sink.statuses.back().sequence_number == 2,
				"sequence number increases on the next period");
	}

	// 验证少量状态过期时降级、大量过期或通信异常时严重告警。
	bool testDegradedAndCriticalPolicies()
	{
		StubSource source;
		RecordingSink sink;
		monitoring::SystemStatusMonitoringApplication application(
			makeConfig(), source, sink);

		source.input.experiment_running = true;
		source.input.communication_healthy = true;
		source.input.latest_uav_states.push_back(
			makeState(1, 1000));
		source.input.latest_uav_states.push_back(
			makeState(2, 600));

		if (!check(
			application.step(1000) ==
				monitoring::SystemStatusMonitoringStepResult::Published,
			"degraded snapshot publishes") ||
			!check(sink.statuses.back().health_level ==
				core::SystemHealthLevel::DEGRADED,
				"one stale UAV produces DEGRADED") ||
			!check(sink.statuses.back().active_uav_count == 1 &&
				sink.statuses.back().stale_uav_count == 1,
				"fresh and stale counts are separated"))
		{
			return false;
		}

		source.input.latest_uav_states.clear();
		source.input.latest_uav_states.push_back(
			makeState(1, 1500));
		source.input.latest_uav_states.push_back(
			makeState(2, 1500));

		if (!check(
			application.step(2000) ==
				monitoring::SystemStatusMonitoringStepResult::Published,
			"critical stale snapshot publishes") ||
			!check(sink.statuses.back().health_level ==
				core::SystemHealthLevel::CRITICAL,
				"two stale UAVs produce CRITICAL"))
		{
			return false;
		}

		source.input.latest_uav_states.clear();
		source.input.latest_uav_states.push_back(
			makeState(1, 3000));
		source.input.communication_healthy = false;

		return
			check(
				application.step(3000) ==
					monitoring::SystemStatusMonitoringStepResult::Published,
				"communication failure snapshot publishes") &&
			check(sink.statuses.back().health_level ==
				core::SystemHealthLevel::CRITICAL,
				"communication failure produces CRITICAL");
	}

	// 验证未运行、计算超时以及运行中没有状态数据时的健康等级。
	bool testStoppedComputeTimeoutAndMissingStates()
	{
		StubSource source;
		RecordingSink sink;
		monitoring::SystemStatusMonitoringApplication application(
			makeConfig(), source, sink);

		source.input.experiment_running = false;
		source.input.communication_healthy = false;

		if (!check(
			application.step(1000) ==
				monitoring::SystemStatusMonitoringStepResult::Published,
			"stopped snapshot publishes") ||
			!check(sink.statuses.back().health_level ==
				core::SystemHealthLevel::UNKNOWN,
				"stopped experiment reports UNKNOWN"))
		{
			return false;
		}

		source.input.experiment_running = true;
		source.input.communication_healthy = true;
		source.input.latest_uav_states.push_back(
			makeState(1, 2000));
		source.input.max_compute_time_ms = 50.1;

		if (!check(
			application.step(2000) ==
				monitoring::SystemStatusMonitoringStepResult::Published,
			"compute timeout snapshot publishes") ||
			!check(sink.statuses.back().health_level ==
				core::SystemHealthLevel::DEGRADED,
				"compute timeout produces DEGRADED"))
		{
			return false;
		}

		source.input.latest_uav_states.clear();
		source.input.max_compute_time_ms = 0.0;

		return
			check(
				application.step(3000) ==
					monitoring::SystemStatusMonitoringStepResult::Published,
				"missing state snapshot publishes") &&
			check(sink.statuses.back().health_level ==
				core::SystemHealthLevel::CRITICAL,
				"running experiment without UAV states is CRITICAL");
	}

	// 验证非法输入清洗、发布失败和系统时钟倒退保护。
	bool testInvalidInputFailedPublishAndClockRollback()
	{
		StubSource source;
		RecordingSink sink;
		monitoring::SystemStatusMonitoringApplication application(
			makeConfig(), source, sink);

		source.input.experiment_running = true;
		source.input.communication_healthy = true;
		source.input.latest_uav_states.push_back(
			makeState(1, 1100));
		source.input.max_compute_time_ms =
			std::numeric_limits<double>::quiet_NaN();
		sink.publish_succeeds = false;

		if (!check(
			application.step(1000) ==
				monitoring::SystemStatusMonitoringStepResult::PublishFailed,
			"sink failure is reported") ||
			!check(sink.statuses.back().sequence_number == 1,
				"failed attempt uses the first sequence") ||
			!check(sink.statuses.back().health_level ==
				core::SystemHealthLevel::CRITICAL,
				"future timestamp or invalid compute input is CRITICAL") ||
			!check(sink.statuses.back().max_compute_time_ms == 0.0,
				"invalid compute time is sanitized for the DDS contract"))
		{
			return false;
		}

		source.input.latest_uav_states.clear();
		source.input.latest_uav_states.push_back(
			makeState(1, 100));
		source.input.max_compute_time_ms = 1.0;
		sink.publish_succeeds = true;

		return
			check(
				application.step(100) ==
					monitoring::SystemStatusMonitoringStepResult::Published,
				"clock rollback starts a new publication period") &&
			check(sink.statuses.back().sequence_number == 2,
				"sequence remains monotonic after failure and rollback");
	}

	// 验证无法生成合法 DDS 消息的配置会在构造阶段被拒绝。
	bool testInvalidConfigurationIsRejected()
	{
		StubSource source;
		RecordingSink sink;
		monitoring::SystemStatusMonitoringConfig config = makeConfig();
		config.reporter_id = 0;

		try
		{
			monitoring::SystemStatusMonitoringApplication application(
				config, source, sink);
			(void)application;
		}
		catch (const std::invalid_argument&)
		{
			return true;
		}

		return check(false, "zero reporter ID is rejected");
	}
}

int main()
{
	if (!testHealthyAggregationAndCadence() ||
		!testDegradedAndCriticalPolicies() ||
		!testStoppedComputeTimeoutAndMissingStates() ||
		!testInvalidInputFailedPublishAndClockRollback() ||
		!testInvalidConfigurationIsRejected())
	{
		return 1;
	}

	std::cout
		<< "System status monitoring application tests passed."
		<< std::endl;
	return 0;
}
