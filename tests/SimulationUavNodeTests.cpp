#include "multi_uav/simulation/SimulationUavNode.hpp"
#include "multi_uav/communication/MockCommunication.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace
{
	namespace core = multi_uav::core;
	namespace simulation = multi_uav::simulation;
	using multi_uav::communication::MockCommunication;
	using simulation::SimulationUavNode;
	using simulation::SimulationUavNodeStepStatus;

	void require(bool ok, const char* message)
	{
		if (!ok) throw std::runtime_error(message);
	}
	bool near(double a, double b) { return std::abs(a - b) < 1.0e-9; }
	core::UavState initial(core::UavId id = 7, core::TimestampMs time = 1000)
	{
		core::UavState value;
		value.uav_id = id;
		value.timestamp_ms = time;
		value.position.up_m = 50.0;
		return value;
	}
	core::AvoidanceCommand command(core::UavId id, core::TimestampMs time, double speed)
	{
		core::AvoidanceCommand value;
		value.uav_id = id;
		value.timestamp_ms = time;
		value.active = true;
		value.desired_velocity.east_mps = speed;
		return value;
	}
	void success(const simulation::SimulationUavNodeStepResult& result)
	{
		require(result.status == SimulationUavNodeStepStatus::Success &&
			result.state_advanced && result.state_published, "step and publication must succeed");
	}

	// 仅用于注入 Mock 正常路由不会交给 Node 的错 ID/乱序命令，以及发布失败。
	// 正常端到端链路使用下面测试中的真实 MockCommunication。
	class FaultCommunication final : public multi_uav::communication::ICommunication
	{
	public:
		bool pending = false;
		bool fail_publish = false;
		int take_count = 0;
		int publish_count = 0;
		core::AvoidanceCommand input;
		core::UavState output;
		bool start(core::UavId) override { return true; }
		void stop() override {}
		bool publishState(const core::UavState& state) override
		{
			++publish_count;
			output = state;
			return !fail_publish;
		}
		bool takeLatestAvoidanceCommand(core::AvoidanceCommand& value) override
		{
			++take_count;
			if (!pending) return false;
			value = input;
			pending = false;
			return true;
		}
		std::vector<core::UavState> takeReceivedStates() override { return {}; }
		bool publishAvoidanceCommand(const core::AvoidanceCommand&) override { return false; }
		bool publishCollisionAlert(const core::CollisionAlert&) override { return false; }
		std::vector<core::CollisionAlert> takeReceivedCollisionAlerts() override { return {}; }
		bool publishMissionCommand(const core::MissionCommand&) override { return false; }
		bool takeLatestMissionCommand(core::TimestampMs, core::MissionCommand&) override { return false; }
		bool publishSystemStatus(const core::SystemStatus&) override { return false; }
		std::vector<core::SystemStatus> takeReceivedSystemStatuses() override { return {}; }
		void inject(const core::AvoidanceCommand& value) { input = value; pending = true; }
	};

	void initialPublicationAndNoCommandStop()
	{
		MockCommunication transport, observer;
		require(transport.start(7) && observer.start(99), "start Mock nodes");
		auto state = initial();
		state.velocity.east_mps = 4.0;
		SimulationUavNode node(transport, state, {});
		require(node.publishState(), "publish initial state");
		auto states = observer.takeReceivedStates();
		require(states.size() == 1 && states[0].timestamp_ms == 1000 &&
			near(states[0].velocity.east_mps, 4.0), "initial publish must not change state");
		const auto result = node.step();
		success(result);
		require(result.conservative_stop && !result.command_received, "no command stops at Node layer");
		require(node.state().timestamp_ms == 1100 && near(node.state().position.east_m, 0.0) &&
			near(node.state().velocity.east_mps, 0.0), "stop still advances exactly 100 ms");
		states = observer.takeReceivedStates();
		require(states.size() == 1 && states[0].timestamp_ms == 1100, "publish post-step state once");
	}

	void activeInactiveAndThreeDimensionalLimit()
	{
		MockCommunication transport, planner;
		require(transport.start(7) && planner.start(99), "start command link");
		simulation::SimulationUavNodeConfig config;
		config.max_speed_mps = 6.5;
		SimulationUavNode node(transport, initial(), config);
		auto cmd = command(7, 1000, 3.0);
		cmd.desired_velocity.north_mps = 4.0;
		cmd.desired_velocity.up_mps = 12.0;
		require(planner.publishAvoidanceCommand(cmd), "send active command");
		const auto first = node.step();
		success(first);
		require(first.command_accepted && !first.conservative_stop, "accept active command");
		require(near(node.state().velocity.east_mps, 1.5) &&
			near(node.state().velocity.north_mps, 2.0) &&
			near(node.state().velocity.up_mps, 6.0) &&
			near(node.state().position.up_m, 50.6), "preserve simulator 3D limit");
		cmd = command(7, 1100, -2.0);
		cmd.active = false;
		require(planner.publishAvoidanceCommand(cmd), "send inactive command");
		const auto second = node.step();
		success(second);
		require(second.command_accepted && near(node.state().velocity.east_mps, -2.0) &&
			near(node.state().position.east_m, -0.05), "inactive command executes desired velocity");
	}

	void cachedCommandExpiresAndNewCommandResumes()
	{
		MockCommunication transport, planner;
		require(transport.start(7) && planner.start(99), "start freshness link");
		SimulationUavNode node(transport, initial(), {});
		require(planner.publishAvoidanceCommand(command(7, 1000, 2.0)), "send velocity");
		for (int i = 0; i < 4; ++i)
		{
			const auto result = node.step();
			success(result);
			require(!result.conservative_stop, "age 0/100/200/300 stays valid at step start");
		}
		const auto expired = node.step();
		success(expired);
		require(expired.conservative_stop && node.state().timestamp_ms == 1500 &&
			near(node.state().position.east_m, 0.8), "expired cache must stop instead of renewing timestamp");
		require(planner.publishAvoidanceCommand(command(7, 1500, 3.0)), "send recovery velocity");
		const auto resumed = node.step();
		success(resumed);
		require(resumed.command_accepted && near(node.state().position.east_m, 1.1),
			"fresh external command resumes without mission provider in Node");
	}

	void configurableAgeCannotRelaxAdapter()
	{
		FaultCommunication transport;
		simulation::SimulationUavNodeConfig config;
		config.max_command_age_ms = 150;
		SimulationUavNode strict(transport, initial(), config);
		transport.inject(command(7, 850, 2.0));
		success(strict.step());
		require(near(strict.state().position.east_m, 0.2), "configured age boundary accepted");
		const auto expired = strict.step();
		success(expired);
		require(expired.conservative_stop && near(strict.state().position.east_m, 0.2), "stricter age enforced");
		config.max_command_age_ms = 500;
		SimulationUavNode relaxed(transport, initial(), config);
		transport.inject(command(7, 699, 9.0));
		const auto rejected = relaxed.step();
		success(rejected);
		require(!rejected.command_accepted && rejected.conservative_stop,
			"Node must not bypass Adapter 300 ms rejection");
		transport.inject(command(7, 900, 2.0));
		success(relaxed.step()); // now 1100, age 200
		success(relaxed.step()); // now 1200, age 300
		const auto adapter_expired = relaxed.step(); // now 1300, age 400
		success(adapter_expired);
		require(adapter_expired.conservative_stop && near(relaxed.state().position.east_m, 0.4),
			"cached command must also respect Adapter age limit");
		config.max_command_age_ms = 0;
		SimulationUavNode same_time_only(transport, initial(), config);
		transport.inject(command(7, 1000, 1.0));
		success(same_time_only.step());
		require(same_time_only.step().conservative_stop, "zero max age only accepts current timestamp");
	}

	void rejectedSamplesPreserveValidCache()
	{
		for (int bad = 0; bad < 6; ++bad)
		{
			FaultCommunication transport;
			SimulationUavNode node(transport, initial(), {});
			transport.inject(command(7, 1000, 2.0));
			success(node.step());
			auto invalid = command(7, 1100, 9.0);
			if (bad == 0) invalid.uav_id = 42;
			if (bad == 1) invalid.timestamp_ms = 1101;
			if (bad == 2) invalid.timestamp_ms = 799;
			if (bad == 3) invalid.desired_velocity.up_mps = std::numeric_limits<double>::quiet_NaN();
			if (bad == 4) invalid.timestamp_ms = 1000;
			if (bad == 5) invalid.timestamp_ms = 999;
			transport.inject(invalid);
			const auto result = node.step();
			success(result);
			require(result.command_received && !result.command_accepted && !result.conservative_stop &&
				near(node.state().position.east_m, 0.4), "bad sample cannot replace usable cache");
			require(transport.take_count == 2 && transport.publish_count == 2, "one take and publish per step");
		}
	}

	void mockLatestOnlyAndIndependentNodes()
	{
		MockCommunication a, b, planner;
		require(a.start(7) && b.start(42) && planner.start(99), "start three Mock endpoints");
		SimulationUavNode first(a, initial(7), {}), second(b, initial(42), {});
		require(planner.publishAvoidanceCommand(command(7, 800, 1.0)) &&
			planner.publishAvoidanceCommand(command(7, 1000, 2.0)) &&
			planner.publishAvoidanceCommand(command(7, 900, 9.0)) &&
			planner.publishAvoidanceCommand(command(42, 1000, -3.0)), "publish out-of-order commands");
		success(first.step());
		success(second.step());
		require(near(first.state().position.east_m, 0.2) && near(second.state().position.east_m, -0.3),
			"routing and latest-only contract");
		const auto states = planner.takeReceivedStates();
		require(states.size() == 2 && states[0].uav_id == 7 && states[1].uav_id == 42,
			"two independent simulated UAVs publish their own state");
		core::AvoidanceCommand consumed;
		require(!a.takeLatestAvoidanceCommand(consumed), "take consumed pending command");
	}

	void currentTransportFutureTimestampLimitationStopsSafely()
	{
		// 回归记录现有通信契约的限制，不在 Node 中伪造“取回被通信层丢弃的样本”。
		MockCommunication transport, planner;
		require(transport.start(7) && planner.start(99), "start future timestamp test");
		SimulationUavNode node(transport, initial(), {});
		require(planner.publishAvoidanceCommand(command(7, 5000, 9.0)), "send future sample");
		require(node.step().conservative_stop, "reject future sample");
		require(planner.publishAvoidanceCommand(command(7, 1100, 2.0)), "DDS write can succeed without accepted sample");
		const auto blocked = node.step();
		success(blocked);
		require(!blocked.command_received && blocked.conservative_stop &&
			near(node.state().position.east_m, 0.0), "communication watermark may suppress later normal sample");
	}

	void publicationFailureDoesNotCauseDoubleStep()
	{
		FaultCommunication transport;
		SimulationUavNode node(transport, initial(), {});
		transport.inject(command(7, 1000, 2.0));
		transport.fail_publish = true;
		const auto failure = node.step();
		require(failure.status == SimulationUavNodeStepStatus::StatePublishFailed &&
			failure.state_advanced && !failure.state_published && node.state().timestamp_ms == 1100,
			"failed publication reports committed step");
		transport.fail_publish = false;
		require(node.publishState() && node.state().timestamp_ms == 1100 &&
			transport.take_count == 1, "publication retry must not take or advance");
		const auto next = node.step();
		success(next);
		require(next.conservative_stop && near(node.state().position.east_m, 0.2),
			"failed publication clears cached command before next step");
	}

	void failedSimulationDoesNotPublish()
	{
		FaultCommunication transport;
		const auto max_time = std::numeric_limits<core::TimestampMs>::max();
		SimulationUavNode node(transport, initial(7, max_time - 50), {});
		transport.inject(command(7, max_time - 50, 2.0));
		const auto failure = node.step();
		require(failure.status == SimulationUavNodeStepStatus::SimulationStepFailed &&
			!failure.state_advanced && !failure.state_published && transport.publish_count == 0 &&
			node.state().timestamp_ms == max_time - 50 && near(node.state().position.east_m, 0.0),
			"failed step is atomic and unpublished");
	}

	void doesNotConsumeMissionCommands()
	{
		MockCommunication transport, planner;
		require(transport.start(7) && planner.start(99), "start mission isolation test");
		SimulationUavNode node(transport, initial(), {});
		core::MissionCommand mission;
		mission.target_uav_id = 7;
		mission.mission_id = 1;
		mission.sequence_number = 1;
		mission.timestamp_ms = 1000;
		mission.valid_until_ms = 5000;
		mission.command_type = core::MissionCommandType::START;
		require(planner.publishMissionCommand(mission), "send mission");
		success(node.step());
		core::MissionCommand received;
		require(transport.takeLatestMissionCommand(1100, received) && received.mission_id == 1,
			"mission application retains its own consumption boundary");
	}
} // namespace

int main()
{
	try
	{
		initialPublicationAndNoCommandStop();
		activeInactiveAndThreeDimensionalLimit();
		cachedCommandExpiresAndNewCommandResumes();
		configurableAgeCannotRelaxAdapter();
		rejectedSamplesPreserveValidCache();
		mockLatestOnlyAndIndependentNodes();
		currentTransportFutureTimestampLimitationStopsSafely();
		publicationFailureDoesNotCauseDoubleStep();
		failedSimulationDoesNotPublish();
		doesNotConsumeMissionCommands();
	}
	catch (const std::exception& error)
	{
		std::cerr << "[FAIL] SimulationUavNode: " << error.what() << std::endl;
		return EXIT_FAILURE;
	}
	std::cout << "[PASS] SimulationUavNode: 10 test groups" << std::endl;
	return EXIT_SUCCESS;
}
