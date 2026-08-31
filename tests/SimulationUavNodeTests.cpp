#include "multi_uav/simulation/SimulationUavNode.hpp"
#include "multi_uav/communication/MockCommunication.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{
    namespace core = multi_uav::core;
    namespace app = multi_uav::application;
    namespace sim = multi_uav::simulation;
    using multi_uav::communication::MockCommunication;
    using app::MissionExecutionState;
    using sim::SimulationUavNodeStepStatus;

    void require(bool ok, const char* message)
    {
        if (!ok) throw std::runtime_error(message);
    }

    bool near(double a, double b) { return std::abs(a - b) < 1.0e-9; }

    core::UavState initial(core::TimestampMs time = 1000)
    {
        core::UavState value;
        value.uav_id = 7;
        value.timestamp_ms = time;
        value.position.up_m = 50.0;
        return value;
    }

    core::AvoidanceCommand command(core::TimestampMs time, double speed = 2.0)
    {
        core::AvoidanceCommand value;
        value.uav_id = 7;
        value.timestamp_ms = time;
        value.active = true;
        value.desired_velocity.east_mps = speed;
        return value;
    }

    void advanced(const sim::SimulationUavNodeStepResult& result)
    {
        require(result.status == SimulationUavNodeStepStatus::Success &&
            result.state_advanced && result.state_published, "control cycle must advance and publish");
    }

    void frozen(const sim::SimulationUavNodeStepResult& result)
    {
        require(result.status == SimulationUavNodeStepStatus::NotAdvancing &&
            !result.state_advanced && !result.command_received, "inactive mission must not consume or advance");
    }

    // 正常路由、缓存、序号、Mission 有效期全部委托真实 Mock，不在测试桩重写。
    // 仅为调用计数、发布失败及“绕过通信路由的坏样本”提供测试入口。
    class ObservedCommunication final : public multi_uav::communication::ICommunication
    {
    public:
        MockCommunication mock;
        int mission_takes = 0;
        int avoidance_takes = 0;
        int publications = 0;
        bool fail_publish = false;
        bool has_injected = false;
        core::AvoidanceCommand injected;
        core::UavState published;
        std::string calls;

        bool start(core::UavId id) override { return mock.start(id); }
        void stop() override { mock.stop(); }
        bool publishState(const core::UavState& value) override
        {
            ++publications;
            calls += 'P';
            published = value;
            return !fail_publish && mock.publishState(value);
        }
        bool takeLatestMissionCommand(core::TimestampMs now, core::MissionCommand& value) override
        {
            ++mission_takes;
            calls += 'M';
            return mock.takeLatestMissionCommand(now, value);
        }
        bool takeLatestAvoidanceCommand(core::AvoidanceCommand& value) override
        {
            ++avoidance_takes;
            calls += 'A';
            if (has_injected)
            {
                has_injected = false;
                value = injected;
                return true;
            }
            return mock.takeLatestAvoidanceCommand(value);
        }
        std::vector<core::UavState> takeReceivedStates() override { return mock.takeReceivedStates(); }
        bool publishCollisionAlert(const core::CollisionAlert& value) override
        { return mock.publishCollisionAlert(value); }
        std::vector<core::CollisionAlert> takeReceivedCollisionAlerts() override
        { return mock.takeReceivedCollisionAlerts(); }
        bool publishMissionCommand(const core::MissionCommand& value) override
        { return mock.publishMissionCommand(value); }
        bool publishSystemStatus(const core::SystemStatus& value) override
        { return mock.publishSystemStatus(value); }
        std::vector<core::SystemStatus> takeReceivedSystemStatuses() override
        { return mock.takeReceivedSystemStatuses(); }
        bool publishAvoidanceCommand(const core::AvoidanceCommand& value) override
        { return mock.publishAvoidanceCommand(value); }

        void inject(const core::AvoidanceCommand& value)
        {
            injected = value;
            has_injected = true;
        }
    };

    struct Fixture
    {
        ObservedCommunication transport;
        MockCommunication commander;
        sim::SimulationUavNode node;
        std::uint64_t sequence = 0;

        explicit Fixture(const core::UavState& state = initial(), double max_speed = 10.0)
            : node(transport, state, config(max_speed))
        {
            require(transport.start(7) && commander.start(99), "start real Mock transport");
        }

        static sim::SimulationUavNodeConfig config(double speed)
        {
            sim::SimulationUavNodeConfig value;
            value.max_speed_mps = speed;
            return value;
        }

        void mission(core::MissionCommandType type, core::TimestampMs now,
            std::uint64_t mission_id = 1, core::UavId target = 7,
            core::TimestampMs lifetime = 10000)
        {
            core::MissionCommand value;
            value.target_uav_id = target;
            value.mission_id = mission_id;
            value.sequence_number = ++sequence;
            value.timestamp_ms = now;
            value.valid_until_ms = now + lifetime;
            value.command_type = type;
            require(commander.publishMissionCommand(value), "publish mission command");
        }

        void send(const core::AvoidanceCommand& value)
        { require(commander.publishAvoidanceCommand(value), "publish avoidance command"); }

        void start(core::TimestampMs now = 1000)
        {
            mission(core::MissionCommandType::START, now);
            send(command(now));
            const auto result = node.tick(now);
            advanced(result);
            require(result.command_accepted, "START must consume first command in same cycle");
        }
    };

    void idleDoesNotAdvanceOrConsume()
    {
        auto state = initial();
        state.velocity.east_mps = 4.0;
        Fixture f(state);
        f.send(command(1000));
        frozen(f.node.tick(1000));
        frozen(f.node.tick(1100));
        require(f.transport.calls == "MM" && f.node.state().timestamp_ms == 1000 &&
            near(f.node.state().position.east_m, 0.0), "Idle only polls mission");
        require(f.node.publishState(1200) && f.node.state().timestamp_ms == 1000 &&
            f.transport.published.timestamp_ms == 1200, "observation must not advance simulation");
    }

    void tenRunningTicksAdvanceOneSecond()
    {
        Fixture f;
        f.mission(core::MissionCommandType::START, 1000);
        for (int i = 0; i < 10; ++i)
        {
            const core::TimestampMs now = 1000 + i * 100;
            f.send(command(now));
            f.transport.calls.clear();
            const auto before = f.node.state();
            const auto result = f.node.tick(now);
            advanced(result);
            require(result.command_accepted && f.transport.calls == "MAP",
                "mission then one avoidance take then publication");
            require(f.node.state().timestamp_ms == before.timestamp_ms + 100,
                "each tick integrates exactly 100 ms");
        }
        require(f.node.state().timestamp_ms == 2000 && near(f.node.state().position.east_m, 2.0),
            "ten Running cycles integrate 1000 ms and 2 metres");
        require(f.transport.mission_takes == 10 && f.transport.avoidance_takes == 10 &&
            f.transport.publications == 10, "no duplicate consumer calls");
    }

    void pauseFreezesAndResumeAcceptsCurrentClock()
    {
        Fixture f;
        f.start();
        const auto before = f.node.state();
        f.mission(core::MissionCommandType::PAUSE, 1100);
        f.transport.calls.clear();
        frozen(f.node.tick(1100));
        frozen(f.node.tick(4000));
        require(f.node.missionState() == MissionExecutionState::Paused && f.transport.calls == "MM" &&
            f.node.state().timestamp_ms == before.timestamp_ms &&
            near(f.node.state().position.east_m, before.position.east_m), "PAUSE freezes position and integration time");

        // 仿真时间仍是 1100，而检测/任务时钟已到 5000：旧 Adapter 会误拒绝此命令。
        f.mission(core::MissionCommandType::RESUME, 5000);
        f.send(command(5000, 3.0));
        const auto resumed = f.node.tick(5000);
        advanced(resumed);
        require(resumed.command_accepted && !resumed.conservative_stop &&
            f.node.state().timestamp_ms == 1200 && near(f.node.state().position.east_m, 0.5),
            "RESUME accepts fresh evaluation timestamp without jumping simulation time");
        require(f.transport.published.timestamp_ms == 5000, "publish new observation in business clock");
    }

    void resumeWithoutFreshCommandHovers()
    {
        Fixture f;
        f.start();
        f.mission(core::MissionCommandType::PAUSE, 1100);
        frozen(f.node.tick(1100));
        f.mission(core::MissionCommandType::RESUME, 5000);
        const auto resumed = f.node.tick(5000);
        advanced(resumed);
        require(resumed.conservative_stop && near(f.node.state().position.east_m, 0.2) &&
            near(f.node.state().velocity.east_mps, 0.0), "long pause must not preserve expired velocity");
    }

    void returningHomeUsesAvoidancePath()
    {
        for (int from_paused = 0; from_paused < 2; ++from_paused)
        {
            Fixture f;
            f.start();
            if (from_paused)
            {
                f.mission(core::MissionCommandType::PAUSE, 1100);
                frozen(f.node.tick(1100));
            }
            const auto before = f.node.state();
            f.mission(core::MissionCommandType::RETURN_HOME, 1200);
            f.send(command(1200, -1.0));
            const auto result = f.node.tick(1200);
            advanced(result);
            require(result.mission_state == MissionExecutionState::ReturningHome && result.command_accepted &&
                f.node.state().timestamp_ms == before.timestamp_ms + 100 &&
                near(f.node.state().position.east_m, before.position.east_m - 0.1),
                "RETURN_HOME executes planner velocity, never teleports");
            advanced(f.node.tick(1300));
        }
    }

    void abortStopsFromEveryActiveState()
    {
        for (int state = 0; state < 3; ++state)
        {
            Fixture f;
            f.start();
            if (state == 1)
            {
                f.mission(core::MissionCommandType::PAUSE, 1100);
                frozen(f.node.tick(1100));
            }
            if (state == 2)
            {
                f.mission(core::MissionCommandType::RETURN_HOME, 1100);
                advanced(f.node.tick(1100));
            }
            const auto before = f.node.state();
            const int takes = f.transport.avoidance_takes;
            f.mission(core::MissionCommandType::ABORT, 1200);
            f.send(command(1200, 9.0));
            frozen(f.node.tick(1200));
            frozen(f.node.tick(1300));
            require(f.node.missionState() == MissionExecutionState::Aborted &&
                f.transport.avoidance_takes == takes &&
                f.node.state().timestamp_ms == before.timestamp_ms &&
                near(f.node.state().position.east_m, before.position.east_m),
                "ABORT before take must terminate all later integration");
        }
    }

    void newMissionDoesNotReuseOldVelocity()
    {
        Fixture f;
        f.start();
        f.mission(core::MissionCommandType::ABORT, 1100);
        frozen(f.node.tick(1100));
        // 现有 Application 允许 Aborted -> START，Node 不另建状态机禁止它。
        f.mission(core::MissionCommandType::START, 1200, 2);
        const auto restarted = f.node.tick(1200);
        advanced(restarted);
        require(f.node.missionId() == 2 && restarted.conservative_stop &&
            near(f.node.state().position.east_m, 0.2), "new mission must not inherit cached old velocity");
    }

    void invalidCommandsDoNotTakeEffect()
    {
        for (int bad = 0; bad < 5; ++bad)
        {
            Fixture f;
            f.mission(core::MissionCommandType::START, 1000);
            auto value = command(1000, 9.0);
            if (bad == 0) value.uav_id = 42;
            if (bad == 1) value.timestamp_ms = 1001;
            if (bad == 2) value.timestamp_ms = 699;
            if (bad == 3) value.desired_velocity.north_mps = std::numeric_limits<double>::infinity();
            if (bad == 4) value.desired_velocity.up_mps = std::numeric_limits<double>::quiet_NaN();
            f.transport.inject(value);
            const auto result = f.node.tick(1000);
            advanced(result);
            require(result.command_received && !result.command_accepted && result.conservative_stop &&
                near(f.node.state().position.east_m, 0.0), "invalid sample must never set velocity");
        }
    }

    void exactBoundaryAndLateArrivalDoNotRenewLifetime()
    {
        Fixture f;
        f.mission(core::MissionCommandType::START, 1000);
        f.send(command(700));
        const auto boundary = f.node.tick(1000);
        advanced(boundary);
        require(boundary.command_accepted && !boundary.conservative_stop, "age exactly 300 is accepted");
        const auto next = f.node.tick(1100);
        advanced(next);
        require(next.conservative_stop && near(f.node.state().position.east_m, 0.2),
            "receipt of age-300 command must not restart another 300 ms lifetime");
    }

    void cacheExpiresAt301AndFreshCommandRecovers()
    {
        Fixture f;
        f.start();
        for (core::TimestampMs now = 1100; now <= 1300; now += 100)
        {
            const auto result = f.node.tick(now);
            advanced(result);
            require(!result.conservative_stop, "cached age up to 300 remains valid");
        }
        // 非均匀时刻用于准确验证 301 ms；调度器仍负责正式运行时的 10 Hz。
        const auto expired = f.node.tick(1301);
        advanced(expired);
        require(expired.conservative_stop && near(f.node.state().position.east_m, 0.8) &&
            near(f.node.state().velocity.east_mps, 0.0), "301 ms must hover");
        require(f.node.tick(1500).conservative_stop, "local zero command must not renew external freshness");
        f.send(command(1600, 3.0));
        const auto recovery = f.node.tick(1600);
        advanced(recovery);
        require(recovery.command_accepted && !recovery.conservative_stop &&
            near(f.node.state().position.east_m, 1.1), "new external command recovers flight");
    }

    void rejectedTrafficDoesNotExtendCache()
    {
        Fixture f;
        f.start();
        for (core::TimestampMs now = 1100; now <= 1400; now += 100)
        {
            auto bad = command(now, 9.0);
            bad.uav_id = 42;
            f.transport.inject(bad);
            const auto result = f.node.tick(now);
            advanced(result);
            require(!result.command_accepted && result.conservative_stop == (now == 1400),
                "invalid samples do not replace or renew accepted command");
        }
        require(near(f.node.state().position.east_m, 0.8), "expired old speed cannot execute indefinitely");
    }

    void inactiveAndThreeDimensionalLimit()
    {
        Fixture f(initial(), 6.5);
        f.mission(core::MissionCommandType::START, 1000);
        auto value = command(1000, 3.0);
        value.active = false;
        value.desired_velocity.north_mps = 4.0;
        value.desired_velocity.up_mps = 12.0;
        f.send(value);
        const auto result = f.node.tick(1000);
        advanced(result);
        const auto state = f.node.state();
        require(result.command_accepted && near(state.velocity.east_mps, 1.5) &&
            near(state.velocity.north_mps, 2.0) && near(state.velocity.up_mps, 6.0) &&
            near(state.position.up_m, 50.6), "inactive velocity still executes with simulator 3D speed limit");
    }

    void noInitialCommandIsSafeHover()
    {
        auto state = initial();
        state.velocity.east_mps = 4.0;
        Fixture f(state);
        f.mission(core::MissionCommandType::START, 1000);
        const auto result = f.node.tick(1000);
        advanced(result);
        require(result.conservative_stop && f.node.state().timestamp_ms == 1100 &&
            near(f.node.state().position.east_m, 0.0), "Node owns no-command safety policy");
    }

    void clockJumpAndRepeatedTickNeverCatchUp()
    {
        Fixture f;
        f.start();
        f.send(command(9000));
        const auto result = f.node.tick(9000);
        advanced(result);
        require(f.node.state().timestamp_ms == 1200, "large business-clock jump still advances only once");
        const int takes = f.transport.avoidance_takes;
        const int missions = f.transport.mission_takes;
        require(f.node.tick(9000).status == SimulationUavNodeStepStatus::NonIncreasingTickTime &&
            f.node.tick(8999).status == SimulationUavNodeStepStatus::NonIncreasingTickTime &&
            f.transport.avoidance_takes == takes && f.transport.mission_takes == missions &&
            f.node.state().timestamp_ms == 1200, "duplicate/backward tick never reconsumes or integrates");
    }

    void missionValidationStaysInExistingLayers()
    {
        Fixture f;
        f.mission(core::MissionCommandType::START, 1000, 1, 42);
        frozen(f.node.tick(1000));
        f.mission(core::MissionCommandType::START, 1200);
        frozen(f.node.tick(1100));
        f.mission(core::MissionCommandType::START, 1100, 1, 7, 1);
        frozen(f.node.tick(1200));
        f.mission(core::MissionCommandType::START, 1300);
        advanced(f.node.tick(1300));
        f.mission(core::MissionCommandType::PAUSE, 1400, 2);
        const auto rejected = f.node.tick(1400);
        advanced(rejected);
        require(rejected.mission_status == app::MissionCommandStepStatus::Rejected &&
            f.node.missionState() == MissionExecutionState::Running, "Application retains mission-ID validation");
    }

    void communicationOwnsLatestAndDuplicateFiltering()
    {
        Fixture f;
        f.mission(core::MissionCommandType::START, 1000);
        f.send(command(900, 1.0));
        f.send(command(1000, 2.0));
        const auto first = f.node.tick(1000);
        advanced(first);
        require(f.transport.avoidance_takes == 1 && near(f.node.state().velocity.east_mps, 2.0),
            "Node consumes latest once, without draining transport");
        f.send(command(1000, 9.0));
        const auto duplicate = f.node.tick(1100);
        advanced(duplicate);
        require(!duplicate.command_received && near(f.node.state().velocity.east_mps, 2.0),
            "duplicate suppression is delegated to Mock");
    }

    void publishFailureDoesNotDuplicateIntegration()
    {
        Fixture f;
        f.transport.fail_publish = true;
        f.mission(core::MissionCommandType::START, 1000);
        f.send(command(1000));
        const auto result = f.node.tick(1000);
        require(result.status == SimulationUavNodeStepStatus::StatePublishFailed &&
            result.state_advanced && !result.state_published, "publication failure reports completed integration");
        f.transport.fail_publish = false;
        require(f.node.publishState(1001) && f.node.state().timestamp_ms == 1100 &&
            near(f.node.state().position.east_m, 0.2), "retry publication alone, without another integration");
        const auto next = f.node.tick(1100);
        advanced(next);
        require(next.conservative_stop, "publication failure invalidates continued old control");
    }

    void failedStepDoesNotPublishOrPartiallyMove()
    {
        Fixture f(initial(std::numeric_limits<core::TimestampMs>::max() - 50));
        f.mission(core::MissionCommandType::START, 1000);
        f.send(command(1000));
        const auto before = f.node.state();
        const auto result = f.node.tick(1000);
        require(result.status == SimulationUavNodeStepStatus::SimulationStepFailed &&
            !result.state_advanced && !result.state_published && f.transport.publications == 0 &&
            f.node.state().timestamp_ms == before.timestamp_ms && near(f.node.state().position.east_m, 0.0),
            "overflow must preserve atomic simulator state and skip publication");
    }

    void adapterLegacyAndExplicitClockShareValidation()
    {
        sim::KinematicSimulator simulator(initial(), {100, 10.0});
        sim::SimulationUavAdapter adapter(simulator);
        auto current = command(5000);
        require(!adapter.applyCommand(current), "legacy single-argument API still rejects future sim-time command");
        require(adapter.applyCommand(current, 5000) && simulator.state().timestamp_ms == 1000,
            "explicit clock accepts evaluation-time command without advancing or retimestamping state");
        require(adapter.hasFreshCommand(5300) && !adapter.hasFreshCommand(5301),
            "cache query uses original timestamp and exact shared 300/301 boundary");
        require(!adapter.hasFreshCommand(4999), "cache query rejects future timestamp without unsigned underflow");
        current.uav_id = 99;
        require(!adapter.applyCommand(current, 5000), "explicit-clock API retains target validation");
    }
}

int main()
{
    struct Test { const char* name; void (*run)(); };
    const Test tests[] = {
        {"Idle freezes and does not consume", idleDoesNotAdvanceOrConsume},
        {"10 Running ticks = 1000 ms", tenRunningTicksAdvanceOneSecond},
        {"PAUSE and long-pause RESUME", pauseFreezesAndResumeAcceptsCurrentClock},
        {"RESUME without fresh command", resumeWithoutFreshCommandHovers},
        {"ReturningHome control path", returningHomeUsesAvoidancePath},
        {"ABORT from all active states", abortStopsFromEveryActiveState},
        {"New mission clears old control", newMissionDoesNotReuseOldVelocity},
        {"Wrong target/future/expired/nonfinite commands", invalidCommandsDoNotTakeEffect},
        {"300 ms boundary and delayed arrival", exactBoundaryAndLateArrivalDoNotRenewLifetime},
        {"301 ms cache expiry and recovery", cacheExpiresAt301AndFreshCommandRecovers},
        {"Rejected traffic cannot renew cache", rejectedTrafficDoesNotExtendCache},
        {"Inactive command and 3D limit", inactiveAndThreeDimensionalLimit},
        {"No initial command hovers", noInitialCommandIsSafeHover},
        {"At most one advance and no duplicate tick", clockJumpAndRepeatedTickNeverCatchUp},
        {"Reuse mission validation", missionValidationStaysInExistingLayers},
        {"Reuse communication latest/duplicate policy", communicationOwnsLatestAndDuplicateFiltering},
        {"Publication retry does not integrate", publishFailureDoesNotDuplicateIntegration},
        {"Failed integration is atomic", failedStepDoesNotPublishOrPartiallyMove},
        {"Adapter clock overload compatibility", adapterLegacyAndExplicitClockShareValidation}
    };
    int failures = 0;
    for (const auto& test : tests)
    {
        try { test.run(); std::cout << "[PASS] " << test.name << '\n'; }
        catch (const std::exception& error)
        {
            ++failures;
            std::cerr << "[FAIL] " << test.name << ": " << error.what() << '\n';
        }
    }
    std::cout << "SimulationUavNode: " << (sizeof(tests) / sizeof(tests[0]) - failures)
        << '/' << sizeof(tests) / sizeof(tests[0]) << " passed\n";
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
