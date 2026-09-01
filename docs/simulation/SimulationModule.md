# Simulation Module

## Module boundary and layers

The simulation module is transport-neutral and contains three layers:

1. `KinematicSimulator` is a pure, fixed-step kinematic model. It owns position,
   velocity and integration time, but knows nothing about missions, networking,
   collision detection or planners.
2. `SimulationUavAdapter` implements `IUavPlatform` and `ISimulationControl`.
   It validates and caches velocity commands; `step()` is the only operation
   that advances the simulator.
3. `SimulationUavNode` consumes commands and publishes state exclusively through
   `ICommunication`. It owns mission lifecycle handling, the 10 Hz node cycle
   and conservative hover behavior.

`ScenarioFactory` supplies deterministic initial geometry. `SimulationFleet` is
the composition entry for two or three nodes. No simulation class calls a DDS
DataReader/DataWriter, ZRDDS SDK API, detector implementation, or planner formula.

## Coordinates, units and timestamps

- Coordinates use a local right-handed ENU frame: east/north/up in metres.
- Velocity components are metres per second.
- All timestamps are unsigned business-clock milliseconds. They are not system
  wall time and do not depend on thread scheduling.
- A state or command keeps its producer timestamp through communication delay.
  Fault injection never retimestamps a sample.
- `currentObservation()` is the only public local state snapshot of a node. The
  simulator's internal state must not be accessed by orchestration code.

## Scheduling and command lifetime

`SimulationTiming` defines a 100 ms step and a maximum avoidance-command age of
`3 * 100 ms = 300 ms`. A composition root runs one cycle in this order:

1. call every fault decorator's `advanceTo(now_ms)`;
2. publish MissionCommand and AvoidanceCommand samples for that business time;
3. call `SimulationFleet::tickAll(now_ms)` once;
4. take peer UAV_STATE samples through each node's public `ICommunication`.

`now_ms` must be monotonically non-decreasing for `advanceTo`; a node's `tick`
time must be strictly increasing. A command aged exactly 300 ms is valid. At
301 ms it is stale. Late arrival does not update its timestamp or renew cached
control.

In `Idle`, `Paused` and `Aborted`, the node publishes a zero-velocity observation
without integrating. `Running` and `ReturningHome` integrate once per tick. If
there is no acceptable fresh avoidance command, the node applies a local zero
velocity command and conservatively hovers. `AvoidanceCommand.active` remains
metadata: both values execute `desired_velocity` when the command is accepted.

The current ZRDDS implementation independently configures its avoidance update
period as 100 ms and Lifespan as three periods (300 ms). This branch does not
change the member-A-owned ZRDDS source. Member A should adopt the shared timing
contract when cross-module ownership permits so future drift becomes a compile-
time error instead of a review check.

## Deterministic communication faults

`FaultInjectingCommunicationConfig` contains independent channels:

- `state_uplink` for UAV_STATE publication;
- `avoidance_downlink` for AVOIDANCE_COMMAND reception;
- `mission_downlink` for MISSION_COMMAND reception.

Each `CommunicationChannelFaultConfig` supports `fixed_delay_ms`,
`drop_every_nth`, and one half-open outage `[start_ms, end_ms)`. Zero delay,
zero drop interval and a disabled outage mean no fault. The Nth-drop counter is
one-based and resets on `start()`. Samples published/captured during an outage,
or whose delayed due time lies in the outage, are discarded and never replayed.
Fresh samples work again at `end_ms`.

Injected loss is a network effect, so a valid local write reports success while
remote delivery is suppressed. Other Topics are direct pass-through. The
decorator does not synthesize DDS deadline/liveliness events and does not alter
`ICommunication`, communication-health interfaces, or the wrapped backend.

## Mock multi-node demo

Configure and build without the SDK:

```powershell
cmake -S . -B ../out/simulation-vs2017 -G "Visual Studio 15 2017" -A x64 -T v140 -DENABLE_ZRDDS=OFF -DBUILD_TESTING=ON
cmake --build ../out/simulation-vs2017 --config Debug --target simulation_dds_demo
```

Run every supported scene:

```powershell
../out/simulation-vs2017/Debug/simulation_dds_demo.exe --scenario head_on --fault none --steps 30 --ids 11,42
../out/simulation-vs2017/Debug/simulation_dds_demo.exe --scenario crossing --fault delay --steps 30 --ids 11,42
../out/simulation-vs2017/Debug/simulation_dds_demo.exe --scenario overtaking --fault drop --steps 30 --ids 11,42
../out/simulation-vs2017/Debug/simulation_dds_demo.exe --scenario three_uav --fault none --steps 30 --ids 11,42,77
../out/simulation-vs2017/Debug/simulation_dds_demo.exe --scenario recovery --fault outage --steps 40 --ids 11,42
```

`--max-speed <m/s>` configures every demo node. IDs may be any distinct nonzero
32-bit values, with two IDs for all two-UAV scenes and three for `three_uav`.
Each output row shows the business time, public observation, command acceptance,
conservative-hover flag and peer UAV_STATE IDs received through `ICommunication`.

The recovery demo deliberately sends wrong-target avoidance commands from 500
through 800 ms. With `--fault outage`, the configured outage is 1200 through
1999 ms. Both periods demonstrate expiry/hover followed by fresh-command motion.

## Automated tests

```powershell
cmake --build ../out/simulation-vs2017 --config Debug --target kinematic_simulator_tests simulation_uav_adapter_tests scenario_factory_tests scenario_recovery_closed_loop_tests simulation_uav_node_tests test_avoidance_simulation_integration fault_injecting_communication_tests simulation_multi_node_integration_tests multi_uav_dds
Push-Location ../out/simulation-vs2017
ctest -C Debug --output-on-failure
Pop-Location
```

The VS2017-bundled CTest 3.12 does not support `ctest --test-dir`; run CTest
from the generated build directory as shown above.

The new tests are deterministic, single-process and require no manual viewing.
They cover independent state/command delay, Nth drop, outage recovery, default
pass-through, two/three-node state exchange, routing, 300/301 ms freshness,
stale delayed commands, hover/recovery and repeatable trajectories.

## ZRDDS and real-platform integration

ZRDDS and PX4 are not exercised by the Mock demo and have not been validated by
this module in an SDK/hardware environment. For a later ZRDDS session:

1. install the team-approved ZRDDS SDK and set `ZRDDS_HOME`;
2. deploy the local licence using the repository's existing ZRDDS procedure;
3. configure with `ENABLE_ZRDDS=ON` and build the existing ZRDDS integration
   targets;
4. replace the Mock communication factory with a factory returning an existing
   `ICommunication` implementation; do not call SDK APIs from simulation code;
5. verify Topic names, QoS and 300 ms avoidance Lifespan on actual participants.

For PX4 or another real adapter, keep `IUavPlatform`, `ICommunication`, command
target/timestamp meaning, ENU units, mission lifecycle and observation semantics
unchanged. Replace the platform/composition implementation rather than adding
hardware access to `KinematicSimulator`, `SimulationUavNode`, planners or UI.
