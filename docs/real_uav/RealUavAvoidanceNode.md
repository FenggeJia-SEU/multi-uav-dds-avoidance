# Windows 实机避障节点

## Scope and safety boundary

`real_uav_avoidance_node` implements the Windows-side detection and planning chain:

```text
local and peer UAV_STATE
-> timestamp alignment and CPA conflict detection
-> Delay-aware ORCA
-> DDS AVOIDANCE_COMMAND
```

The executable publishes DDS `AVOIDANCE_COMMAND` only. It contains no UDP
socket, ROS 2 publisher, flight-controller API, arming logic or mode switch.
UDP egress and Raspberry Pi flight-control adaptation are separate gated
processes; see `RealUavZrddsUdpCommandSender.md` and `VendorMissionAdapter.md`.

The later trajectory-prediction extension is deliberately opt-in. The default
`--trajectory-prediction off` preserves the baseline path exactly. With
`--trajectory-prediction on`, a bounded recent-motion model may propose an
earlier horizontal preference, but the existing Delay-aware ORCA still solves
the final command and all stale-state, communication-health, perception and
fire-abort gates remain in force. See
[`../prediction/PredictionAssistedAvoidance.md`](../prediction/PredictionAssistedAvoidance.md).

Legacy composition still uses the target UAV's latest ENU velocity as the
preferred velocity. The final deployment opts into `--require-mission-start`
and explicitly selects one reviewed task source: UAV1 captures its fresh
mission-start position and tracks a bounded relative ENU goal; UAV2/UAV3 use
fresh measured-leader state plus a renewed `FORMATION_COMMAND` slot. That task
velocity replaces the legacy pass-through preference but still passes through
perception constraints and Delay-aware ORCA before DDS output. Missing mission,
expired formation lease or unavailable leader produces an explicit zero command.

## Applied real-UAV parameters

The real-UAV composition has explicit defaults and safety floors:

| Parameter | Default | Enforced boundary |
| --- | ---: | ---: |
| Horizontal CPA warning distance | 1.5 m | cannot be below 1.5 m |
| Vertical CPA warning distance | 1.0 m | cannot be below 1.0 m |
| Minimum combined planning distance | 1.0 m | cannot be below 1.0 m |
| Maximum effective planning distance | 12.0 m | cannot be below the minimum |
| UAV state maximum age | 300 ms | must be positive |
| CPA lookahead | 30 s | must be finite and positive |
| Planner speed limit | 8 m/s | must be finite and positive |

The warning distance must cover the configured minimum planning distance.
State age increases the Delay-aware ORCA radius continuously. A DDS
`UAV_STATE` Deadline miss is treated as a bounded global loss signal, and a DDS
Liveliness loss applies the configured stale margin while usable states remain
inside the 300 ms cache boundary. These signals can only increase the effective
distance; the result is clamped to the configured `[minimum, maximum]` range.
If an already observed peer state becomes stale or has a future timestamp while
the target UAV state remains usable, the node publishes an explicit inactive
zero-velocity command. It never refreshes the downstream watchdog with a
pass-through flight velocity while planning without that peer.

Distance values come from the reviewed `RealUavSafetyProfile`; see
[`RealUavSafetyEnvelope.md`](RealUavSafetyEnvelope.md). The node applies
that profile through the shared configuration factories, then adds its runtime
timing and speed limits. Existing experiment defaults are not changed.

At startup the executable prints every effective safety value, the ENU unit
contract, task mode, mission gate, goal/leader, prediction-assistance state and
the DDS-only output boundary. During execution it periodically records measured
ENU state, target/error, task transitions and output commands. Save
this output with the test evidence. Prediction is disabled unless the operator
explicitly selects `--trajectory-prediction on`; do not enable it on a real
aircraft solely because the software tests pass.

## VS2017 / v140 / ZRDDS build

Run from a VS2017 x64 Native Tools command prompt:

```powershell
$env:ZRDDS_HOME = '<ZRDDS_INSTALL_ROOT>'
cmake -S . -B .\out\build\windows-real `
  -G "Visual Studio 15 2017" -A x64 -T v140 `
  -DENABLE_ZRDDS=ON -DBUILD_TESTING=ON
cmake --build .\out\build\windows-real --config Debug --target real_uav_avoidance_node
cmake --build .\out\build\windows-real --config Debug --target real_uav_avoidance_node_tests
cmake --build .\out\build\windows-real --config Debug `
  --target real_uav_avoidance_node_zrdds_integration_tests
```

Replace the placeholder with the team-approved ZRDDS 2.5.0 installation root.
The deliberately short build path avoids the legacy v140 260-character path
limit when the repository itself is stored under a long directory name.

## Run for UAV 3

Start the state publishers before this node so the first planning cycle has both
local and peer `UAV_STATE` samples:

```powershell
& .\out\build\windows-real\Debug\real_uav_avoidance_node.exe `
  --uav-id 3 `
  --controller-id 9000 `
  --domain-id 80
```

`--domain-id` accepts `0..230` and defaults to the shared real-UAV Domain 80.
The state bridges, avoidance nodes, YOLO bridges, command observers, command
senders and visualization feed used in one session must select the same domain.

Press Ctrl+C to stop. For a bounded dry observation, add `--duration-ms 30000`.
Safety values may be widened on the command line, but attempts to set the
horizontal warning below 1.5 m, vertical warning below 1.0 m, or the planning
distance below 1.0 m fail before ZRDDS starts.

## Tests

The Mock test covers the exact 1.5 m CPA boundary, the 1.0 m floor, unsafe
configuration rejection, self-state expiration, stale-peer conservative stop,
Deadline/Liveliness expansion, default-off compatibility, opt-in prediction
history and `AVOIDANCE_COMMAND` publication.

`real_uav_task_guidance_tests` covers mission hold, relative-goal capture,
arrival, return-to-start, measured-leader formation, leader loss and invalid
configuration. `real_uav_task_closed_loop_tests` proves that DDS mission and
formation input reaches the final avoidance command and that PAUSE returns the
chain to a conservative zero command. Hardware evidence is separately checked
by `tools/real_uav_deployment.py`; Mock results are not reported as flight.

The ZRDDS integration test uses production readers and writers for the complete
state-to-command path:

```powershell
Push-Location .\out\build\windows-real
ctest -C Debug -R "real_uav_avoidance_node" --output-on-failure
Pop-Location
```

Run the full suite before merging or releasing:

```powershell
Push-Location .\out\build\windows-real
ctest -C Debug --output-on-failure
Pop-Location
```

No `out/`, `build/`, `Testing/`, logs, Visual Studio temporary files, licence
files or local absolute paths belong in the commit.
