# Multi-UAV DDS Collision Avoidance System

基于 C++、ZRDDS、CPA/TCPA/DCPA 和 ORCA 的多无人机分布式冲突检测与避障系统。

## Development Environment

- Visual Studio 2017
- C++14
- CMake
- ZRDDS Native C++ API

## Current Status

- Transport-neutral detection, avoidance, mission orchestration and monitoring layers are implemented.
- Mock and optional ZRDDS communication backends share the public `ICommunication` contract.
- Deterministic kinematic simulation supports standard two/three-UAV scenarios, conservative command expiry, reproducible communication faults and a Mock Pub/Sub demo.
- A Windows read-only UDP ingress validates Raspberry Pi state identity,
  freshness and operator-supplied physical envelopes before republishing it as
  ZRDDS `UAV_STATE` on the explicitly selected real-UAV DDS domain.
- A transport-neutral real-UAV command egress core validates velocity, identity
  and freshness and serializes a versioned UDP record. The Windows unicast
  sender and Raspberry Pi receiver/ROS adapter are implemented behind their
  existing endpoint, output-enable and nonzero-output safety gates.
- A matching transport-neutral Raspberry Pi receiver core independently validates command records and resolves missing or expired input to a conservative zero velocity.
- A transport-neutral real-UAV command forwarder composes DDS command consumption with egress validation and retry-safe datagram delivery.
- A Windows ZRDDS dry-run observer exercises the real command path and prints would-be UDP records without opening a socket.
- A Windows fixed-endpoint UDP sender consumes validated ZRDDS commands and sends only to one configured Raspberry Pi unicast address; it contains no ROS 2 or flight-control output.
- All real-UAV Windows ZRDDS processes expose the same `--domain-id` option and
  default to Domain 80, including the YOLO detection bridge.
- The final ROS 2 mission adapter requires an explicit physical envelope for
  `/odom_global_*` position, altitude and velocity before it can capture or
  reuse a position/yaw reference.
- A Raspberry Pi/POSIX dry-run receiver validates real UDP source addresses, command records and watchdog expiry without producing flight-control output.
- A reviewed real-UAV safety profile maps the initial-flight 1.0 m combined planning floor and 1.5 m / 1.0 m CPA warning envelope into every supported real-aircraft detector and planner without changing experiment defaults.
- The checked-in FanciSwarm three-aircraft deployment now composes DDS mission
  start/abort, a bounded relative goal for UAV1, measured-leader formation for
  UAV2/UAV3, Delay-aware ORCA, fixed-unicast UDP egress and the gated Raspberry
  Pi ROS 2 mission adapter. Dry-run, propeller-off zero-output and flight modes
  have separate explicit gates. A verifier requires measured UWB motion and
  logs from every transport stage before a hardware session is eligible to be
  reported as a flight; no fabricated flight record is committed.
- Automated CTest coverage includes unit, closed-loop, communication and multi-node simulation integration tests.
- A loopback-only, read-only visualization gateway exposes one frozen JSON
  schema over HTTP/WebSocket and supports live ZRDDS observation plus managed
  DDS algorithm/patrol sessions. It does not fabricate a local aircraft source
  or accept CSV files as trajectory input.
- A read-only React/TypeScript dashboard renders the gateway stream as a 3D ENU
  airspace view with fleet health, conflict alerts, metrics and local history.
- A bounded C++14 trajectory world model consumes recent `UAV_STATE` history,
  estimates velocity and acceleration trends, and projects a 7 s time-indexed
  path with fit evidence. The existing read-only DDS feed carries this optional
  result to the dashboard; validated DDS/telemetry JSON recordings retain the
  browser constant-velocity fallback when the backend model is absent. That feed remains observation-only and
  never publishes an avoidance command.
- An opt-in prediction-assistance layer now reuses that bounded history model
  to detect future convergence and compare early horizontal preferences. Every
  selected command is re-solved by the existing ORCA safety constraints;
  insufficient or unusable history returns the baseline command unchanged.
  The deterministic DDS experiment exposes a traditional ORCA versus
  prediction-assisted ORCA comparison. Real-UAV composition wraps the existing
  Delay-aware ORCA only when explicitly enabled and remains off by default;
  this software result is not a flight-safety certification.
- A versioned `ENVIRONMENT_MAP` DDS contract publishes the photographed R2
  sand-table model. Three independently launched software patrol nodes wait for
  a complete map, use distinct starts and destinations, and divide the entire
  photographed table into north/centre/south camera-coverage strips. Ground
  scenery is inspected from above rather than treated as a flight obstacle.
  DDS peer CPA assigns deterministic right-of-way while all three remain at the
  reviewed patrol altitude, keeping horizontal coordination visible.
  A loopback-only managed patrol gateway assigns all three identities, captures
  per-process logs, and lets the operator start or restart the full patrol from
  the dashboard without exposing domain or executable selection over HTTP. A
  restart also replaces the native DDS feed and does not report `RUNNING` until
  the new map and fresh states from UAV 7201/7202/7203 have been observed.
- A transport-neutral `VisionNode` accepts an injected detector backend and
  publishes validated, expiring image-plane results on `OBJECT_DETECTION`.
  Complete frames are reassembled atomically per source; the supplied
  executable uses an explicit deterministic synthetic backend so this PR does
  not add a hidden camera, model, OpenCV or ONNX Runtime dependency.
- A transport-neutral perception-fusion layer now projects complete, fresh
  `OBJECT_DETECTION` frames from a calibrated nadir camera onto the ENU ground
  plane. A stable class contract separates flight obstacles from oil tanks,
  trees, buildings and fire. The managed three-UAV patrol recognizes all three
  landmark types, selects one reproducible random fire candidate per run, then
  broadcasts `MISSION_COMMAND/ABORT` and holds the fleet online at zero speed.
  A separate Ultralytics camera sender, semantic class mapper, validated Windows
  UDP-to-ZRDDS bridge and real-node fire stop implement the same deployment
  path; model weights and real-flight validation are intentionally external.

Visualization data gateway and browser-facing contract:
[`docs/visualization/VisualizationGateway.md`](docs/visualization/VisualizationGateway.md).

3D visualization dashboard setup and operator guide:
[`docs/visualization/VisualizationDashboard.md`](docs/visualization/VisualizationDashboard.md).

Surveyed sand-table map contract and publisher:
[`docs/environment/EnvironmentMap.md`](docs/environment/EnvironmentMap.md).

Road topology, software patrol and browser acceptance:
[`docs/environment/SandTableRoadPatrol.md`](docs/environment/SandTableRoadPatrol.md).

VisionNode extension boundary and `OBJECT_DETECTION` contract:
[`docs/vision/ObjectDetection.md`](docs/vision/ObjectDetection.md).

Detection-to-ENU projection, avoidance composition and acceptance:
[`docs/vision/PerceptionObstacleFusion.md`](docs/vision/PerceptionObstacleFusion.md).

C++ motion-history world model, snapshot contract and acceptance:
[`docs/prediction/TrajectoryWorldModel.md`](docs/prediction/TrajectoryWorldModel.md).

Prediction-assisted ORCA composition, evidence and real-UAV safety boundary:
[`docs/prediction/PredictionAssistedAvoidance.md`](docs/prediction/PredictionAssistedAvoidance.md).

Real-UAV state bridge protocol and bring-up notes:
[`docs/real_uav/RealUavUdpStateBridge.md`](docs/real_uav/RealUavUdpStateBridge.md).

Raspberry Pi ROS 2 state uplink:
[`docs/real_uav/Ros2UdpStateUplink.md`](docs/real_uav/Ros2UdpStateUplink.md).

Safety-gated command egress protocol core:
[`docs/real_uav/RealUavUdpCommandEgress.md`](docs/real_uav/RealUavUdpCommandEgress.md).

Windows ZRDDS-to-UDP unicast sender procedure:
[`docs/real_uav/RealUavZrddsUdpCommandSender.md`](docs/real_uav/RealUavZrddsUdpCommandSender.md).

Raspberry Pi command receiver validation and watchdog core:
[`docs/real_uav/RealUavUdpCommandReceiverCore.md`](docs/real_uav/RealUavUdpCommandReceiverCore.md).

Real-UAV DDS command forwarding composition:
[`docs/real_uav/RealUavCommandForwarder.md`](docs/real_uav/RealUavCommandForwarder.md).

Windows ZRDDS command dry-run procedure:
[`docs/real_uav/RealUavCommandDryRun.md`](docs/real_uav/RealUavCommandDryRun.md).

Raspberry Pi UDP command receiver dry-run procedure:
[`docs/real_uav/RealUavUdpCommandReceiverDryRun.md`](docs/real_uav/RealUavUdpCommandReceiverDryRun.md).

PR10 fail-closed UDP-to-ROS 2 vendor mission adapter and safety boundary:
[`docs/real_uav/VendorMissionAdapter.md`](docs/real_uav/VendorMissionAdapter.md).

Initial-flight safety-envelope contract:
[`docs/real_uav/RealUavSafetyEnvelope.md`](docs/real_uav/RealUavSafetyEnvelope.md).

Windows PR8 real-UAV CPA and Delay-aware ORCA node:
[`docs/real_uav/RealUavAvoidanceNode.md`](docs/real_uav/RealUavAvoidanceNode.md).

FanciSwarm three-UAV deployment, task lifecycle and evidence procedure:
[`docs/real_uav/FanciSwarmThreeUavDeployment.md`](docs/real_uav/FanciSwarmThreeUavDeployment.md).
