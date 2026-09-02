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
- A Windows read-only UDP ingress can validate Raspberry Pi state and republish it as ZRDDS `UAV_STATE`; it has no flight-control output.
- Automated CTest coverage includes unit, closed-loop, communication and multi-node simulation integration tests.

Real-UAV state bridge protocol and bring-up notes:
[`docs/real_uav/RealUavUdpStateBridge.md`](docs/real_uav/RealUavUdpStateBridge.md).
