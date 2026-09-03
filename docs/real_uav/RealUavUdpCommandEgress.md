# Real UAV ZRDDS Command to UDP Protocol Core

## Scope and safety boundary

`RealUavUdpCommandEgress` is the second hardware-integration stage. It validates
an existing `AvoidanceCommand` and passes one versioned ASCII datagram to an
injected transport-neutral sink.

This change does **not** create a UDP socket, subscribe to ZRDDS, publish a ROS 2
message, write a serial port, arm an aircraft or send any flight-control output.
The existing `real_uav_udp_zrdds_bridge` remains strictly read-only. A later PR
must provide the safety-gated socket executable after the Raspberry Pi receiver
and vendor ROS 2 control interface have been confirmed with propellers removed.

## UDP protocol V1

One datagram contains one ASCII record:

```text
AVOIDANCE_COMMAND_V1,uav_id,timestamp_ms,valid_until_ms,active,east_mps,north_mps,up_mps
```

Example:

```text
AVOIDANCE_COMMAND_V1,3,1788336000123,1788336000423,1,1.250000,-0.500000,0.000000
```

Contract:

- `uav_id` must equal the configured nonzero target UAV ID.
- `timestamp_ms` is Unix epoch time in milliseconds and remains the original
  avoidance evaluation time; it is never retimestamped by the egress layer.
  The Windows controller and Raspberry Pi clocks must be synchronized before
  integration testing.
- `valid_until_ms = timestamp_ms + max_command_age_ms`. The default command age
  is 300 ms, matching the existing simulation control contract.
- `active` is semantic metadata. The velocity vector is authoritative even when
  `active=0`; an explicit safe stop therefore uses velocity `(0,0,0)`.
- Velocity is local ENU in metres per second.
- Horizontal speed is the Euclidean norm of east/north components. Horizontal
  and vertical limits must be configured explicitly and are inclusive.
- NaN, infinity, wrong targets, stale/future commands, duplicate/reordered
  timestamps and validity overflow are rejected before the sink is called.
- Timestamps become committed only after the sink reports a successful send, so
  a transient send failure can retry the same command.
- Numeric formatting always uses the C locale and six decimal places.

## Raspberry Pi receiver requirements for the later socket PR

The transport-neutral parser and fail-closed watchdog for these requirements
are implemented by `RealUavUdpCommandIngress`; see
[`RealUavUdpCommandReceiverCore.md`](RealUavUdpCommandReceiverCore.md).

The transport-neutral DDS consumption and send-retry composition is
implemented by `RealUavCommandForwarder`; see
[`RealUavCommandForwarder.md`](RealUavCommandForwarder.md).

The real POSIX socket and source-address gate can be exercised without control
output using the
[`Raspberry Pi UDP command receiver dry run`](RealUavUdpCommandReceiverDryRun.md).

The receiver must independently verify the configured Windows source address,
target UAV ID, protocol version, strictly increasing timestamp, validity window,
finite ENU velocity and aircraft-specific limits. Missing or expired datagrams
must result in a conservative zero-velocity/hover action. It must not arm or
change flight mode automatically. This V1 record provides no authentication or
encryption and must remain on an isolated, trusted test network.

Before enabling any control output, confirm the real vendor ROS 2 Topic/service,
message type, ENU/body-frame conversion, command refresh requirement and
watchdog behaviour on the aircraft with propellers removed.
