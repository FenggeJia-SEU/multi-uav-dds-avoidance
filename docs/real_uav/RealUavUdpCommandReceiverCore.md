# Real UAV UDP Command Receiver Core

## Scope and safety boundary

`RealUavUdpCommandIngress` is the transport-neutral validation and watchdog
core intended for the future Raspberry Pi command receiver. It independently
parses the `AVOIDANCE_COMMAND_V1` record emitted by
`RealUavUdpCommandEgress`.

This stage does **not** open a UDP socket, publish a ROS 2 message, write a
serial port, arm an aircraft, change flight mode or send flight-control output.
It is safe to unit-test without aircraft hardware.

The next safety-gated socket layer is available as a console-only
[`Raspberry Pi UDP command receiver dry run`](RealUavUdpCommandReceiverDryRun.md).
It verifies a configured Windows source IPv4 address but still produces no
ROS 2 or flight-control output.

## Independent receiver validation

The receiver core rejects:

- empty, oversized and embedded-null datagrams;
- unsupported protocol versions or incorrect field counts;
- invalid or unexpected UAV IDs;
- zero, expired, future, duplicate or reordered timestamps;
- zero-length, backward or overlong validity windows;
- active flags other than canonical `0` or `1`;
- NaN, infinity and malformed numeric fields;
- horizontal or vertical velocity above explicit aircraft limits.

Parsing uses the C locale, matching the sender's deterministic numeric format.
The default maximum validity window is 300 ms. Both the Windows controller and
Raspberry Pi must use synchronized Unix epoch clocks.

## Fail-closed watchdog contract

`resolveVelocity(now_ms, output_velocity)` returns the last accepted velocity
only while its advertised validity window remains fresh. At one millisecond
past `valid_until_ms`, before the first accepted command, after reset, or after
a backward local-clock jump beyond the configured skew, it returns
`ConservativeStop` and writes exactly `(0,0,0)` to `output_velocity`.

An invalid newer datagram never replaces the last safe command. The timestamp
deduplication baseline remains in force after expiry so a delayed old packet
cannot reactivate motion.

## Requirements for the later Raspberry Pi adapter

The socket layer must additionally verify the configured Windows source IPv4
address before calling this core. The ROS 2 adapter must call
`resolveVelocity()` continuously at the vendor-required refresh rate and issue
the documented conservative hover/zero-velocity action on
`ConservativeStop`.

Do not implement that adapter until the real vendor Topic or service, message
type, ENU/body-frame conversion, refresh rate, flight-mode prerequisites and
watchdog behaviour have been confirmed on the aircraft with propellers
removed. The V1 protocol is unauthenticated and unencrypted, so it must remain
on an isolated trusted test network.
