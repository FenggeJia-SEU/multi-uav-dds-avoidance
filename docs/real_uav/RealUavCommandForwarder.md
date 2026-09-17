# Real UAV Command Forwarding Composition

## Scope

`RealUavCommandForwarder` composes the existing command-consumption contract
with the safety-gated UDP egress core:

```text
ICommunication::takeLatestAvoidanceCommand()
    -> RealUavCommandForwarder
    -> RealUavUdpCommandEgress
    -> IRealUavUdpCommandDatagramSink
```

The source may be `MockCommunication` in tests or `ZrddsCommunication` in the
Windows executable. The sink remains injected. This reusable core supplies no
UDP socket and therefore creates no network or flight-control output. The source
and sink are non-owning dependencies and must outlive the forwarder; `step()`
and `reset()` are called from one composition-loop thread.

## One-step contract

Each `step(now_ms)` performs at most one egress attempt:

- no source command and no pending retry returns `NoCommand`;
- a validated and successfully emitted record returns `Forwarded`;
- a validation/freshness failure returns `Rejected` and is not retried;
- a sink failure returns `RetryPending` and retains the exact command;
- without a newer source command, the next step retries the retained command;
- a newer source timestamp replaces a pending retry;
- an equal or older source timestamp cannot roll a pending retry backward;
- a retry that becomes stale is rejected and cleared;
- `reset()` clears retry state and the egress ordering baseline without
  synthesizing a command.

The result distinguishes whether a source command was taken and whether an
egress status is present. `egress_status` is meaningful only when
`has_egress_status` is true.

## Safety boundary

The forwarder does not create DDS entities directly; it consumes only the
project's `ICommunication` abstraction. It does not open a socket, publish a
ROS 2 message, write a serial port, arm an aircraft, change flight mode or send
flight-control output.

The Windows `real_uav_zrdds_udp_command_sender` injects the fixed-unicast sink.
It may be used only after the Raspberry Pi socket receiver, source-address
validation and vendor ROS 2 control interface have been verified with
propellers removed.

Before that adapter is enabled, the production ZRDDS path can be observed with
the console-only
[`real_uav_zrdds_command_dry_run`](RealUavCommandDryRun.md) executable.
