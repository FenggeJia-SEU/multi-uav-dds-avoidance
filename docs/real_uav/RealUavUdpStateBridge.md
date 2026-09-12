# Real UAV UDP to ZRDDS State Bridge

## Scope and safety boundary

`real_uav_udp_zrdds_bridge` is the first, read-only hardware integration stage.
It receives one UAV's state from a Raspberry Pi over UDP and publishes the
validated state as the existing ZRDDS `UAV_STATE` Topic.

This executable has no avoidance-command receiver, ROS 2 publisher, serial
writer, arming operation or flight-control output. Running it cannot command the
aircraft. Command downlink belongs to a later safety-gated change.

## UDP protocol V1

One UDP datagram contains one ASCII record:

```text
UAV_STATE_V1,uav_id,timestamp_ms,east_m,north_m,up_m,east_mps,north_mps,up_mps
```

Example:

```text
UAV_STATE_V1,3,1788336000123,1.25,-2.50,0.80,0.10,0.00,-0.02
```

Requirements:

- `uav_id` is a nonzero 32-bit integer and must equal the bridge's `--uav-id`.
- The UDP source IPv4 address must equal the required `--source-address`. A
  datagram from another host is discarded before parsing.
- `timestamp_ms` is Unix epoch time in milliseconds from the Raspberry Pi. The
  Pi and Windows clocks must be synchronized before testing.
- Position is local ENU in metres; velocity is ENU in metres per second.
- Every numeric field must be finite. NaN and infinity are rejected.
- The maximum datagram size is 512 bytes.
- Accepted timestamps must increase strictly. Duplicate and reordered samples
  are rejected.
- By default, samples older than 1000 ms or more than 1000 ms in the future are
  rejected. The exact boundary is accepted.
- The operator must provide a local ENU position/altitude envelope and
  horizontal/vertical speed limits. Finite values outside those limits are
  rejected before publication to DDS; the exact boundaries are accepted.

The bridge never retimestamps a sample. DDS consumers therefore see the real
source time and can apply the existing freshness policy correctly.

## Build and run on Windows

The target is available only with the repository's Windows ZRDDS build:

```powershell
cmake --build .\out\build\x64-Debug-v140-ZRDDS --config Debug --target real_uav_udp_zrdds_bridge
```

Example for UAV 3:

```powershell
.\out\build\x64-Debug-v140-ZRDDS\Debug\real_uav_udp_zrdds_bridge.exe `
  --uav-id 3 `
  --domain-id 80 `
  --listen-address 0.0.0.0 `
  --listen-port 15003 `
  --source-address 192.168.1.144 `
  --max-horizontal-position-m 20 `
  --min-up-m -0.2 `
  --max-up-m 3.0 `
  --max-horizontal-speed-mps 2.0 `
  --max-vertical-speed-mps 1.0
```

Every Windows process in the same real-aircraft chain must use the same
`--domain-id`; the shared default is 80. Do not place a simulation publisher on
that domain during a hardware session.

The numeric limits above are a startup example, not approved site values.
Before a propeller-on run, measure the permitted ENU radius and altitude range
from the active UWB origin, confirm the aircraft speed limits, and record the
reviewed values in the test evidence. Do not widen a limit merely to suppress a
rejection.

For three UAVs, start three processes with unique UAV IDs and UDP ports, for
example 15001, 15002 and 15003. Configure each Raspberry Pi to send only its own
state to the corresponding Windows host/port, and configure each process with
that Raspberry Pi's explicit source IPv4 address.

The executable prints an explicit `No flight-control command path is active.`
message on startup. Stop it with Ctrl+C.

## Bring-up order

1. Remove propellers and verify the vendor flight stack independently.
2. Synchronize the Raspberry Pi and Windows clocks.
3. Start one bridge and a DDS monitoring participant.
4. Start the Raspberry Pi UDP sender only after its real ROS 2 state Topic and
   ENU conversion have been confirmed on the aircraft.
5. Verify UAV ID, source timestamp, units, sign conventions and approximately
   10 Hz publication before adding another UAV.

The matching ROS 2-to-UDP sender and its verified FanciSwarm/UWB axis mapping
are documented in [`Ros2UdpStateUplink.md`](Ros2UdpStateUplink.md).
