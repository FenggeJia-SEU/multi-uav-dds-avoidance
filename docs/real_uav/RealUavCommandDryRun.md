# Real UAV ZRDDS Command Dry Run

## Purpose and safety boundary

`real_uav_zrdds_command_dry_run` exercises the production ZRDDS command Reader,
`RealUavCommandForwarder` and `RealUavUdpCommandEgress` without creating a UDP
socket. Every accepted V1 record is printed as `would_send_udp` on the Windows
console instead of being transmitted.

The executable has no destination-address or destination-port option. It does
not publish ROS 2, write serial data, arm an aircraft, change flight mode or
send flight-control output.

## Build

```powershell
cmake --build .\out\build\x64-Debug-v140-ZRDDS `
  --config Debug `
  --target real_uav_zrdds_command_dry_run
```

## Run

The target UAV ID and aircraft-specific horizontal and vertical speed limits
are required. Example for a 30-second observation of UAV 3:

```powershell
.\out\build\x64-Debug-v140-ZRDDS\Debug\real_uav_zrdds_command_dry_run.exe `
  --uav-id 3 `
  --domain-id 80 `
  --max-horizontal-speed-mps 2.0 `
  --max-vertical-speed-mps 0.5 `
  --duration-ms 30000
```

The observer defaults to the shared real-UAV Domain 80. If the session uses a
different domain, pass that same value to every real-UAV ZRDDS process.

Do not copy example limits to an aircraft without checking its vendor manual
and the team's test envelope. Omitting `--duration-ms` or setting it to zero
runs until Ctrl+C.

The CLI may tighten but cannot weaken the shared timing contract:

- command validity adapts between `--min-age-ms` and `--max-age-ms`, starts at
  `--initial-age-ms`, and the maximum remains limited to 300 ms;
- `--max-future-ms` is limited to `0..100`;
- `--poll-ms` is limited to `1..100`.

Expected startup text includes:

```text
DRY RUN ONLY for UAV 3. No UDP socket or flight-control output is active.
```

An accepted command is printed as:

```text
[DRY-RUN] would_send_udp=AVOIDANCE_COMMAND_V1,...
```

Rejected commands include the original timestamp and egress rejection reason.
The final summary reports forwarded, rejected, retry-pending and console-record
counts.

## Observation checklist

With propellers removed and no command receiver running on the Raspberry Pi:

1. synchronize the Windows and Raspberry Pi clocks;
2. start the dry-run process for exactly one UAV ID;
3. publish controlled `AVOIDANCE_COMMAND` samples through the existing DDS
   pipeline;
4. verify approximately 10 Hz timestamps, target ID, ENU units and speed limits;
5. verify old, future, non-finite and over-limit commands are rejected;
6. stop with Ctrl+C and retain the console log as bring-up evidence.

The later real UDP sink remains blocked until the Raspberry Pi socket receiver,
source-address validation and vendor ROS 2 control interface are confirmed on
hardware.
