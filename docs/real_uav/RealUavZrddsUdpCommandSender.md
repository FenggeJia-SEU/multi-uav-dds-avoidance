# Windows ZRDDS to UDP Unicast Command Sender

## Scope and safety boundary

`real_uav_zrdds_udp_command_sender` is the Windows command transport:

```text
ZRDDS AVOIDANCE_COMMAND
-> RealUavCommandForwarder
-> RealUavUdpCommandEgress
-> fixed connected UDP unicast socket
```

The sender is one process for one UAV. It binds one configured Windows IPv4
source address and connects its UDP socket to one configured Raspberry Pi IPv4
address and port. Every datagram is sent through that connected socket; callers
cannot provide a destination per command.

This program opens a real UDP socket. It does not publish ROS 2 data, arm an
aircraft, change a flight mode, or call a flight-control interface. Keep every
ROS 2 command-output adapter stopped during sender-only validation.

The existing `real_uav_zrdds_command_dry_run` remains the socket-free command
observer. Use it first to inspect the command that will be sent.

## Network and command gates

- `--source-address` and `--destination-address` must be numeric unicast IPv4
  addresses. Wildcard, limited broadcast and multicast addresses are rejected.
- `--destination-port` is required and must be in `1..65535`.
- The socket binds the configured source address, sets `SO_BROADCAST` to false,
  then uses UDP `connect()` and `send()`. No `sendto()` destination is exposed.
- The target UAV ID must match `--uav-id`.
- The V1 record remains exactly:

```text
AVOIDANCE_COMMAND_V1,uav_id,timestamp_ms,valid_until_ms,active,east_mps,north_mps,up_mps
```

- `valid_until_ms` is generated per command from an EWMA of successful source
  intervals and jitter plus the command's observed queue/transport age. The
  estimate starts at `--initial-age-ms`, is clamped
  to `--min-age-ms..--max-age-ms`, and the maximum remains limited to 300 ms so
  it cannot outlive the DDS `AVOIDANCE_COMMAND` Lifespan ceiling.
- Startup output records `adaptive_validity=true`; every accepted send records
  the actual `validity_window_ms` used on the wire.
- `--max-future-ms` is limited to `0..100`; horizontal and vertical speed
  limits are required and checked before the socket sink is called.
- Send failures retain the already validated command for the existing retry
  policy. A newer timestamp supersedes a pending retry; an expired command is
  rejected and cleared.

## Windows build

Use a short out-of-tree path from a VS2017 x64 Native Tools prompt:

```powershell
$env:ZRDDS_HOME = '<ZRDDS_INSTALL_ROOT>'

cmake -S . -B .\out\build\windows-command `
  -G "Visual Studio 15 2017" -A x64 -T v140 `
  -DENABLE_ZRDDS=ON -DBUILD_TESTING=ON

cmake --build .\out\build\windows-command --config Debug `
  --target real_uav_zrdds_udp_command_sender
```

`ZRDDS_HOME` must remain set in the same shell when running the executable or
CTest, because the runtime uses it to locate the licence file.

## Run

Use the reviewed deployment profile or explicit per-session values. Reconfirm
the Raspberry Pi command endpoint and Windows interface address before every session.

```powershell
& .\out\build\windows-command\Debug\real_uav_zrdds_udp_command_sender.exe `
  --uav-id 3 `
  --domain-id 80 `
  --source-address <WINDOWS_IPV4> `
  --destination-address <RASPBERRY_PI_IPV4> `
  --destination-port <COMMAND_PORT> `
  --max-horizontal-speed-mps 2.0 `
  --max-vertical-speed-mps 0.5
```

The DDS domain defaults to 80, but it is shown explicitly because it must match
the state bridge, avoidance node, YOLO bridge and any dry-run observer used in
the same real-aircraft session.

The startup output must contain both `REAL UDP OUTPUT ENABLED` and
`single_unicast_only=true`, together with the exact source and destination
values. If startup rejects an endpoint, do not replace it with a wildcard,
broadcast or multicast address.

## Raspberry Pi dry-run validation

The Raspberry Pi receiver must already have passed its dry-run acceptance. Keep
propellers removed and allow only one operator to control the test.

1. Start the receiver with the exact Windows source IPv4 allow-list.
2. Send and observe one direct zero-velocity V1 command, including the
   `accepted`, `watchdog=fresh`, and `watchdog=conservative_stop` evidence.
3. Use the socket-free ZRDDS dry-run observer to confirm that the first command
   from the avoidance path is an exact zero velocity command.
4. Stop the observer, start this sender, then start the approved state and avoidance
   processes. Confirm source IP, target port, timestamps, validity and ENU
   velocity fields on both Windows and Raspberry Pi logs.
5. Only after zero velocity succeeds may a speed-limited small-velocity sample
   be observed by the dry-run receiver. The ROS 2 output adapter remains disabled throughout.

Save evidence outside the repository. Do not commit build directories, logs,
licence files, Visual Studio temporary files or local absolute paths.
