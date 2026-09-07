# Raspberry Pi UDP Command Receiver Dry Run

## Purpose and safety boundary

`real_uav_udp_command_receiver_dry_run` is a POSIX/Raspberry Pi executable that
binds a real UDP port, accepts packets only from one configured Windows IPv4
address and passes those packets through `RealUavUdpCommandIngress`.

Accepted ENU velocity and watchdog decisions are printed to the console only.
The executable does not publish ROS 2, write a serial port, arm an aircraft,
change flight mode or send any flight-control output.

## Build on the Raspberry Pi

The available ZRDDS package is Windows-only, so configure this target with
ZRDDS disabled:

```bash
cmake -S . -B out/build/pi-debug \
  -DENABLE_ZRDDS=OFF \
  -DBUILD_TESTING=ON \
  -DCMAKE_BUILD_TYPE=Debug

cmake --build out/build/pi-debug \
  --target real_uav_udp_command_receiver_dry_run
```

Run the POSIX receiver tests before hardware observation:

```bash
cmake --build out/build/pi-debug \
  --target real_uav_udp_command_socket_receiver_tests

cd out/build/pi-debug
ctest -R "^real_uav_udp_command_(socket_receiver_tests|receiver_dry_run_)" \
  --output-on-failure
```

## Required network values

- `--source-address` is the Windows controller's IPv4 address on the isolated
  test network, not the Raspberry Pi address. Wildcard, broadcast and multicast
  source values are rejected.
- `--listen-address` defaults to `0.0.0.0`.
- `--listen-port` is required. Port `16003` below is a bring-up example, not a
  frozen fleet-wide assignment.
- Windows and Raspberry Pi Unix clocks must be synchronized.

For the currently identified UAV 3 Raspberry Pi, the observed address is
`192.168.1.144`. Recheck it before each session rather than assuming the DHCP
lease is unchanged.

## Run on UAV 3

Keep propellers removed and do not start any ROS 2 command-output adapter.
Replace `<WINDOWS_IPV4>` and the example speed limits with verified values:

```bash
./out/build/pi-debug/real_uav_udp_command_receiver_dry_run \
  --uav-id 3 \
  --listen-address 0.0.0.0 \
  --listen-port 16003 \
  --source-address <WINDOWS_IPV4> \
  --max-horizontal-speed-mps 2.0 \
  --max-vertical-speed-mps 0.5 \
  --duration-ms 30000
```

The CLI may tighten but cannot weaken the shared timing contract:

- `--max-validity-ms` is limited to `1..300`;
- `--max-future-ms` is limited to `0..100`;
- `--receive-timeout-ms` is limited to `1..100`.

## Zero-velocity loopback observation

With only the Dry-Run receiver active on the Raspberry Pi, send one zero
velocity V1 packet from Windows PowerShell:

```powershell
$piAddress = "192.168.1.144"
$port = 16003
$now = [DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds()
$validUntil = $now + 300
$record = "AVOIDANCE_COMMAND_V1,3,$now,$validUntil,0,0.0,0.0,0.0"
$bytes = [Text.Encoding]::ASCII.GetBytes($record)
$udp = [Net.Sockets.UdpClient]::new()
[void]$udp.Send($bytes, $bytes.Length, $piAddress, $port)
$udp.Dispose()
```

Expected receiver evidence is:

```text
[DRY-RUN] accepted source=<WINDOWS_IPV4>:... velocity_enu_mps=(0,0,0)
[DRY-RUN] watchdog=fresh velocity_enu_mps=(0,0,0)
[DRY-RUN] watchdog=conservative_stop velocity_enu_mps=(0,0,0)
```

The final line must appear after the 300 ms validity window expires. Packets
from any IPv4 address other than the configured Windows source must be reported
as `unexpected source` and must not advance the timestamp ordering baseline.

## Remaining control-output gate

This PR validates only the real UDP ingress and fail-closed decision. Do not
connect the resolved velocity to the aircraft until the vendor ROS 2 Topic or
service, message type, ENU/body-frame conversion, refresh rate, flight-mode
prerequisites and watchdog behaviour are confirmed with propellers removed.
The V1 protocol is unauthenticated and unencrypted and must remain on an
isolated trusted test network.
