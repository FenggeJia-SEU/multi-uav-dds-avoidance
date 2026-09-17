# Raspberry Pi ROS 2 state uplink

This read-only tool subscribes to `nav_msgs/msg/Odometry` and sends the existing
ASCII `UAV_STATE_V1` protocol to one configured Windows IPv4 unicast endpoint.
The authoritative protocol and Windows ingress requirements are documented in
[`RealUavUdpStateBridge.md`](RealUavUdpStateBridge.md). No JSON wire schema is
introduced. The tool has no arm, takeoff, mission, motion, command, or other
flight-control path.

The exact nine-field datagram is:

```text
UAV_STATE_V1,uav_id,timestamp_ms,east_m,north_m,up_m,east_mps,north_mps,up_mps
```

Run on Raspberry Pi:

```bash
source /opt/ros/humble/setup.bash
python3 tools/ros2_udp_state_bridge.py \
  --source-ip 192.168.1.144 \
  --windows-ip <WINDOWS_IPV4> --udp-port 15003 --uav-id 3 \
  --odom-topic /odom_global_003 --expected-frame-id map \
  --position-axes +y,+x,+z \
  --velocity-axes +y,+x,+z
```

For the verified UAV3 installation, `fcu_bridge_003` uses `/dev/ttyAMA0`; the
successful session used the vendor parameter `BANDRATE=115200`. The serial
setting belongs to the vendor bridge, not this UDP uplink, so verify the live
node parameter instead of assuming the vendor default. After its telemetry
handshake, the bridge publishes `/odom_global_003` with `frame_id=map` at
approximately 10 Hz. The state ingress port is 15003; do not reuse the command
port 16003.

`--source-ip` is required so the UDP socket binds the Raspberry Pi LAN address
that the Windows ingress allow-list expects. Broadcast, multicast, unspecified
addresses, invalid ports/IDs and non-absolute ROS topics are rejected. The ROS
subscription is reliable, volatile, and keep-last depth 1. Each Odometry
callback sends at most one datagram. A
timestamp equal to or older than the last successfully sent source timestamp is
logged and discarded, so the sender does not repeat cached state. Confirm the
topic type, `frame_id`, QoS and approximately 10 Hz with `ros2 topic type`,
`ros2 topic echo`, `ros2 topic info -v` and `ros2 topic hz`.

On Windows, the ROS-independent protocol and mock Odometry conversion tests
run with:

```powershell
python -m unittest tools.test_ros2_udp_state_bridge -v
```

The original Odometry `header.stamp` is converted with
`sec * 1000 + nanosec // 1000000`; the sender never retimestamps a sample.
All six values must be finite and the encoded datagram cannot exceed 512 bytes.

FanciSwarm/UWB reports `x=north`, `y=east`, and `z=up`, while `UAV_STATE_V1`
uses ENU order (`east`, `north`, `up`). The bridge therefore defaults both
position and velocity mappings to `+y,+x,+z`; do not use the identity mapping
`+x,+y,+z` for this installation. Position and velocity mappings remain
separately overridable signed permutations for other verified platforms. A
mapping contains east, north and up source components in that order, for
example `+x,-y,+z`; each of x/y/z must occur exactly once and every sign must be
written explicitly. Override either mapping only from a propeller-removed
direction experiment and record the approved values in the test evidence. A
frame mismatch is rejected before any datagram is sent.
