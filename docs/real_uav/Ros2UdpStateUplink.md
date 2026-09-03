# PR7 Raspberry Pi ROS 2 state uplink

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
  --windows-ip <WINDOWS_IPV4> --udp-port 39003 --uav-id 3 \
  --odom-topic /odom_global_003
```

Broadcast, multicast, unspecified addresses, invalid ports/IDs and non-absolute
ROS topics are rejected. Each Odometry callback sends at most one datagram. A
timestamp equal to or older than the last successfully sent source timestamp is
logged and discarded, so the sender does not repeat cached state. Confirm the
topic type and approximately 10 Hz with `ros2 topic type` and `ros2 topic hz`.

On Windows, the ROS-independent protocol and mock Odometry conversion tests
run with:

```powershell
python -m unittest tools.test_ros2_udp_state_bridge -v
```

The original Odometry `header.stamp` is converted with
`sec * 1000 + nanosec // 1000000`; the sender never retimestamps a sample.
All six values must be finite and the encoded datagram cannot exceed 512 bytes.

`CoordinateMapper.position_to_enu()` and `velocity_to_enu()` are separate
conversion boundaries. Both are temporary identity mappings only; this does
not assert that `/odom_global_003` is ENU. Axis order and signs remain a TODO
pending a propeller-removed real-aircraft direction experiment and sign-off.
