# PR10 transport-neutral vendor mission adapter

## Current safety boundary

The transport-neutral PR10 core contains no ROS 2 dependency and no production
mapper. An optional ROS 2 sink exists behind
`ENABLE_ROS2_VENDOR_MISSION_SINK=OFF`; it only converts and transports an
already mapped command. Both the adapter and ROS sink default to output
disabled. The only repository-provided mapper returns `MappingUnresolved`, so
enabling the ROS transport alone still cannot publish through the adapter.

No component calls `mav_send_target()`, arms, takes off, lands, changes mode,
or sends direct MAVLink.

The adapter reuses PR6 through a `RealUavVelocityResolver` callback. A Raspberry
Pi composition can bind that callback directly to
`RealUavUdpCommandSocketReceiver::resolveVelocity()`; unit tests bind it to
`RealUavUdpCommandIngress::resolveVelocity()`. Neither PR6 protocol parsing nor
its validation/watchdog logic is duplicated or modified.

## Confirmed vendor message shape

`VendorMissionCommand` preserves the manually confirmed 11-field
`std_msgs::msg::Float32MultiArray` order:

```text
[yaw, yaw_rate, px, py, pz, vx, vy, vz, ax, ay, az]
```

The transport-neutral `IVendorMissionVelocityMapper` owns conversion from the
PR6 ENU velocity decision plus `CurrentVehicleState` and a held
`PositionYawReference` to those fields. `IVendorMissionCommandSink` owns the
eventual transport. Topic name and publish rate are runtime configuration; the
core exposes the corresponding period but does not implement scheduling.

`IVendorVehicleStateProvider` supplies position, velocity, yaw and source
timestamp with explicit `Valid`, `Invalid` and `Stale` results. Invalid,
future or expired state is rejected before mapping; a zero-valued state is
never used as a substitute. `HoldReferencePosition` captures the first valid
position and yaw, holds them for the session, and clears them on software reset.

`IVendorMissionFrameTransform` is a separate gate. The production default is
`UnresolvedVendorMissionFrameTransform`; `IdentityTestVendorMissionFrameTransform`
is explicitly test-only. This keeps mixed-control tests deterministic without
claiming that the Odometry frame equals the vendor target frame.

The optional `Ros2VendorMissionCommandSink` converts the structure to
`std_msgs::msg::Float32MultiArray` with exactly 11 entries. Its topic is
required configuration and is never hard-coded. `/fcu_mission/mission_003` is
the confirmed UAV3 topic, but it is documentation evidence rather than a
reusable-core default. The sink has its own disabled-by-default gate and cannot
bypass the adapter's mapping gate.

## Confirmed vendor implementation facts

The vendor declares its MAVLink target as a value-initialized object:

```cpp
mavlink_set_position_target_local_ned_t set_position_target_local_ned{};
```

No later business-source assignment to `type_mask` was found, so the observed
implementation leaves `type_mask` at zero. The vendor `mav_send_target()` writes
position, velocity, acceleration and yaw into
`SET_POSITION_TARGET_LOCAL_NED`; it discards the supplied yaw-rate value and
forces the outgoing `yaw_rate` to `0.0f`.

The existing vendor `fcu_mission.cpp` path sends nonzero position targets with
zero velocity and acceleration. These facts show that mission input cannot be
treated as a confirmed velocity-only endpoint. They do not establish that
velocity control is safe.

UAV3 currently reports `/odom_global_003`. The input coordinate frame and its
ENU axis/sign mapping remain unconfirmed; no production identity mapping is
claimed by this adapter.

## Unresolved integration gate

**Production velocity-output blocker:** The confirmed vendor mission interface
forwards position, velocity, acceleration and yaw fields into
`SET_POSITION_TARGET_LOCAL_NED` while its zero-initialized `type_mask` remains
zero. Therefore the current interface cannot be treated as a velocity-only
control endpoint.

Production enablement requires one of:

1. a vendor-confirmed velocity-only interface or `type_mask` configuration; or
2. a fully specified mixed position/velocity contract covering current-state
   and yaw requirements, coordinate transforms and watchdog behaviour.

Until then, real output remains fail-closed. The remaining unresolved items are:

- the required production `type_mask` and confirmed `coordinate_frame`;
- exact ENU-to-vendor-frame axis/sign conversion;
- whether position, acceleration, yaw and yaw-rate fields are ignored or active;
- the real mission Topic name/remapping and required refresh rate;
- vendor behaviour for conservative zero velocity and stale input.

When a valid hold reference exists, `ConservativeStop` maps to that same held
position and yaw with zero velocity. Without valid state or a held reference,
no command is published.

Once confirmed, add a named production mapper with explicit axis/sign and
field-use semantics. Keep the transport-neutral tests buildable with
`ENABLE_ZRDDS=OFF` and without ROS 2.

## Optional ROS 2 validation build

Only a sourced ROS 2/ament environment can enable the transport target. Source
`/opt/ros/humble/setup.bash` before configuring so that CMake discovers
`ament_cmake`, `rclcpp`, `std_msgs` and `nav_msgs`. The integration test creates
an Odometry publisher on `/pr10_test/odom` and observes the converted mission
message on `/pr10_test/mission`. It checks the complete transport chain,
fresh/stale/invalid timestamp gating, and ConservativeStop after the PR6
watchdog expires. No automated test uses `/fcu_mission/mission_003`; a real
mission-topic composition remains intentionally absent.

For a clean Raspberry Pi Humble shell, the equivalent commands are:

```bash
source /opt/ros/humble/setup.bash
cd /home/pi/multi-uav-dds-avoidance-pr10
cmake -S . -B out/build/pi-pr10 \
  -DENABLE_ZRDDS=OFF -DENABLE_ROS2_VENDOR_MISSION_SINK=ON \
  -DBUILD_TESTING=ON
cmake --build out/build/pi-pr10 --target \
  ros2_vendor_mission_command_sink_tests \
  ros2_vendor_mission_adapter_integration_tests
ctest --test-dir out/build/pi-pr10 \
  -R '^ros2_vendor_mission_(command_sink|adapter_integration)_tests$' \
  --output-on-failure
```
