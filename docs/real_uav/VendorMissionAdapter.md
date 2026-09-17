# Transport-neutral vendor mission adapter

## Current safety boundary

The transport-neutral core contains no ROS 2 dependency. The optional
`real_uav_ros2_command_adapter` composition and ROS 2 sink exist behind
`ENABLE_ROS2_VENDOR_MISSION_SINK=OFF`. They bind the validated socket receiver and
watchdog to Odometry, the confirmed ENU-to-vendor transform, and one configured
mission Topic. Real output is disabled unless `--enable-real-output` is passed;
even then, nonzero velocity remains blocked unless the separate
`--allow-nonzero-output` gate is passed. The unresolved mapper/transform remains
an explicit fail-closed choice.

With real output disabled, the composition uses an in-process dry-run sink.
It still validates UDP input, Odometry freshness, the watchdog, nonzero gate
and ENU-to-vendor mapping, then logs `would_publish`; it does not create a ROS
mission publisher.

No component calls `mav_send_target()`, arms, takes off, lands, changes mode,
or sends direct MAVLink.

The adapter reuses the receiver core through a `RealUavVelocityResolver` callback. The
Raspberry Pi composition binds that callback directly to
`RealUavUdpCommandSocketReceiver::resolveVelocity()`. Neither protocol
parsing nor its validation/watchdog logic is duplicated or modified.

## Confirmed vendor message shape

`VendorMissionCommand` preserves the manually confirmed 11-field
`std_msgs::msg::Float32MultiArray` order:

```text
[yaw, yaw_rate, px, py, pz, vx, vy, vz, ax, ay, az]
```

The transport-neutral `IVendorMissionVelocityMapper` owns conversion from the
validated ENU velocity decision plus `CurrentVehicleState` and a held
`PositionYawReference` to those fields. `IVendorMissionCommandSink` owns the
eventual transport. Topic name and publish rate are runtime configuration; the
core exposes the corresponding period but does not implement scheduling.

`IVendorVehicleStateProvider` supplies position, velocity, yaw and source
timestamp with explicit `Valid`, `Invalid` and `Stale` results. A zero-valued
state is never substituted for missing initial state. The ROS 2 provider also
requires operator-supplied horizontal-position, altitude and velocity limits;
finite Odometry outside that physical envelope is marked invalid before any
hold reference or mission message can use it. `HoldReferencePosition`
captures the first valid position and yaw and clears them on software reset.
After capture, stale or invalid Odometry forces publication of that held
position/yaw with zero velocity so a prior nonzero target is not left latched.

`IVendorMissionFrameTransform` is a separate gate. Odometry and its held
position/yaw reference already use the vendor NEU frame and are preserved.
The production `EnuToVendorNeuFrameTransform` swaps only the incoming
velocity from ENU `(E,N,U)` to vendor `(N,E,U)` without sign inversion.
`UnresolvedVendorMissionFrameTransform` remains an explicit fail-closed choice, and
`IdentityTestVendorMissionFrameTransform` is test-only.

The optional `Ros2VendorMissionCommandSink` converts the structure to
`std_msgs::msg::Float32MultiArray` with exactly 11 entries. Its topic is
required configuration and is never hard-coded. `/mission_003` is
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
mixed-control flight behaviour is safe.

## Confirmed UAV3 runtime facts

- IP: `192.168.1.144`
- container: `fanciswarm`
- bridge node: `/fcu_bridge_003`
- serial: `/dev/ttyAMA0`; the last successful bridge configuration used `BANDRATE=115200` (verify the live node parameter before every session)
- `set_goal=false`, `simple_target=true`
- Odometry: `/odom_global_003`, `nav_msgs/msg/Odometry`, `frame_id=map`
- mission: `/mission_003`, `std_msgs/msg/Float32MultiArray`

Current vendor mission axes are X=North, Y=East, Z=Up. Adapter input is ENU:
X=East, Y=North, Z=Up. Therefore the confirmed production mapping is
`(E,N,U) -> (N,E,U)` with no sign inversion. The `path_target` visualization
code's `y = -target_pos_y` is not part of the FCU control transform.

## Remaining production safety gate

**Production velocity-output blocker:** The confirmed vendor mission interface
forwards position, velocity, acceleration and yaw fields into
`SET_POSITION_TARGET_LOCAL_NED` while its zero-initialized `type_mask` remains
zero. Therefore the current interface cannot be treated as a velocity-only
control endpoint.

Nonzero output must remain disabled until the mixed position/velocity control
contract is validated with propellers removed. Remaining limitations
include the exact `type_mask`/`coordinate_frame` semantics, whether each target
dimension is acted on as expected, and vendor behaviour for conservative zero
velocity and stale input. No mixed-control flight behaviour has been validated.

When a valid hold reference exists, `ConservativeStop` maps to that same held
position and yaw with zero velocity. Without valid state or a held reference,
no command is published.

No real mission Topic is selected by default. The composition never arms,
takes off, lands or changes flight mode. Keep transport-neutral tests buildable
with `ENABLE_ZRDDS=OFF` and without ROS 2.

## Optional ROS 2 validation build

Only a sourced ROS 2/ament environment can enable the transport target. Source
`/opt/ros/humble/setup.bash` before configuring so that CMake discovers
`ament_cmake`, `rclcpp`, `std_msgs` and `nav_msgs`. The integration test creates
an Odometry publisher on `/pr10_test/odom` and observes the converted mission
message on `/pr10_test/mission`. It checks the complete transport chain,
fresh/stale/invalid timestamp handling, and ConservativeStop after the UDP
watchdog expires. No automated test uses the real `/mission_003` Topic.

For a clean Raspberry Pi Humble shell, the equivalent commands are:

```bash
source /opt/ros/humble/setup.bash
cd <REPOSITORY_ROOT>
cmake -S . -B out/build/pi-real \
  -DENABLE_ZRDDS=OFF -DENABLE_ROS2_VENDOR_MISSION_SINK=ON \
  -DBUILD_TESTING=ON
cmake --build out/build/pi-real --target \
  real_uav_ros2_command_adapter \
  ros2_vendor_mission_command_sink_tests \
  ros2_vendor_mission_adapter_integration_tests
ctest --test-dir out/build/pi-real \
  -R '^(ros2_vendor_mission_.*|real_uav_ros2_command_adapter_.*)$' \
  --output-on-failure
```

First run with output disabled:

```bash
./out/build/pi-real/real_uav_ros2_command_adapter \
  --uav-id 3 --listen-address 0.0.0.0 --listen-port 16003 \
  --source-address <WINDOWS_IPV4> \
  --max-horizontal-speed-mps 2.0 --max-vertical-speed-mps 1.0 \
  --max-horizontal-position-m 20 --min-up-m -0.2 --max-up-m 3.0 \
  --odometry-topic /odom_global_003 --mission-topic /mission_003 \
  --duration-ms 60000
```

The numeric envelope above only illustrates the required command shape. Use
the measured UWB origin, permitted flight volume and approved aircraft limits
for the actual site; do not widen a limit to suppress an invalid-state stop.

The expected evidence includes `[UDP] accepted`, an `[ADAPTER]` transition to
`resolution=fresh`, a `[DRY-RUN] would_publish` record, and a later transition
back to `resolution=conservative_stop`. No `/mission_003` publisher is created.

Only after the dry-run succeeds, remove the propellers and add
`--enable-real-output` for the zero-velocity test. Do not pass
`--allow-nonzero-output` until the mixed-control contract and the zero-output
test have both been approved. On shutdown the receiver is reset and the
adapter attempts one final conservative-stop publication.
