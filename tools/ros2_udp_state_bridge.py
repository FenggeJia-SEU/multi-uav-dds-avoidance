#!/usr/bin/env python3
"""Read-only ROS 2 Odometry to UAV_STATE_V1 UDP uplink."""

import argparse
import socket

try:
    from .real_uav_state_protocol import (
        AxisMapping,
        BridgeConfig,
        CoordinateMapper,
        FANCISWARM_UWB_TO_ENU_AXES,
        MonotonicUdpStateSender,
    )
except ImportError:  # Direct execution from tools/ on the Raspberry Pi.
    from real_uav_state_protocol import (
        AxisMapping,
        BridgeConfig,
        CoordinateMapper,
        FANCISWARM_UWB_TO_ENU_AXES,
        MonotonicUdpStateSender,
    )


def parse_arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-ip", required=True)
    parser.add_argument("--windows-ip", required=True)
    parser.add_argument("--udp-port", required=True, type=int)
    parser.add_argument("--uav-id", required=True, type=int)
    parser.add_argument("--odom-topic", required=True)
    parser.add_argument("--expected-frame-id", required=True)
    parser.add_argument(
        "--position-axes", default=FANCISWARM_UWB_TO_ENU_AXES,
        help=("signed source axes for ENU; defaults to the verified "
              "FanciSwarm/UWB mapping +y,+x,+z"))
    parser.add_argument(
        "--velocity-axes", default=FANCISWARM_UWB_TO_ENU_AXES,
        help=("signed source axes for ENU; defaults to the verified "
              "FanciSwarm/UWB mapping +y,+x,+z"))
    return parser.parse_known_args(argv)


def main() -> None:
    args, ros_args = parse_arguments()
    config = BridgeConfig(
        args.source_ip,
        args.windows_ip,
        args.udp_port,
        args.uav_id,
        args.odom_topic,
        args.expected_frame_id,
    ).validate()
    mapper = CoordinateMapper(
        AxisMapping.from_spec(args.position_axes),
        AxisMapping.from_spec(args.velocity_axes),
    )

    try:
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
    except ImportError as exc:
        raise SystemExit("ROS 2 (rclpy/nav_msgs) is required on the Raspberry Pi") from exc

    class Ros2UdpStateBridge(Node):
        def __init__(self):
            node_name = f"ros2_udp_state_bridge_{config.uav_id:03d}"
            super().__init__(node_name)
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.bind((config.source_ip, 0))
            self.sender = MonotonicUdpStateSender(config, self.sock, mapper)
            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self.sub = self.create_subscription(
                Odometry, config.odom_topic, self.odom_callback, qos)
            self.get_logger().info(
                f"{config.odom_topic} frame={config.expected_frame_id!r} -> "
                f"{config.windows_ip}:{config.udp_port} from {config.source_ip} "
                f"as {config.uav_id} using UAV_STATE_V1; "
                f"position_axes={mapper.position_axes} "
                f"velocity_axes={mapper.velocity_axes}")

        def odom_callback(self, msg):
            try:
                sent = self.sender.send_odometry(msg)
            except (TypeError, ValueError, OverflowError) as exc:
                self.get_logger().error(f"invalid Odometry state: {exc}")
                return
            except OSError as exc:
                self.get_logger().error(f"UDP send failed: {exc}")
                return
            if not sent:
                stamp = msg.header.stamp
                timestamp_ms = int(stamp.sec) * 1000 + int(stamp.nanosec) // 1_000_000
                self.get_logger().warning(
                    f"dropped non-increasing Odometry timestamp {timestamp_ms}")

        def destroy_node(self):
            self.sock.close()
            return super().destroy_node()

    rclpy.init(args=ros_args)
    node = Ros2UdpStateBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
