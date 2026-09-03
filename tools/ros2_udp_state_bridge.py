#!/usr/bin/env python3
"""Read-only ROS 2 Odometry to UAV_STATE_V1 UDP uplink."""

import argparse
import socket

try:
    from .real_uav_state_protocol import BridgeConfig, MonotonicUdpStateSender
except ImportError:  # Direct execution from tools/ on the Raspberry Pi.
    from real_uav_state_protocol import BridgeConfig, MonotonicUdpStateSender


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--windows-ip", required=True)
    parser.add_argument("--udp-port", required=True, type=int)
    parser.add_argument("--uav-id", required=True, type=int)
    parser.add_argument("--odom-topic", required=True)
    args, ros_args = parser.parse_known_args()
    config = BridgeConfig(args.windows_ip, args.udp_port, args.uav_id,
                          args.odom_topic).validate()

    try:
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
    except ImportError as exc:
        raise SystemExit("ROS 2 (rclpy/nav_msgs) is required on the Raspberry Pi") from exc

    class Ros2UdpStateBridge(Node):
        def __init__(self):
            node_name = f"ros2_udp_state_bridge_{config.uav_id:03d}"
            super().__init__(node_name)
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sender = MonotonicUdpStateSender(config, self.sock)
            self.sub = self.create_subscription(
                Odometry, config.odom_topic, self.odom_callback, 10)
            self.get_logger().info(
                f"{config.odom_topic} -> {config.windows_ip}:{config.udp_port} "
                f"as {config.uav_id} using UAV_STATE_V1")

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
