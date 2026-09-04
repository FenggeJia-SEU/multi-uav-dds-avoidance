import math
import unittest
from types import SimpleNamespace

from tools import real_uav_state_protocol as protocol
from tools import ros2_udp_state_bridge as bridge


def odom(sec=100, nanosec=500000000, frame_id="map"):
    def vector(x, y, z):
        return SimpleNamespace(x=x, y=y, z=z)
    return SimpleNamespace(
        header=SimpleNamespace(
            stamp=SimpleNamespace(sec=sec, nanosec=nanosec),
            frame_id=frame_id),
        pose=SimpleNamespace(
            pose=SimpleNamespace(position=vector(1.0, 2.0, 3.0))),
        twist=SimpleNamespace(
            twist=SimpleNamespace(linear=vector(0.1, 0.2, 0.3))),
    )


class FakeSocket:
    def __init__(self):
        self.calls = []

    def sendto(self, data, destination):
        self.calls.append((data, destination))
        return len(data)


def identity_mapper():
    axes = protocol.AxisMapping.from_spec("+x,+y,+z")
    return protocol.CoordinateMapper(axes, axes)


def valid_config():
    return protocol.BridgeConfig(
        "192.0.2.20", "192.0.2.10", 15003, 3,
        "/odom_global_003", "map")


class Ros2UdpStateProtocolTests(unittest.TestCase):
    def test_exact_wire_string_and_fields(self):
        state = protocol.odometry_to_state(odom(), 3, "map", identity_mapper())
        encoded = protocol.encode_state(state)
        self.assertEqual(
            b"UAV_STATE_V1,3,100500,1.0,2.0,3.0,0.1,0.2,0.3", encoded)
        self.assertLessEqual(len(encoded), protocol.MAX_DATAGRAM_BYTES)
        self.assertEqual(3, state.uav_id)
        self.assertEqual(100500, state.timestamp_ms)
        self.assertEqual((1.0, 2.0, 3.0), state.position_enu)
        self.assertEqual((0.1, 0.2, 0.3), state.velocity_enu)

    def test_encode_parse_field_round_trip(self):
        state = protocol.parse_state(protocol.encode_state(
            protocol.odometry_to_state(odom(), 3, "map", identity_mapper())))
        self.assertEqual(3, state.uav_id)
        self.assertEqual(100500, state.timestamp_ms)
        self.assertEqual((1.0, 2.0, 3.0), state.position_enu)
        self.assertEqual((0.1, 0.2, 0.3), state.velocity_enu)

    def test_nan_and_infinity_are_rejected(self):
        for invalid in (math.nan, math.inf, -math.inf):
            for position in (True, False):
                state = protocol.StateRecord(
                    3, 100500,
                    (invalid, 2.0, 3.0) if position else (1.0, 2.0, 3.0),
                    (invalid, 0.2, 0.3) if not position else (0.1, 0.2, 0.3))
                with self.assertRaises(ValueError):
                    protocol.encode_state(state)

    def test_ipv4_unicast_and_other_config_validation(self):
        config = valid_config()
        self.assertIs(config, config.validate())
        for address in ("255.255.255.255", "239.1.1.1", "0.0.0.0", "::1"):
            with self.assertRaises(ValueError):
                protocol.BridgeConfig(
                    "192.0.2.20", address, 15003, 3,
                    "/odom_global_003", "map").validate()
            with self.assertRaises(ValueError):
                protocol.BridgeConfig(
                    address, "192.0.2.10", 15003, 3,
                    "/odom_global_003", "map").validate()
        invalid_configs = (
            protocol.BridgeConfig(
                "192.0.2.20", "192.0.2.10", 0, 3,
                "/odom_global_003", "map"),
            protocol.BridgeConfig(
                "192.0.2.20", "192.0.2.10", 65536, 3,
                "/odom_global_003", "map"),
            protocol.BridgeConfig(
                "192.0.2.20", "192.0.2.10", 15003, 0,
                "/odom_global_003", "map"),
            protocol.BridgeConfig(
                "192.0.2.20", "192.0.2.10", 15003, 3,
                "odom_global_003", "map"),
            protocol.BridgeConfig(
                "192.0.2.20", "192.0.2.10", 15003, 3,
                "/odom_global_003", ""),
        )
        for config in invalid_configs:
            with self.assertRaises(ValueError):
                config.validate()

    def test_duplicate_and_reordered_timestamps_are_not_sent(self):
        sock = FakeSocket()
        config = valid_config()
        sender = protocol.MonotonicUdpStateSender(config, sock, identity_mapper())
        self.assertTrue(sender.send_odometry(odom(100, 500000000)))
        self.assertFalse(sender.send_odometry(odom(100, 500000000)))
        self.assertFalse(sender.send_odometry(odom(100, 499000000)))
        self.assertEqual(1, len(sock.calls))
        self.assertEqual(("192.0.2.10", 15003), sock.calls[0][1])

    def test_axis_mapping_is_explicit_and_separate(self):
        position = protocol.AxisMapping.from_spec("-y,+x,+z")
        velocity = protocol.AxisMapping.from_spec("+y,-x,-z")
        mapper = protocol.CoordinateMapper(position, velocity)
        state = protocol.odometry_to_state(odom(), 3, "map", mapper)
        self.assertEqual((-2.0, 1.0, 3.0), state.position_enu)
        self.assertEqual((0.2, -0.1, -0.3), state.velocity_enu)
        for invalid in ("x,+y,+z", "+x,+x,+z", "+x,+y", "+x,+y,+q"):
            with self.assertRaises(ValueError):
                protocol.AxisMapping.from_spec(invalid)

    def test_fanciswarm_uwb_axes_are_swapped_to_enu(self):
        mapper = protocol.fanciswarm_uwb_to_enu_mapper()
        state = protocol.odometry_to_state(odom(), 3, "map", mapper)
        self.assertEqual("+y,+x,+z", str(mapper.position_axes))
        self.assertEqual("+y,+x,+z", str(mapper.velocity_axes))
        self.assertEqual((2.0, 1.0, 3.0), state.position_enu)
        self.assertEqual((0.2, 0.1, 0.3), state.velocity_enu)

    def test_cli_defaults_to_fanciswarm_uwb_axes(self):
        args, ros_args = bridge.parse_arguments([
            "--source-ip", "192.0.2.20",
            "--windows-ip", "192.0.2.10",
            "--udp-port", "15003",
            "--uav-id", "3",
            "--odom-topic", "/odom_global_003",
            "--expected-frame-id", "map",
        ])
        self.assertEqual("+y,+x,+z", args.position_axes)
        self.assertEqual("+y,+x,+z", args.velocity_axes)
        self.assertEqual([], ros_args)

    def test_unexpected_frame_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "unexpected Odometry frame_id"):
            protocol.odometry_to_state(
                odom(frame_id="odom"), 3, "map", identity_mapper())

    def test_timestamp_must_fit_uint64(self):
        too_large_sec = protocol.MAX_TIMESTAMP_MS // 1000 + 1
        with self.assertRaises(ValueError):
            protocol.odometry_to_state(
                odom(sec=too_large_sec, nanosec=999000000),
                3, "map", identity_mapper())

    def test_partial_datagram_send_is_failure_and_not_committed(self):
        class PartialSocket(FakeSocket):
            def sendto(self, data, destination):
                super().sendto(data, destination)
                return len(data) - 1

        sender = protocol.MonotonicUdpStateSender(
            valid_config(), PartialSocket(), identity_mapper())
        with self.assertRaises(OSError):
            sender.send_odometry(odom())
        self.assertIsNone(sender.last_sent_timestamp_ms)


if __name__ == "__main__":
    unittest.main()
