import math
import unittest
from types import SimpleNamespace

from tools import real_uav_state_protocol as protocol


def odom(sec=100, nanosec=500000000):
    def vector(x, y, z):
        return SimpleNamespace(x=x, y=y, z=z)
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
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


class Ros2UdpStateProtocolTests(unittest.TestCase):
    def test_exact_wire_string_and_fields(self):
        state = protocol.odometry_to_state(odom(), 3)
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
            protocol.odometry_to_state(odom(), 3)))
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
        config = protocol.BridgeConfig(
            "192.0.2.10", 39003, 3, "/odom_global_003")
        self.assertIs(config, config.validate())
        for address in ("255.255.255.255", "239.1.1.1", "0.0.0.0", "::1"):
            with self.assertRaises(ValueError):
                protocol.BridgeConfig(
                    address, 39003, 3, "/odom_global_003").validate()
        invalid_configs = (
            protocol.BridgeConfig("192.0.2.10", 0, 3, "/odom_global_003"),
            protocol.BridgeConfig("192.0.2.10", 65536, 3, "/odom_global_003"),
            protocol.BridgeConfig("192.0.2.10", 39003, 0, "/odom_global_003"),
            protocol.BridgeConfig("192.0.2.10", 39003, 3, "odom_global_003"),
        )
        for config in invalid_configs:
            with self.assertRaises(ValueError):
                config.validate()

    def test_duplicate_and_reordered_timestamps_are_not_sent(self):
        sock = FakeSocket()
        config = protocol.BridgeConfig(
            "192.0.2.10", 39003, 3, "/odom_global_003")
        sender = protocol.MonotonicUdpStateSender(config, sock)
        self.assertTrue(sender.send_odometry(odom(100, 500000000)))
        self.assertFalse(sender.send_odometry(odom(100, 500000000)))
        self.assertFalse(sender.send_odometry(odom(100, 499000000)))
        self.assertEqual(1, len(sock.calls))
        self.assertEqual(("192.0.2.10", 39003), sock.calls[0][1])


if __name__ == "__main__":
    unittest.main()
