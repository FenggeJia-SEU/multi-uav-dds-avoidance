"""Pure Python encoder for the existing UAV_STATE_V1 UDP protocol."""

import ipaddress
import math
from dataclasses import dataclass
from typing import Any, Optional, Tuple

PROTOCOL_VERSION = "UAV_STATE_V1"
MAX_DATAGRAM_BYTES = 512


@dataclass(frozen=True)
class BridgeConfig:
    windows_ip: str
    udp_port: int
    uav_id: int
    odom_topic: str

    def validate(self) -> "BridgeConfig":
        try:
            address = ipaddress.ip_address(self.windows_ip)
        except ValueError as exc:
            raise ValueError("windows_ip must be a valid IPv4 address") from exc
        limited_broadcast = ipaddress.IPv4Address("255.255.255.255")
        if (address.version != 4 or address.is_multicast or address.is_unspecified
                or address == limited_broadcast):
            raise ValueError("windows_ip must be a specific IPv4 unicast address")
        if not 1 <= self.udp_port <= 65535:
            raise ValueError("udp_port must be in 1..65535")
        if not 1 <= self.uav_id <= 0xFFFFFFFF:
            raise ValueError("uav_id must be a nonzero uint32")
        if not self.odom_topic or not self.odom_topic.startswith("/"):
            raise ValueError("odom_topic must be an absolute ROS topic")
        return self


@dataclass(frozen=True)
class StateRecord:
    uav_id: int
    timestamp_ms: int
    position_enu: Tuple[float, float, float]
    velocity_enu: Tuple[float, float, float]


class CoordinateMapper:
    """Coordinate boundary awaiting the propeller-removed direction test."""

    def position_to_enu(self, position: Any) -> Tuple[float, float, float]:
        # Temporary identity only; the input frame has not been accepted as ENU.
        return float(position.x), float(position.y), float(position.z)

    def velocity_to_enu(self, velocity: Any) -> Tuple[float, float, float]:
        # Kept separate because velocity mapping must be accepted independently.
        return float(velocity.x), float(velocity.y), float(velocity.z)


def stamp_to_epoch_ms(stamp: Any) -> int:
    sec = int(stamp.sec)
    nanosec = int(stamp.nanosec)
    if sec < 0 or not 0 <= nanosec < 1_000_000_000:
        raise ValueError("invalid ROS timestamp")
    timestamp_ms = sec * 1000 + nanosec // 1_000_000
    if timestamp_ms == 0:
        raise ValueError("timestamp_ms must be nonzero")
    return timestamp_ms


def odometry_to_state(msg: Any, uav_id: int,
                      mapper: Optional[CoordinateMapper] = None) -> StateRecord:
    if not 1 <= int(uav_id) <= 0xFFFFFFFF:
        raise ValueError("uav_id must be a nonzero uint32")
    mapper = mapper or CoordinateMapper()
    return StateRecord(
        uav_id=int(uav_id),
        timestamp_ms=stamp_to_epoch_ms(msg.header.stamp),
        position_enu=mapper.position_to_enu(msg.pose.pose.position),
        velocity_enu=mapper.velocity_to_enu(msg.twist.twist.linear),
    )


def encode_state(state: StateRecord) -> bytes:
    values = state.position_enu + state.velocity_enu
    if not 1 <= state.uav_id <= 0xFFFFFFFF:
        raise ValueError("uav_id must be a nonzero uint32")
    if state.timestamp_ms <= 0:
        raise ValueError("timestamp_ms must be positive")
    if not all(math.isfinite(value) for value in values):
        raise ValueError("position and velocity values must be finite")
    fields = (PROTOCOL_VERSION, str(state.uav_id), str(state.timestamp_ms)) + tuple(
        str(value) for value in values)
    datagram = ",".join(fields).encode("ascii")
    if len(datagram) > MAX_DATAGRAM_BYTES:
        raise ValueError("encoded datagram exceeds 512 bytes")
    return datagram


def parse_state(datagram: bytes) -> StateRecord:
    if len(datagram) > MAX_DATAGRAM_BYTES:
        raise ValueError("datagram exceeds 512 bytes")
    fields = datagram.decode("ascii").split(",")
    if len(fields) != 9 or fields[0] != PROTOCOL_VERSION:
        raise ValueError("invalid UAV_STATE_V1 datagram")
    state = StateRecord(int(fields[1]), int(fields[2]),
                        tuple(float(value) for value in fields[3:6]),
                        tuple(float(value) for value in fields[6:9]))
    # Reuse all outbound validation, including finite checks.
    encode_state(state)
    return state


class MonotonicUdpStateSender:
    """Send each strictly newer Odometry source timestamp exactly once."""

    def __init__(self, config: BridgeConfig, udp_socket: Any,
                 mapper: Optional[CoordinateMapper] = None):
        self.config = config.validate()
        self.udp_socket = udp_socket
        self.mapper = mapper or CoordinateMapper()
        self.last_sent_timestamp_ms = None

    def send_odometry(self, msg: Any) -> bool:
        state = odometry_to_state(msg, self.config.uav_id, self.mapper)
        datagram = encode_state(state)
        if (self.last_sent_timestamp_ms is not None
                and state.timestamp_ms <= self.last_sent_timestamp_ms):
            return False
        self.udp_socket.sendto(
            datagram, (self.config.windows_ip, self.config.udp_port))
        self.last_sent_timestamp_ms = state.timestamp_ms
        return True
