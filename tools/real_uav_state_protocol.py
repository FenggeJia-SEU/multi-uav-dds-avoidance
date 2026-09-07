"""Pure Python encoder for the existing UAV_STATE_V1 UDP protocol."""

import ipaddress
import math
from dataclasses import dataclass
from typing import Any, Tuple

PROTOCOL_VERSION = "UAV_STATE_V1"
MAX_DATAGRAM_BYTES = 512
MAX_TIMESTAMP_MS = (1 << 64) - 1
FANCISWARM_UWB_TO_ENU_AXES = "+y,+x,+z"


def _validate_specific_ipv4(value: str, field_name: str) -> str:
    try:
        address = ipaddress.ip_address(value)
    except ValueError as exc:
        raise ValueError(f"{field_name} must be a valid IPv4 address") from exc
    limited_broadcast = ipaddress.IPv4Address("255.255.255.255")
    if (address.version != 4 or address.is_multicast or address.is_unspecified
            or address == limited_broadcast):
        raise ValueError(f"{field_name} must be a specific IPv4 unicast address")
    return str(address)


@dataclass(frozen=True)
class BridgeConfig:
    source_ip: str
    windows_ip: str
    udp_port: int
    uav_id: int
    odom_topic: str
    expected_frame_id: str

    def validate(self) -> "BridgeConfig":
        _validate_specific_ipv4(self.source_ip, "source_ip")
        _validate_specific_ipv4(self.windows_ip, "windows_ip")
        if not 1 <= self.udp_port <= 65535:
            raise ValueError("udp_port must be in 1..65535")
        if not 1 <= self.uav_id <= 0xFFFFFFFF:
            raise ValueError("uav_id must be a nonzero uint32")
        if (not self.odom_topic or self.odom_topic == "/"
                or not self.odom_topic.startswith("/")):
            raise ValueError("odom_topic must be an absolute ROS topic")
        if not self.expected_frame_id or self.expected_frame_id.strip() != self.expected_frame_id:
            raise ValueError("expected_frame_id must be a non-empty exact frame id")
        return self


@dataclass(frozen=True)
class StateRecord:
    uav_id: int
    timestamp_ms: int
    position_enu: Tuple[float, float, float]
    velocity_enu: Tuple[float, float, float]


@dataclass(frozen=True)
class AxisMapping:
    """One explicit signed permutation from an input vector to ENU."""

    components: Tuple[Tuple[str, float], Tuple[str, float], Tuple[str, float]]

    @classmethod
    def from_spec(cls, spec: str) -> "AxisMapping":
        tokens = tuple(token.strip() for token in spec.split(","))
        if len(tokens) != 3:
            raise ValueError("axis mapping must contain exactly three components")
        parsed = []
        used_axes = set()
        for token in tokens:
            if len(token) != 2 or token[0] not in "+-" or token[1] not in "xyz":
                raise ValueError("axis components must be explicit +x/-x/+y/-y/+z/-z")
            if token[1] in used_axes:
                raise ValueError("axis mapping must use x, y and z exactly once")
            used_axes.add(token[1])
            parsed.append((token[1], 1.0 if token[0] == "+" else -1.0))
        return cls(tuple(parsed))

    def apply(self, vector: Any) -> Tuple[float, float, float]:
        return tuple(sign * float(getattr(vector, axis))
                     for axis, sign in self.components)

    def __str__(self) -> str:
        return ",".join(("+" if sign > 0 else "-") + axis
                        for axis, sign in self.components)


class CoordinateMapper:
    """Separately approved position and velocity mappings to ENU."""

    def __init__(self, position_axes: AxisMapping, velocity_axes: AxisMapping):
        self.position_axes = position_axes
        self.velocity_axes = velocity_axes

    def position_to_enu(self, position: Any) -> Tuple[float, float, float]:
        return self.position_axes.apply(position)

    def velocity_to_enu(self, velocity: Any) -> Tuple[float, float, float]:
        return self.velocity_axes.apply(velocity)


def fanciswarm_uwb_to_enu_mapper() -> CoordinateMapper:
    """Map FanciSwarm/UWB x=north, y=east, z=up vectors to ENU."""
    axes = AxisMapping.from_spec(FANCISWARM_UWB_TO_ENU_AXES)
    return CoordinateMapper(axes, axes)


def stamp_to_epoch_ms(stamp: Any) -> int:
    sec = int(stamp.sec)
    nanosec = int(stamp.nanosec)
    if sec < 0 or not 0 <= nanosec < 1_000_000_000:
        raise ValueError("invalid ROS timestamp")
    timestamp_ms = sec * 1000 + nanosec // 1_000_000
    if not 1 <= timestamp_ms <= MAX_TIMESTAMP_MS:
        raise ValueError("timestamp_ms must be a nonzero uint64")
    return timestamp_ms


def odometry_to_state(msg: Any, uav_id: int, expected_frame_id: str,
                      mapper: CoordinateMapper) -> StateRecord:
    if not 1 <= int(uav_id) <= 0xFFFFFFFF:
        raise ValueError("uav_id must be a nonzero uint32")
    if msg.header.frame_id != expected_frame_id:
        raise ValueError(
            f"unexpected Odometry frame_id {msg.header.frame_id!r}; "
            f"expected {expected_frame_id!r}")
    return StateRecord(
        uav_id=int(uav_id),
        timestamp_ms=stamp_to_epoch_ms(msg.header.stamp),
        position_enu=mapper.position_to_enu(msg.pose.pose.position),
        velocity_enu=mapper.velocity_to_enu(msg.twist.twist.linear),
    )


def encode_state(state: StateRecord) -> bytes:
    if len(state.position_enu) != 3 or len(state.velocity_enu) != 3:
        raise ValueError("position and velocity must each contain three values")
    values = state.position_enu + state.velocity_enu
    if (not isinstance(state.uav_id, int) or isinstance(state.uav_id, bool)
            or not 1 <= state.uav_id <= 0xFFFFFFFF):
        raise ValueError("uav_id must be a nonzero uint32")
    if (not isinstance(state.timestamp_ms, int)
            or isinstance(state.timestamp_ms, bool)
            or not 1 <= state.timestamp_ms <= MAX_TIMESTAMP_MS):
        raise ValueError("timestamp_ms must be a nonzero uint64")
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
                 mapper: CoordinateMapper):
        self.config = config.validate()
        self.udp_socket = udp_socket
        self.mapper = mapper
        self.last_sent_timestamp_ms = None

    def send_odometry(self, msg: Any) -> bool:
        state = odometry_to_state(
            msg, self.config.uav_id, self.config.expected_frame_id, self.mapper)
        datagram = encode_state(state)
        if (self.last_sent_timestamp_ms is not None
                and state.timestamp_ms <= self.last_sent_timestamp_ms):
            return False
        sent = self.udp_socket.sendto(
            datagram, (self.config.windows_ip, self.config.udp_port))
        if sent != len(datagram):
            raise OSError("UDP socket reported a partial datagram send")
        self.last_sent_timestamp_ms = state.timestamp_ms
        return True
