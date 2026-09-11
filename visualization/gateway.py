#!/usr/bin/env python3
"""Read-only HTTP/WebSocket gateway for multi-UAV visualization data.

Only Python's standard library is used. Live/CSV/demo modes are read-only.
The explicit algorithm and patrol modes can manage only their own software
simulation processes; neither can control aircraft or select a DDS domain
through HTTP.
"""

from __future__ import print_function

import argparse
import base64
import copy
import csv
import hashlib
import json
import math
import os
import signal
import socketserver
import struct
import subprocess
import sys
import threading
import tempfile
import time
import uuid
import warnings
from urllib.parse import urlsplit

try:
    from http.server import BaseHTTPRequestHandler, HTTPServer
except ImportError:  # pragma: no cover - Python 3 is required by the CLI.
    raise RuntimeError("visualization/gateway.py requires Python 3")


SCHEMA_VERSION = "1.0"
VALID_DATA_MODES = frozenset(("LIVE", "REPLAY", "DEMO"))
CSV_REQUIRED_COLUMNS = frozenset((
    "timestamp_ms", "uav_id",
    "pos_east_m", "pos_north_m", "pos_up_m",
    "vel_east_mps", "vel_north_mps", "vel_up_mps",
    "target_east_m", "target_north_m", "target_up_m",
    "planner", "mode", "conflict", "tcpa_s", "dcpa_m",
    "min_separation_m", "state_age_ms", "drop", "compute_time_ms",
))


def now_ms():
    return int(time.time() * 1000)


def _finite_float(value, field):
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        raise ValueError("{} must be numeric".format(field))
    if not math.isfinite(parsed):
        raise ValueError("{} must be finite".format(field))
    return parsed


def _integer(value, field):
    try:
        return int(value)
    except (TypeError, ValueError):
        raise ValueError("{} must be an integer".format(field))


def safety_envelope(horizontal_m=None, vertical_m=None, source="NOT_CONFIGURED"):
    if horizontal_m is None and vertical_m is None:
        return {
            "configured": False,
            "horizontal_m": None,
            "vertical_m": None,
            "source": "NOT_CONFIGURED",
        }
    if horizontal_m is None or vertical_m is None:
        raise ValueError("horizontal and vertical safety values must be supplied together")
    horizontal = _finite_float(horizontal_m, "horizontal safety distance")
    vertical = _finite_float(vertical_m, "vertical safety distance")
    if horizontal <= 0.0 or vertical <= 0.0:
        raise ValueError("safety distances must be positive")
    return {
        "configured": True,
        "horizontal_m": horizontal,
        "vertical_m": vertical,
        "source": source,
    }


def default_environment_maps(timestamp_ms):
    """Return the same photographed R2 map as the C++ publisher."""
    half_pi = math.pi / 2.0
    half_east = 3.65 / 2.0
    half_north = 3.14 / 2.0
    tank_centres = (
        (-0.685, 0.615), (0.685, 0.615),
        (-0.685, -0.615), (0.685, -0.615),
    )
    specifications = [
        (1, "ROAD_SEGMENT", 0.0, -half_north, 0.0, 3.65, 0.505, 0.02),
        (2, "ROAD_SEGMENT", half_east, 0.0, half_pi, 3.14, 0.555, 0.02),
        (3, "ROAD_SEGMENT", 0.0, half_north, 0.0, 3.65, 0.505, 0.02),
        (4, "ROAD_SEGMENT", -half_east, 0.0, half_pi, 3.14, 0.555, 0.02),
        (5, "ROAD_SEGMENT", 0.0, 0.0, 0.0, 3.65, 0.26, 0.02),
        (6, "ROAD_SEGMENT", 0.0, 0.0, half_pi, 2.20, 0.26, 0.02),
        (7, "OBSTACLE", 0.0, 1.10, 0.0, 0.34, 0.08, 0.08),
        (8, "OBSTACLE", 0.0, -1.10, 0.0, 0.34, 0.08, 0.08),
    ]
    specifications.extend((9 + index, "OBSTACLE", east, north, 0.0,
                           1.11, 0.97, 0.18)
                          for index, (east, north) in enumerate(tank_centres))
    specifications.extend((13 + index, "INSPECTION_REGION", east, north, 0.0,
                           1.19, 1.05, 0.03)
                          for index, (east, north) in enumerate(tank_centres))
    features = [{
        "feature_id": feature_id,
        "type": feature_type,
        "center_enu_m": {"east": east, "north": north, "up": 0.0},
        "heading_rad": heading,
        "length_m": length,
        "width_m": width,
        "height_m": height,
    } for feature_id, feature_type, east, north, heading, length, width, height
        in specifications]
    return [{
        "source_id": 7001,
        "map_id": 1,
        "revision": 2,
        "timestamp_ms": timestamp_ms,
        "feature_count": len(features),
        "received_feature_count": len(features),
        "complete": True,
        "features": features,
    }]


def _validate_environment_maps(maps):
    if not isinstance(maps, list):
        raise ValueError("environment_maps must be an array")
    for map_item in maps:
        if not isinstance(map_item, dict) or not isinstance(map_item.get("features"), list):
            raise ValueError("invalid environment map")
        expected = _integer(map_item.get("feature_count"), "map feature_count")
        received = _integer(map_item.get("received_feature_count"), "map received_feature_count")
        if expected <= 0 or expected > 256 or received < 0 or received > expected:
            raise ValueError("invalid environment map feature counts")
        if map_item.get("complete") is not (received == expected):
            raise ValueError("environment map completeness mismatch")
        if len(map_item["features"]) > received:
            raise ValueError("environment map has excess features")
        feature_ids = set()
        for feature in map_item["features"]:
            if not isinstance(feature, dict) or feature.get("type") not in (
                    "ROAD_SEGMENT", "OBSTACLE", "INSPECTION_REGION"):
                raise ValueError("invalid environment map feature")
            feature_id = _integer(feature.get("feature_id"), "map feature_id")
            if feature_id <= 0 or feature_id in feature_ids:
                raise ValueError("invalid or duplicate environment map feature_id")
            feature_ids.add(feature_id)


def _validate_perception_obstacles(obstacles):
    if not isinstance(obstacles, list):
        raise ValueError("perception_obstacles must be an array")
    keys = set()
    for obstacle in obstacles:
        if not isinstance(obstacle, dict):
            raise ValueError("invalid perception obstacle")
        source_id = _integer(obstacle.get("source_id"), "perception source_id")
        detection_index = _integer(
            obstacle.get("detection_index"), "perception detection_index")
        frame_id = _integer(obstacle.get("frame_id"), "perception frame_id")
        capture = _integer(
            obstacle.get("capture_timestamp_ms"), "perception capture timestamp")
        valid_until = _integer(
            obstacle.get("valid_until_ms"), "perception valid-until timestamp")
        class_id = _integer(obstacle.get("class_id"), "perception class_id")
        confidence = _finite_float(
            obstacle.get("confidence"), "perception confidence")
        radius = _finite_float(obstacle.get("radius_m"), "perception radius")
        center = obstacle.get("center_enu_m")
        if (source_id <= 0 or detection_index < 0 or frame_id <= 0 or
                capture <= 0 or valid_until <= capture or class_id < 0 or
                not 0.0 <= confidence <= 1.0 or radius <= 0.0 or
                not isinstance(center, dict)):
            raise ValueError("invalid perception obstacle")
        for axis in ("east", "north", "up"):
            _finite_float(center.get(axis), "perception center {}".format(axis))
        key = (source_id, detection_index)
        if key in keys:
            raise ValueError("duplicate perception obstacle")
        keys.add(key)


def _validate_trajectory_world_model(model):
    if not isinstance(model, dict) or model.get("version") != 1 or \
            model.get("model") != "RECENT_MOTION_TREND_CA_V1":
        raise ValueError("invalid trajectory world model identity")
    generated = _integer(model.get("generated_at_ms"), "world model generated_at_ms")
    history_window = _integer(model.get("history_window_ms"), "world model history_window_ms")
    horizon = _integer(model.get("horizon_ms"), "world model horizon_ms")
    step = _integer(model.get("step_ms"), "world model step_ms")
    tracks = model.get("tracks")
    if generated <= 0 or history_window <= 0 or horizon < 2000 or horizon > 10000 or \
            step < 20 or step > horizon or horizon % step or not isinstance(tracks, list) or \
            len(tracks) > 16:
        raise ValueError("invalid trajectory world model bounds")
    identifiers = set()
    for track in tracks:
        if not isinstance(track, dict):
            raise ValueError("invalid trajectory world model track")
        uav_id = _integer(track.get("uav_id"), "world model uav_id")
        source_timestamp = _integer(
            track.get("source_timestamp_ms"), "world model source_timestamp_ms")
        sample_count = _integer(
            track.get("history_sample_count"), "world model history_sample_count")
        history_span = _integer(track.get("history_span_ms"), "world model history_span_ms")
        fit_rmse = _finite_float(track.get("fit_rmse_m"), "world model fit_rmse_m")
        points = track.get("points")
        if uav_id <= 0 or uav_id in identifiers or source_timestamp <= 0 or \
                source_timestamp > generated or \
                sample_count < 1 or sample_count > 1024 or history_span < 0 or \
                history_span > history_window or \
                fit_rmse < 0.0 or not isinstance(points, list) or \
                len(points) != horizon // step + 1 or len(points) > 512:
            raise ValueError("invalid trajectory world model track bounds")
        identifiers.add(uav_id)
        for field in ("estimated_velocity_enu_mps",
                      "estimated_acceleration_enu_mps2"):
            vector = track.get(field)
            if not isinstance(vector, dict):
                raise ValueError("invalid trajectory world model vector")
            for axis in ("east", "north", "up"):
                _finite_float(vector.get(axis), "world model {} {}".format(field, axis))
        previous = -1
        for index, point in enumerate(points):
            if not isinstance(point, dict):
                raise ValueError("invalid trajectory world model point")
            offset = _integer(point.get("offset_ms"), "world model point offset_ms")
            position = point.get("position_enu_m")
            if offset != index * step or offset > horizon or offset <= previous or \
                    not isinstance(position, dict):
                raise ValueError("invalid trajectory world model point bounds")
            previous = offset
            for axis in ("east", "north", "up"):
                _finite_float(position.get(axis), "world model point {}".format(axis))
        if points[0].get("offset_ms") != 0 or previous != horizon:
            raise ValueError("trajectory world model grid is incomplete")


def validate_snapshot(snapshot):
    if not isinstance(snapshot, dict):
        raise ValueError("snapshot must be a JSON object")
    required = (
        "schema_version", "timestamp_ms", "data_mode", "uavs", "alerts",
        "system_status", "safety_envelope",
    )
    missing = [field for field in required if field not in snapshot]
    if missing:
        raise ValueError("snapshot missing fields: {}".format(", ".join(missing)))
    if snapshot["schema_version"] != SCHEMA_VERSION:
        raise ValueError("unsupported schema_version")
    if snapshot["data_mode"] not in VALID_DATA_MODES:
        raise ValueError("unsupported data_mode")
    for field in ("uavs", "alerts", "system_status"):
        if not isinstance(snapshot[field], list):
            raise ValueError("{} must be an array".format(field))
    envelope = snapshot["safety_envelope"]
    if not isinstance(envelope, dict) or "configured" not in envelope:
        raise ValueError("invalid safety_envelope")
    if "environment_maps" in snapshot:
        _validate_environment_maps(snapshot["environment_maps"])
    if "perception_obstacles" in snapshot:
        _validate_perception_obstacles(snapshot["perception_obstacles"])
    if "trajectory_world_model" in snapshot:
        _validate_trajectory_world_model(snapshot["trajectory_world_model"])
        if snapshot["trajectory_world_model"]["generated_at_ms"] > \
                snapshot["timestamp_ms"]:
            raise ValueError("trajectory world model is future-dated")


def refresh_live_staleness(snapshot, current_ms, stale_after_ms):
    """Return a copy whose LIVE UAV freshness reflects request time."""
    result = copy.deepcopy(snapshot)
    if result.get("data_mode") != "LIVE":
        return result
    for uav in result.get("uavs", []):
        timestamp = _integer(uav.get("state_timestamp_ms", 0), "state timestamp")
        age = max(0, current_ms - timestamp)
        uav["state_age_ms"] = age
        uav["status"] = "STALE" if timestamp > current_ms or age > stale_after_ms else "ONLINE"
    if "perception_obstacles" in result:
        result["perception_obstacles"] = [
            obstacle for obstacle in result["perception_obstacles"]
            if obstacle.get("capture_timestamp_ms", current_ms + 1) <= current_ms <
               obstacle.get("valid_until_ms", 0)
        ]
    result["timestamp_ms"] = current_ms
    return result


class SnapshotHub(object):
    def __init__(self, stale_after_ms=1000, source_kind="UNSPECIFIED",
                 source_timeout_ms=3000):
        self._condition = threading.Condition()
        self._snapshot = None
        self._generation = 0
        self._source_state = "STARTING"
        self._source_detail = "waiting for first snapshot"
        self._stale_after_ms = stale_after_ms
        self._source_kind = source_kind
        self._source_timeout_ms = source_timeout_ms
        self._session_id = uuid.uuid4().hex
        self._last_publish = None

    def reset_session(self):
        """Begin a new managed experiment; caller first retires old producers."""
        with self._condition:
            self._snapshot = None
            self._generation = 0
            self._session_id = uuid.uuid4().hex
            self._last_publish = None
            self._source_state = "STARTING"
            self._source_detail = "waiting for first snapshot"
            self._condition.notify_all()

    def publish(self, snapshot):
        validate_snapshot(snapshot)
        with self._condition:
            self._snapshot = copy.deepcopy(snapshot)
            self._last_publish = time.monotonic()
            self._generation += 1
            self._source_state = "HEALTHY"
            self._source_detail = "snapshot available"
            self._condition.notify_all()

    def fail(self, detail):
        with self._condition:
            self._source_state = "FAILED"
            self._source_detail = str(detail)
            self._condition.notify_all()

    def stop(self, detail="source stopped"):
        with self._condition:
            if self._source_state != "FAILED":
                self._source_state = "STOPPED"
                self._source_detail = detail
            self._condition.notify_all()

    def snapshot(self):
        with self._condition:
            if self._snapshot is None:
                return None, self._generation
            return self._project_snapshot(), self._generation

    def wait_for_update(self, generation, timeout):
        with self._condition:
            if self._generation == generation:
                self._condition.wait(timeout)
            if self._snapshot is None:
                return None, self._generation
            return self._project_snapshot(), self._generation

    def _source_metadata(self):
        age = (None if self._last_publish is None else
               max(0, int((time.monotonic() - self._last_publish) * 1000)))
        state = self._source_state
        if state == "HEALTHY" and age is not None and age > self._source_timeout_ms:
            state = "STALE"
        return {
            # Operator-declared provenance; not automatic hardware detection.
            "kind": self._source_kind,
            "session_id": self._session_id,
            "generation": self._generation,
            "state": state,
            "last_update_age_ms": age,
            "stale_after_ms": self._stale_after_ms,
        }

    def _project_snapshot(self):
        snapshot = refresh_live_staleness(
            self._snapshot, now_ms(), self._stale_after_ms)
        snapshot["source"] = self._source_metadata()
        return snapshot

    def health(self):
        with self._condition:
            return {
                "status": self._source_metadata()["state"],
                "detail": self._source_detail,
                "has_snapshot": self._snapshot is not None,
                "schema_version": SCHEMA_VERSION,
                "read_only": True,
                "source": self._source_metadata(),
            }


class SourceThread(threading.Thread):
    def __init__(self, hub, interval_ms):
        threading.Thread.__init__(self, daemon=True)
        self.hub = hub
        self.interval_s = interval_ms / 1000.0
        self.stop_event = threading.Event()

    def stop(self):
        self.stop_event.set()


class DemoSource(SourceThread):
    def __init__(self, hub, interval_ms, envelope):
        SourceThread.__init__(self, hub, interval_ms)
        self.envelope = envelope
        self.tick = 0
        self.started_ms = now_ms()

    def make_snapshot(self, tick):
        elapsed_s = tick * self.interval_s
        timestamp = self.started_ms + int(elapsed_s * 1000)
        # Keep the service-discovery demo bounded and continuous. It approaches
        # conflict, separates, and repeats every 20 seconds instead of flying
        # indefinitely out of any useful visualization volume.
        cycle_s = 20.0
        angle = 2.0 * math.pi * (elapsed_s / cycle_s)
        progress = 0.5 - 0.5 * math.cos(angle)
        progress_rate = (math.pi / cycle_s) * math.sin(angle)
        horizontal_travel = 7.6 * progress
        horizontal_speed = 7.6 * progress_rate
        north_travel = 3.0 * progress
        north_speed = 3.0 * progress_rate
        positions = (
            (1, -8.0 + horizontal_travel, 0.0, 5.0,
             horizontal_speed, 0.0, 0.0),
            (2, 8.0 - horizontal_travel, 0.0, 5.0,
             -horizontal_speed, 0.0, 0.0),
            (3, 0.0, -6.0 + north_travel, 7.0,
             0.0, north_speed, 0.0),
        )
        uavs = []
        for uav_id, east, north, up, ve, vn, vu in positions:
            uavs.append({
                "uav_id": uav_id,
                "state_timestamp_ms": timestamp,
                "state_age_ms": 0,
                "status": "ONLINE",
                "position_enu_m": {"east": east, "north": north, "up": up},
                "velocity_enu_mps": {"east": ve, "north": vn, "up": vu},
                "latest_command": None,
                "monitoring": {
                    "planner": "DEMO",
                    "mode": 0,
                    "risk_level": "NONE",
                    "tcpa_s": None,
                    "dcpa_m": None,
                    "min_separation_m": None,
                    "drop_count": 0,
                    "compute_time_ms": 0.0,
                },
            })

        separation = abs(positions[1][1] - positions[0][1])
        alerts = []
        if separation < 6.0:
            risk = "CRITICAL" if separation < 2.0 else "WARNING"
            alerts.append({
                "self_id": 1,
                "peer_id": 2,
                "sequence_number": tick + 1,
                "alert_timestamp_ms": timestamp,
                "active": True,
                "risk_level": risk,
                "tcpa_s": max(0.0, separation / 2.4),
                "dcpa_3d_m": 0.0,
                "horizontal_separation_m": separation,
                "vertical_separation_m": 0.0,
            })
            for uav in uavs[:2]:
                uav["monitoring"]["risk_level"] = risk
                uav["monitoring"]["tcpa_s"] = max(0.0, separation / 2.4)
                uav["monitoring"]["dcpa_m"] = 0.0
                uav["monitoring"]["min_separation_m"] = separation

        return {
            "schema_version": SCHEMA_VERSION,
            "timestamp_ms": timestamp,
            "data_mode": "DEMO",
            "uavs": uavs,
            "alerts": alerts,
            "system_status": [{
                "reporter_id": 9000,
                "sequence_number": tick + 1,
                "timestamp_ms": timestamp,
                "health_level": "HEALTHY",
                "experiment_running": True,
                "communication_healthy": True,
                "active_uav_count": 3,
                "stale_uav_count": 0,
                "dropped_state_count": 0,
                "max_state_age_ms": 0,
                "max_compute_time_ms": 0.0,
            }],
            "safety_envelope": copy.deepcopy(self.envelope),
        }

    def run(self):
        try:
            while not self.stop_event.is_set():
                self.hub.publish(self.make_snapshot(self.tick))
                self.tick += 1
                self.stop_event.wait(self.interval_s)
        except Exception as error:  # pragma: no cover - defensive thread boundary.
            self.hub.fail(error)
        finally:
            self.hub.stop()


def _csv_integer(row, field, lower, upper):
    value = _integer(row[field], field)
    if value < lower or value > upper:
        raise ValueError("{} must be in [{}, {}]".format(field, lower, upper))
    return value


def validate_csv_row(row):
    """Validate every field before playback can publish any row."""
    # JavaScript must be able to represent every millisecond exactly.
    _csv_integer(row, "timestamp_ms", 0, 2 ** 53 - 1)
    _csv_integer(row, "uav_id", 1, 2 ** 32 - 1)
    _csv_integer(row, "state_age_ms", 0, 2 ** 53 - 1)
    _csv_integer(row, "mode", 0, 255)
    conflict = _csv_integer(row, "conflict", 0, 255)
    if conflict not in (0, 1, 2, 255):
        raise ValueError("conflict must be 0, 1, 2 or 255 (UNKNOWN)")
    _csv_integer(row, "drop", -1, 2 ** 53 - 1)
    if not row["planner"].strip():
        raise ValueError("planner must not be empty; use UNKNOWN when unavailable")
    for field in ("pos_east_m", "pos_north_m", "pos_up_m",
                  "vel_east_mps", "vel_north_mps", "vel_up_mps",
                  "target_east_m", "target_north_m", "target_up_m"):
        _finite_float(row[field], field)
    for field in ("tcpa_s", "dcpa_m", "min_separation_m", "compute_time_ms"):
        value = _finite_float(row[field], field)
        if value < 0.0 and value != -1.0:
            raise ValueError("{} must be non-negative or -1 (UNKNOWN)".format(field))


def load_csv_groups(csv_path):
    with open(csv_path, "r", newline="", encoding="utf-8-sig") as csv_file:
        reader = csv.DictReader(csv_file, strict=True)
        try:
            fields = reader.fieldnames or []
            columns = set(fields)
            if len(columns) != len(fields):
                raise ValueError("CSV row 1: duplicate column name")
            missing = sorted(CSV_REQUIRED_COLUMNS - columns)
            if missing:
                raise ValueError("CSV row 1: missing required columns: {}".format(", ".join(missing)))
            groups = {}
            seen = {}
            previous_timestamp = None
            reorder_count = 0
            for row in reader:
                row_number = reader.line_num
                if None in row:
                    raise ValueError("CSV row {}: extra values without a column name".format(row_number))
                absent = [key for key, value in row.items() if value is None]
                if absent:
                    raise ValueError("CSV row {}: missing value for {}".format(row_number, absent[0]))
                try:
                    validate_csv_row(row)
                except ValueError as error:
                    raise ValueError("CSV row {}: {}".format(row_number, error))
                timestamp = _integer(row["timestamp_ms"], "timestamp_ms")
                uav_id = _integer(row["uav_id"], "uav_id")
                identity = (timestamp, uav_id)
                if identity in seen:
                    raise ValueError("CSV row {}: duplicate timestamp_ms/uav_id ({}, {}); first at row {}".format(
                        row_number, timestamp, uav_id, seen[identity]))
                seen[identity] = row_number
                if previous_timestamp is not None and timestamp < previous_timestamp:
                    reorder_count += 1
                previous_timestamp = timestamp
                groups.setdefault(timestamp, []).append(row)
        except csv.Error as error:
            raise ValueError("CSV row {}: malformed CSV: {}".format(reader.line_num, error))
    if not groups:
        raise ValueError("CSV contains no data rows")
    if reorder_count:
        warnings.warn("CSV timestamp_ms moved backwards {} time(s); rows reordered by timestamp_ms for replay".format(
            reorder_count), RuntimeWarning, stacklevel=2)
    return [(timestamp, groups[timestamp]) for timestamp in sorted(groups)]


def _risk_name(value):
    return {0: "NONE", 1: "WARNING", 2: "CRITICAL"}.get(value, "UNKNOWN")


def csv_row_to_uav(row, replay_timestamp, stale_after_ms=1000):
    del replay_timestamp
    state_timestamp = _integer(row["timestamp_ms"], "timestamp_ms")
    state_age = _integer(row["state_age_ms"], "state_age_ms")
    target = {
        "east": _finite_float(row["target_east_m"], "target_east_m"),
        "north": _finite_float(row["target_north_m"], "target_north_m"),
        "up": _finite_float(row["target_up_m"], "target_up_m"),
    }
    if all(value == -999.0 for value in target.values()):
        target = None

    tcpa = _finite_float(row["tcpa_s"], "tcpa_s")
    dcpa = _finite_float(row["dcpa_m"], "dcpa_m")
    min_separation = _finite_float(
        row["min_separation_m"], "min_separation_m")
    drop_count = _integer(row["drop"], "drop")
    compute_time = _finite_float(row["compute_time_ms"], "compute_time_ms")
    return {
        "uav_id": _integer(row["uav_id"], "uav_id"),
        "state_timestamp_ms": state_timestamp,
        "state_age_ms": max(0, state_age),
        "status": "STALE" if state_age > stale_after_ms else "ONLINE",
        "position_enu_m": {
            "east": _finite_float(row["pos_east_m"], "pos_east_m"),
            "north": _finite_float(row["pos_north_m"], "pos_north_m"),
            "up": _finite_float(row["pos_up_m"], "pos_up_m"),
        },
        "velocity_enu_mps": {
            "east": _finite_float(row["vel_east_mps"], "vel_east_mps"),
            "north": _finite_float(row["vel_north_mps"], "vel_north_mps"),
            "up": _finite_float(row["vel_up_mps"], "vel_up_mps"),
        },
        "target_position_enu_m": target,
        "latest_command": None,
        "monitoring": {
            "planner": row["planner"],
            "mode": _integer(row["mode"], "mode"),
            "risk_level": _risk_name(_integer(row["conflict"], "conflict")),
            "tcpa_s": None if tcpa < 0.0 else tcpa,
            "dcpa_m": None if dcpa < 0.0 else dcpa,
            "min_separation_m": (
                None if min_separation < 0.0 else min_separation),
            "drop_count": None if drop_count < 0 else drop_count,
            "compute_time_ms": None if compute_time < 0.0 else compute_time,
        },
    }


class CsvReplaySource(SourceThread):
    def __init__(self, hub, csv_path, interval_ms, speed, loop, envelope,
                 stale_after_ms=1000):
        SourceThread.__init__(self, hub, interval_ms)
        self.groups = load_csv_groups(csv_path)
        self.speed = speed
        self.loop = loop
        self.envelope = envelope
        self.stale_after_ms = stale_after_ms
        self.latest_by_uav = {}

    def make_snapshot(self, group_index):
        timestamp, rows = self.groups[group_index]
        for row in rows:
            uav = csv_row_to_uav(row, timestamp, self.stale_after_ms)
            self.latest_by_uav[uav["uav_id"]] = uav
        return {
            "schema_version": SCHEMA_VERSION,
            "timestamp_ms": timestamp,
            "data_mode": "REPLAY",
            "uavs": [copy.deepcopy(self.latest_by_uav[key])
                     for key in sorted(self.latest_by_uav)],
            # The 20-column monitoring CSV has no peer_id. Do not invent pair
            # alerts; per-UAV risk remains available under monitoring.
            "alerts": [],
            "system_status": [],
            "safety_envelope": copy.deepcopy(self.envelope),
        }

    def run(self):
        try:
            index = 0
            while not self.stop_event.is_set():
                self.hub.publish(self.make_snapshot(index))
                next_index = index + 1
                if next_index >= len(self.groups):
                    if not self.loop:
                        break
                    next_index = 0
                    self.latest_by_uav.clear()
                current_timestamp = self.groups[index][0]
                next_timestamp = self.groups[next_index][0]
                recorded_delay = max(0.0, (next_timestamp - current_timestamp) / 1000.0)
                delay = min(max(recorded_delay / self.speed, self.interval_s), 5.0)
                index = next_index
                self.stop_event.wait(delay)
        except Exception as error:  # pragma: no cover - defensive thread boundary.
            self.hub.fail(error)
        finally:
            self.hub.stop("replay completed")


class LiveFeedSource(SourceThread):
    def __init__(self, hub, command):
        SourceThread.__init__(self, hub, 100)
        self.command = command
        self.process = None
        self._process_condition = threading.Condition()
        self._launch_count = 0
        self._restart_requested = False

    def stop(self):
        SourceThread.stop(self)
        with self._process_condition:
            process = self.process
        if process is not None and process.poll() is None:
            process.terminate()

    def restart_process(self, timeout=8.0):
        """Replace the native feed so its DDS sample/sequence cache is empty."""
        deadline = time.monotonic() + timeout
        with self._process_condition:
            # A managed restart is only requested after a completed/failed
            # patrol session; wait until the currently owned feed is known.
            while self._launch_count == 0 and self.is_alive():
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    raise OSError("DDS feed did not start")
                self._process_condition.wait(remaining)
            if self._launch_count == 0:
                raise OSError("DDS feed is not running")
            target_launch = self._launch_count + 1
            self._restart_requested = True
            process = self.process
        if process is not None and process.poll() is None:
            process.terminate()
        with self._process_condition:
            while self._launch_count < target_launch and self.is_alive():
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    raise OSError("DDS feed restart timed out")
                self._process_condition.wait(remaining)
            if self._launch_count < target_launch:
                raise OSError("DDS feed restart failed")

    def run(self):
        try:
            while not self.stop_event.is_set():
                process = subprocess.Popen(
                    self.command,
                    stdout=subprocess.PIPE,
                    stderr=None,
                    universal_newlines=True,
                    bufsize=1)
                with self._process_condition:
                    self.process = process
                    self._launch_count += 1
                    self._process_condition.notify_all()
                while not self.stop_event.is_set():
                    line = process.stdout.readline()
                    if not line:
                        break
                    line = line.strip()
                    if not line:
                        continue
                    # ZRDDS may print its runtime banner to stdout. Only JSON
                    # objects belong to the feed protocol.
                    if not line.startswith("{"):
                        continue
                    snapshot = json.loads(line)
                    self.hub.publish(snapshot)
                exit_code = process.wait()
                if process.stdout is not None:
                    process.stdout.close()
                with self._process_condition:
                    restarting = self._restart_requested
                    self._restart_requested = False
                    if self.process is process:
                        self.process = None
                    self._process_condition.notify_all()
                if self.stop_event.is_set():
                    break
                if restarting:
                    continue
                if exit_code != 0:
                    self.hub.fail("DDS feed exited with code {}".format(exit_code))
                break
        except Exception as error:
            self.hub.fail(error)
        finally:
            with self._process_condition:
                self.process = None
                self._process_condition.notify_all()
            self.hub.stop("DDS feed stopped")


def _local_origin(origin):
    try:
        parsed = urlsplit(origin or "")
        return (parsed.scheme == "http" and parsed.hostname in ("localhost", "127.0.0.1")
                and parsed.username is None and parsed.password is None
                and not parsed.path and not parsed.query and not parsed.fragment
                and (parsed.port is None or 1 <= parsed.port <= 65535))
    except ValueError:
        return False


def _allowed_origin(origin):
    return origin if _local_origin(origin) else "http://127.0.0.1"


def _websocket_accept(key):
    magic = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
    digest = hashlib.sha1((key + magic).encode("ascii")).digest()
    return base64.b64encode(digest).decode("ascii")


def _websocket_text_frame(text):
    payload = text.encode("utf-8")
    length = len(payload)
    if length < 126:
        header = struct.pack("!BB", 0x81, length)
    elif length <= 0xFFFF:
        header = struct.pack("!BBH", 0x81, 126, length)
    else:
        header = struct.pack("!BBQ", 0x81, 127, length)
    return header + payload


class GatewayRequestHandler(BaseHTTPRequestHandler):
    hub = None
    simulation_control = None
    patrol_control = None
    server_version = "MultiUavVisualizationGateway/1.0"

    def log_message(self, fmt, *args):
        sys.stderr.write("[gateway] {} - {}\n".format(self.address_string(), fmt % args))

    def _cors_headers(self):
        self.send_header("Access-Control-Allow-Origin", _allowed_origin(
            self.headers.get("Origin")))
        self.send_header("Vary", "Origin")
        self.send_header("Access-Control-Allow-Methods",
                         "GET, POST, OPTIONS" if self.simulation_control is not None or self.patrol_control is not None else "GET, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def _send_json(self, status, payload):
        body = json.dumps(payload, separators=(",", ":"), allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self._cors_headers()
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self):
        self.send_response(204)
        self._cors_headers()
        self.end_headers()

    def do_POST(self):
        control = (self.simulation_control if self.path == "/api/v1/simulation" else
                   self.patrol_control if self.path == "/api/v1/patrol" else None)
        if control is not None:
            origin = self.headers.get("Origin")
            # JSON-only + exact loopback Origin validation prevent an unrelated
            # web page from issuing cross-origin simulation commands.
            if origin is not None and not _local_origin(origin):
                self._send_json(403, {"error": "local_origin_required"})
                return
            if self.headers.get("Content-Type", "").split(";", 1)[0].strip().lower() != "application/json":
                self._send_json(415, {"error": "application_json_required"})
                return
            if self.headers.get("Transfer-Encoding"):
                self._send_json(400, {"error": "chunked_requests_not_supported"})
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 4096:
                    raise ValueError("request body must be 1..4096 bytes")
                self.connection.settimeout(3)
                body = self.rfile.read(length)
                if len(body) != length:
                    raise ValueError("incomplete request body")
                request = json.loads(body.decode("utf-8"))
                result = control.command(request)
            except (ValueError, UnicodeError) as error:
                self._send_json(400, {"error": str(error)})
                return
            except RuntimeError as error:
                self._send_json(409, {"error": str(error)})
                return
            except OSError as error:
                self._send_json(503, {"error": str(error)})
                return
            self._send_json(200, result)
            return
        self._reject_mutation()

    def _reject_mutation(self):
        # Drain small rejected request bodies before replying.  On Windows an
        # unread PUT/DELETE body can make the TCP stack reset the connection,
        # hiding the intended HTTP 405 response from urllib clients.
        transfer_encoding = self.headers.get("Transfer-Encoding")
        raw_content_length = self.headers.get("Content-Length")
        if transfer_encoding:
            self.close_connection = True
        elif raw_content_length is not None:
            try:
                content_length = int(raw_content_length)
            except ValueError:
                self.close_connection = True
            else:
                if content_length < 0 or content_length > 4096:
                    self.close_connection = True
                else:
                    remaining = content_length
                    try:
                        self.connection.settimeout(3)
                        while remaining > 0:
                            chunk = self.rfile.read(min(remaining, 4096))
                            if not chunk:
                                self.close_connection = True
                                break
                            remaining -= len(chunk)
                    except OSError:
                        self.close_connection = True
        self._send_json(405, {
            "error": "read_only_gateway",
            "message": "control and mutation endpoints are not available",
        })

    def do_PUT(self):
        self._reject_mutation()

    def do_DELETE(self):
        self._reject_mutation()

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path == "/api/v1/simulation" and self.simulation_control is not None:
            origin = self.headers.get("Origin")
            if origin is not None and not _local_origin(origin):
                self._send_json(403, {"error": "local_origin_required"})
            else:
                self._send_json(200, self.simulation_control.status())
            return
        if path == "/api/v1/patrol" and self.patrol_control is not None:
            origin = self.headers.get("Origin")
            if origin is not None and not _local_origin(origin):
                self._send_json(403, {"error": "local_origin_required"})
            else:
                self._send_json(200, self.patrol_control.status())
            return
        if path == "/api/v1/snapshot":
            snapshot, _ = self.hub.snapshot()
            if snapshot is None:
                self._send_json(503, {
                    "error": "snapshot_unavailable",
                    "health": self.hub.health(),
                })
            else:
                self._send_json(200, snapshot)
            return
        if path == "/api/v1/healthz":
            health = self.hub.health()
            health["read_only"] = self.simulation_control is None and self.patrol_control is None
            status = 200 if health["status"] == "HEALTHY" else 503
            self._send_json(status, health)
            return
        if path == "/ws":
            self._serve_websocket()
            return
        if path == "/":
            self._send_json(200, {
                "service": "multi-uav-visualization-gateway",
                "schema_version": SCHEMA_VERSION,
                "read_only": self.simulation_control is None and self.patrol_control is None,
                "snapshot": "/api/v1/snapshot",
                "health": "/api/v1/healthz",
                "websocket": "/ws",
                "patrol": "/api/v1/patrol" if self.patrol_control is not None else None,
            })
            return
        self._send_json(404, {"error": "not_found"})

    def _serve_websocket(self):
        if self.headers.get("Upgrade", "").lower() != "websocket":
            self._send_json(426, {"error": "websocket_upgrade_required"})
            return
        key = self.headers.get("Sec-WebSocket-Key")
        if not key:
            self._send_json(400, {"error": "missing_websocket_key"})
            return

        self.send_response(101, "Switching Protocols")
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", _websocket_accept(key))
        self.end_headers()

        generation = -1
        try:
            while True:
                snapshot, updated_generation = self.hub.wait_for_update(
                    generation, 1.0)
                if snapshot is None:
                    continue
                body = json.dumps(
                    snapshot, separators=(",", ":"), allow_nan=False)
                self.connection.sendall(_websocket_text_frame(body))
                generation = updated_generation
        except (BrokenPipeError, ConnectionResetError, OSError):
            return


class GatewayHttpServer(socketserver.ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def create_server(host, port, hub, simulation_control=None, patrol_control=None):
    handler = type("BoundGatewayRequestHandler", (GatewayRequestHandler,),
                   {"hub": hub, "simulation_control": simulation_control,
                    "patrol_control": patrol_control})
    return GatewayHttpServer((host, port), handler)


def add_common_source_arguments(parser):
    parser.add_argument("--horizontal-safety-m", type=float)
    parser.add_argument("--vertical-safety-m", type=float)
    parser.add_argument("--interval-ms", type=int, default=100)


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Read-only HTTP/WebSocket gateway for multi-UAV visualization")
    parser.add_argument("--host", default="127.0.0.1",
                        help="listen address (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8765,
                        help="listen port (default: 8765)")
    parser.add_argument("--stale-after-ms", type=int, default=1000)
    parser.add_argument("--once", action="store_true",
                        help="print one normalized snapshot and exit")

    subparsers = parser.add_subparsers(dest="mode")
    demo = subparsers.add_parser("demo", help="deterministic three-UAV demo")
    add_common_source_arguments(demo)

    replay = subparsers.add_parser("csv", help="replay the 20-column monitor CSV")
    replay.add_argument("csv_path")
    replay.add_argument("--speed", type=float, default=1.0)
    replay.add_argument("--loop", action="store_true")
    add_common_source_arguments(replay)

    live = subparsers.add_parser("live", help="consume visualization_dds_feed")
    live.add_argument("--feed-executable", required=True)
    live.add_argument("--domain-id", type=int, default=80)
    live.add_argument("--monitor-id", type=int, default=9001)
    live.add_argument("--source-kind", choices=("simulation", "real", "unspecified"),
                      default="unspecified",
                      help="declare the DDS publishers' origin; not auto-detected")
    add_common_source_arguments(live)

    algorithm = subparsers.add_parser("algorithm", help="manage native C++ DDS software experiments (domain 84)")
    algorithm.add_argument("--node-executable", required=True)
    algorithm.add_argument("--feed-executable", required=True)
    algorithm.add_argument("--log-dir", default=os.path.join(tempfile.gettempdir(), "multi-uav-algorithm-logs"))
    add_common_source_arguments(algorithm)

    patrol = subparsers.add_parser("patrol", help="manage surveyed three-UAV whole-table inspection")
    patrol.add_argument("--feed-executable", required=True)
    patrol.add_argument("--map-executable", required=True)
    patrol.add_argument("--patrol-executable", required=True)
    patrol.add_argument("--domain-id", type=int, default=93)
    patrol.add_argument("--monitor-id", type=int, default=9301)
    patrol.add_argument("--start-delay-ms", type=int, default=8000)
    patrol.add_argument("--log-dir", help="run logs; defaults beside the patrol executable")
    patrol.add_argument("--horizontal-safety-m", type=float, default=0.15)
    patrol.add_argument("--vertical-safety-m", type=float, default=0.15)
    patrol.add_argument("--interval-ms", type=int, default=100)

    args = parser.parse_args(argv)
    if args.mode is None:
        parser.error("a data mode is required: demo, csv, live, algorithm, or patrol")
    if args.host != "127.0.0.1" and args.host != "localhost":
        parser.error("the visualization gateway only permits loopback binding (127.0.0.1 or localhost)")
    if not (1 <= args.port <= 65535):
        parser.error("--port must be in [1, 65535]")
    if args.stale_after_ms <= 0:
        parser.error("--stale-after-ms must be positive")
    if args.interval_ms < 20:
        parser.error("--interval-ms must be at least 20")
    if ((args.horizontal_safety_m is None) !=
            (args.vertical_safety_m is None)):
        parser.error("horizontal and vertical safety values must be supplied together")
    if args.mode == "csv" and args.speed <= 0:
        parser.error("--speed must be positive")
    if args.mode == "live" and args.monitor_id <= 0:
        parser.error("--monitor-id must be positive")
    if args.mode == "live" and not 0 <= args.domain_id <= 230:
        parser.error("--domain-id must be in [0, 230]")
    if args.mode == "algorithm" and (args.once or args.horizontal_safety_m is not None or args.interval_ms != 100):
        parser.error("algorithm uses its fixed comparison configuration; --once/custom safety/interval are unavailable")
    if args.mode == "patrol":
        if args.once:
            parser.error("patrol does not support --once")
        if not 0 <= args.domain_id <= 230:
            parser.error("--domain-id must be in [0, 230]")
        if args.monitor_id <= 0:
            parser.error("--monitor-id must be positive")
        if args.start_delay_ms < 5000:
            parser.error("--start-delay-ms must be at least 5000")
        if args.horizontal_safety_m <= 0 or args.vertical_safety_m <= 0:
            parser.error("patrol safety distances must be positive")
    return args


def make_source(args, hub):
    if args.mode == "algorithm":
        # Also works when tests load gateway.py by an absolute file path.
        import importlib.util
        spec = importlib.util.spec_from_file_location("algorithm_simulation_control",
            os.path.join(os.path.dirname(__file__), "simulation_control.py"))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module.AlgorithmSimulationSource(hub, args.node_executable,
            args.feed_executable, args.log_dir, validate_snapshot)
    if args.mode == "patrol":
        import importlib.util
        spec = importlib.util.spec_from_file_location("managed_patrol_control",
            os.path.join(os.path.dirname(__file__), "patrol_control.py"))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        command = [os.path.abspath(args.feed_executable),
                   "--monitor-id", str(args.monitor_id),
                   "--domain-id", str(args.domain_id),
                   "--interval-ms", str(args.interval_ms),
                   "--stale-after-ms", str(args.stale_after_ms),
                   "--horizontal-safety-m", str(args.horizontal_safety_m),
                   "--vertical-safety-m", str(args.vertical_safety_m)]
        source = LiveFeedSource(hub, command)
        patrol_log_dir = args.log_dir or os.path.join(
            os.path.dirname(os.path.abspath(args.patrol_executable)),
            "sand-table-patrol-managed")
        source.patrol_control = module.ManagedPatrolControl(
            hub, args.map_executable, args.patrol_executable, args.domain_id,
            patrol_log_dir, args.start_delay_ms, source.restart_process)
        return source
    envelope = safety_envelope(
        args.horizontal_safety_m,
        args.vertical_safety_m,
        "gateway CLI" if args.horizontal_safety_m is not None else "NOT_CONFIGURED")
    if args.mode == "demo":
        return DemoSource(hub, args.interval_ms, envelope)
    if args.mode == "csv":
        return CsvReplaySource(
            hub, args.csv_path, args.interval_ms, args.speed, args.loop,
            envelope, args.stale_after_ms)

    command = [
        os.path.abspath(args.feed_executable),
        "--monitor-id", str(args.monitor_id),
        "--domain-id", str(args.domain_id),
        "--interval-ms", str(args.interval_ms),
        "--stale-after-ms", str(args.stale_after_ms),
    ]
    if args.horizontal_safety_m is not None:
        command.extend((
            "--horizontal-safety-m", str(args.horizontal_safety_m),
            "--vertical-safety-m", str(args.vertical_safety_m),
        ))
    return LiveFeedSource(hub, command)


def main(argv=None):
    args = parse_args(argv)
    source_kind = ("SIMULATION" if args.mode in ("algorithm", "patrol") else args.source_kind.upper() if args.mode == "live" else
                   "REPLAY" if args.mode == "csv" else "DEMO")
    hub = SnapshotHub(300 if args.mode == "algorithm" else args.stale_after_ms, source_kind,
                      max(3000, args.interval_ms * 3))
    try:
        source = make_source(args, hub)
    except (OSError, ValueError) as error:
        print("[gateway] {}".format(error), file=sys.stderr)
        return 2

    if args.once:
        try:
            if isinstance(source, DemoSource):
                snapshot = source.make_snapshot(0)
            elif isinstance(source, CsvReplaySource):
                snapshot = source.make_snapshot(0)
            else:
                print("[gateway] --once is available for demo and csv modes",
                      file=sys.stderr)
                return 2
            hub.publish(snapshot)
            snapshot, _ = hub.snapshot()
            print(json.dumps(snapshot, separators=(",", ":"), allow_nan=False))
            return 0
        except (OSError, ValueError) as error:
            print("[gateway] {}".format(error), file=sys.stderr)
            return 2

    try:
        server = create_server(args.host, args.port, hub,
            getattr(source, "simulation_control", None),
            getattr(source, "patrol_control", None))
    except OSError as error:
        print("[gateway] cannot bind server: {}".format(error), file=sys.stderr)
        source.stop()
        return 2
    source.start()
    patrol_control = getattr(source, "patrol_control", None)
    if patrol_control is not None:
        try:
            patrol_control.start(auto_start=True)
        except (OSError, RuntimeError, ValueError) as error:
            print("[gateway] patrol auto-start failed: {}".format(error), file=sys.stderr)
    print("[gateway] {} mode on http://{}:{}".format(
        args.mode, args.host, args.port))

    def request_shutdown(signum, frame):
        del signum, frame
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, request_shutdown)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, request_shutdown)

    try:
        server.serve_forever(poll_interval=0.2)
    finally:
        server.server_close()
        if patrol_control is not None:
            patrol_control.stop()
        source.stop()
        source.join(timeout=5.0)
    return 0


if __name__ == "__main__":
    sys.exit(main())
