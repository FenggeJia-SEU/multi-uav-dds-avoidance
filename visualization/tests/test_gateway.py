import csv
import importlib.util
import json
import os
import socket
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock
import urllib.error
import urllib.request


GATEWAY_PATH = os.path.abspath(os.path.join(
    os.path.dirname(__file__), os.pardir, "gateway.py"))
SPEC = importlib.util.spec_from_file_location("visualization_gateway", GATEWAY_PATH)
gateway = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(gateway)


class VisualizationGatewayTests(unittest.TestCase):
    def test_live_feed_restart_replaces_native_process_cache(self):
        source = gateway.LiveFeedSource(gateway.SnapshotHub(), [
            sys.executable, "-u", "-c",
            "import time; print('feed-ready', flush=True); time.sleep(30)",
        ])
        source.start()
        try:
            deadline = time.monotonic() + 3.0
            while source.process is None and time.monotonic() < deadline:
                time.sleep(0.01)
            self.assertIsNotNone(source.process)
            first_pid = source.process.pid
            source.restart_process(timeout=3.0)
            self.assertIsNotNone(source.process)
            self.assertNotEqual(first_pid, source.process.pid)
            self.assertGreaterEqual(source._launch_count, 2)
        finally:
            source.stop()
            source.join(timeout=3.0)
        self.assertFalse(source.is_alive())

    def test_source_metadata_declares_origin_and_identifies_each_gateway_session(self):
        first = gateway.SnapshotHub(source_kind="REAL")
        second = gateway.SnapshotHub(source_kind="SIMULATION")
        snapshot = self.make_demo()
        snapshot["data_mode"] = "LIVE"
        first.publish(snapshot)
        second.publish(snapshot)
        result, _ = first.snapshot()
        other, _ = second.snapshot()
        self.assertEqual("REAL", result["source"]["kind"])
        self.assertEqual("SIMULATION", other["source"]["kind"])
        self.assertNotEqual(result["source"]["session_id"], other["source"]["session_id"])
        self.assertEqual(1, result["source"]["generation"])
        self.assertNotIn("source", snapshot)

    def test_gateway_heartbeat_does_not_refresh_upstream_health_or_generation(self):
        hub = gateway.SnapshotHub(source_kind="REAL", source_timeout_ms=3000)
        with mock.patch.object(gateway.time, "monotonic", return_value=10.0):
            hub.publish(self.make_demo())
        with mock.patch.object(gateway.time, "monotonic", return_value=14.0):
            snapshot, generation = hub.snapshot()
            self.assertEqual("STALE", snapshot["source"]["state"])
            self.assertEqual(4000, snapshot["source"]["last_update_age_ms"])
            self.assertEqual("STALE", hub.health()["status"])
            self.assertEqual(1, generation)
            self.assertEqual(1, snapshot["source"]["generation"])
            hub.publish(self.make_demo())
            self.assertEqual("HEALTHY", hub.health()["status"])

    def test_feed_failure_and_replay_completion_remain_visible_in_snapshot(self):
        hub = gateway.SnapshotHub(source_kind="REAL")
        hub.publish(self.make_demo())
        hub.fail("feed exited")
        hub.stop()
        self.assertEqual("FAILED", hub.snapshot()[0]["source"]["state"])
        replay = gateway.SnapshotHub(source_kind="REPLAY")
        snapshot = self.make_demo()
        snapshot["data_mode"] = "REPLAY"
        replay.publish(snapshot)
        replay.stop("replay completed")
        self.assertEqual("STOPPED", replay.snapshot()[0]["source"]["state"])
        self.assertEqual(snapshot["timestamp_ms"], replay.snapshot()[0]["timestamp_ms"])

    def test_live_source_cli_is_explicit_and_old_cli_remains_unspecified(self):
        self.assertEqual("real", gateway.parse_args([
            "live", "--feed-executable", "feed", "--source-kind", "real"]).source_kind)
        self.assertEqual("unspecified", gateway.parse_args([
            "live", "--feed-executable", "feed"]).source_kind)

    def test_health_endpoint_reports_a_stalled_upstream_even_with_cached_snapshot(self):
        hub = gateway.SnapshotHub(source_kind="REAL")
        with mock.patch.object(gateway.time, "monotonic", return_value=0.0):
            hub.publish(self.make_demo())
        server = gateway.create_server("127.0.0.1", 0, hub)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            with mock.patch.object(gateway.time, "monotonic", return_value=4.0):
                with self.assertRaises(urllib.error.HTTPError) as raised:
                    urllib.request.urlopen("http://127.0.0.1:{}/api/v1/healthz".format(server.server_port))
                self.assertEqual(503, raised.exception.code)
                self.assertEqual("STALE", json.loads(raised.exception.read())["status"])
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2.0)

    def test_dds_domain_is_validated_and_forwarded_without_changing_default(self):
        default = gateway.parse_args(["live", "--feed-executable", "feed"])
        self.assertEqual(80, default.domain_id)
        args = gateway.parse_args(["live", "--feed-executable", "feed", "--domain-id", "81"])
        source = gateway.make_source(args, gateway.SnapshotHub())
        index = source.command.index("--domain-id")
        self.assertEqual("81", source.command[index + 1])
        for domain in ("-1", "231", "1.5"):
            with self.assertRaises(SystemExit):
                gateway.parse_args(["live", "--feed-executable", "feed", "--domain-id", domain])

    def test_cached_gateway_frames_preserve_dds_observation_clock_and_counters(self):
        snapshot = self.make_demo()
        snapshot["data_mode"] = "LIVE"
        snapshot["dds"] = {"available": True, "domain_id": 81, "observer_id": 9001,
                           "observed_at_ms": 1000, "observer_uptime_ms": 100,
                           "topics": [{"name": "UAV_STATE", "samples_total": 7}],
                           "events": [{"id": 1, "kind": "DEADLINE_MISSED"}]}
        hub = gateway.SnapshotHub(source_kind="SIMULATION")
        with mock.patch.object(gateway.time, "monotonic", return_value=10.0):
            hub.publish(snapshot)
        with mock.patch.object(gateway.time, "monotonic", return_value=15.0):
            result, _ = hub.snapshot()
        self.assertEqual(snapshot["dds"], result["dds"])
        self.assertEqual("STALE", result["source"]["state"])
        self.assertEqual(5000, result["source"]["last_update_age_ms"])
        result["dds"]["topics"][0]["samples_total"] = 100
        self.assertEqual(7, hub.snapshot()[0]["dds"]["topics"][0]["samples_total"])

    def make_demo(self):
        # Protocol fixture only. Production no longer has a synthetic source.
        timestamp = 1000
        return {
            "schema_version": "1.0", "timestamp_ms": timestamp,
            "data_mode": "DEMO", "alerts": [],
            "uavs": [{
                "uav_id": uav_id, "state_timestamp_ms": timestamp,
                "state_age_ms": 0, "status": "ONLINE",
                "position_enu_m": {"east": float(uav_id), "north": 0.0,
                                   "up": 1.0},
                "velocity_enu_mps": {"east": 0.0, "north": 0.0,
                                      "up": 0.0},
                "latest_command": None,
            } for uav_id in (1, 2, 3)],
            "system_status": [{
                "reporter_id": 9000, "sequence_number": 1,
                "timestamp_ms": timestamp, "health_level": "HEALTHY",
                "experiment_running": True, "communication_healthy": True,
                "active_uav_count": 3, "stale_uav_count": 0,
                "dropped_state_count": 0, "max_state_age_ms": 0,
                "max_compute_time_ms": 0.0,
            }],
            "safety_envelope": gateway.safety_envelope(),
        }

    def test_demo_snapshot_has_frozen_contract_without_invented_safety(self):
        snapshot = self.make_demo()
        gateway.validate_snapshot(snapshot)
        self.assertEqual("1.0", snapshot["schema_version"])
        self.assertEqual("DEMO", snapshot["data_mode"])
        self.assertEqual([1, 2, 3], [uav["uav_id"] for uav in snapshot["uavs"]])
        self.assertFalse(snapshot["safety_envelope"]["configured"])
        self.assertIsNone(snapshot["safety_envelope"]["horizontal_m"])
        self.assertNotIn("environment_maps", snapshot)

    def test_surveyed_map_keeps_tank_dimensions_and_two_endpoint_closures(self):
        map_item = gateway.default_environment_maps(123)[0]
        self.assertEqual(16, map_item["feature_count"])
        by_id = {feature["feature_id"]: feature for feature in map_item["features"]}
        self.assertEqual((3.65, 0.26), (by_id[5]["length_m"], by_id[5]["width_m"]))
        self.assertEqual((2.20, 0.26), (by_id[6]["length_m"], by_id[6]["width_m"]))
        self.assertEqual((1.11, 0.97), (by_id[9]["length_m"], by_id[9]["width_m"]))
        self.assertEqual({-1.10, 1.10}, {by_id[7]["center_enu_m"]["north"],
                                        by_id[8]["center_enu_m"]["north"]})

    def test_environment_map_rejects_incomplete_claim_and_duplicate_features(self):
        snapshot = self.make_demo()
        snapshot["environment_maps"] = gateway.default_environment_maps(
            snapshot["timestamp_ms"])
        snapshot["environment_maps"][0]["complete"] = False
        with self.assertRaisesRegex(ValueError, "completeness"):
            gateway.validate_snapshot(snapshot)
        snapshot = self.make_demo()
        snapshot["environment_maps"] = gateway.default_environment_maps(
            snapshot["timestamp_ms"])
        snapshot["environment_maps"][0]["features"][1]["feature_id"] = 1
        with self.assertRaisesRegex(ValueError, "duplicate"):
            gateway.validate_snapshot(snapshot)

    def test_perception_obstacle_contract_is_optional_and_strict(self):
        snapshot = self.make_demo()
        snapshot["perception_obstacles"] = [{
            "source_id": 1, "detection_index": 0, "frame_id": 4,
            "capture_timestamp_ms": 1000, "valid_until_ms": 1600,
            "class_id": 1, "confidence": 0.9,
            "center_enu_m": {"east": 1.0, "north": 2.0, "up": 0.0},
            "radius_m": 0.06,
        }]
        gateway.validate_snapshot(snapshot)
        snapshot["perception_obstacles"][0]["radius_m"] = 0.0
        with self.assertRaisesRegex(ValueError, "invalid perception obstacle"):
            gateway.validate_snapshot(snapshot)

    def test_trajectory_world_model_contract_is_optional_and_strict(self):
        snapshot = self.make_demo()
        snapshot["trajectory_world_model"] = {
            "version": 1, "model": "RECENT_MOTION_TREND_CA_V1",
            "generated_at_ms": 1000, "history_window_ms": 3000,
            "horizon_ms": 2000, "step_ms": 1000,
            "tracks": [{"uav_id": 1, "source_timestamp_ms": 1000,
                        "history_sample_count": 3, "history_span_ms": 200,
                        "estimated_velocity_enu_mps": {"east": 1.0, "north": 0.0, "up": 0.0},
                        "estimated_acceleration_enu_mps2": {"east": 0.0, "north": 0.0, "up": 0.0},
                        "fit_rmse_m": 0.01,
                        "points": [{"offset_ms": offset,
                                    "position_enu_m": {"east": offset / 1000.0, "north": 0.0, "up": 5.0}}
                                   for offset in (0, 1000, 2000)]}],
        }
        gateway.validate_snapshot(snapshot)
        snapshot["trajectory_world_model"]["tracks"][0]["points"].pop()
        with self.assertRaisesRegex(ValueError, "track bounds"):
            gateway.validate_snapshot(snapshot)

    def test_synthetic_demo_cli_is_removed(self):
        with self.assertRaises(SystemExit):
            gateway.parse_args(["demo"])

    def test_websocket_handshake_matches_rfc_example(self):
        self.assertEqual(
            "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=",
            gateway._websocket_accept("dGhlIHNhbXBsZSBub25jZQ=="))
        frame = gateway._websocket_text_frame("ok")
        self.assertEqual(b"\x81\x02ok", frame)

    def test_live_snapshot_is_marked_stale_at_request_time(self):
        snapshot = self.make_demo()
        snapshot["data_mode"] = "LIVE"
        snapshot["uavs"][0]["state_timestamp_ms"] = 1000
        refreshed = gateway.refresh_live_staleness(snapshot, 1301, 300)
        self.assertEqual("STALE", refreshed["uavs"][0]["status"])
        self.assertEqual(301, refreshed["uavs"][0]["state_age_ms"])
        self.assertEqual("ONLINE", snapshot["uavs"][0]["status"])

    def test_live_refresh_removes_expired_perception_obstacles(self):
        snapshot = self.make_demo()
        snapshot["data_mode"] = "LIVE"
        snapshot["perception_obstacles"] = [{
            "source_id": 1, "detection_index": 0, "frame_id": 4,
            "capture_timestamp_ms": 1000, "valid_until_ms": 1300,
            "class_id": 1, "confidence": 0.9,
            "center_enu_m": {"east": 1.0, "north": 2.0, "up": 0.0},
            "radius_m": 0.06,
        }]
        self.assertEqual(1, len(gateway.refresh_live_staleness(
            snapshot, 1299, 300)["perception_obstacles"]))
        self.assertEqual([], gateway.refresh_live_staleness(
            snapshot, 1300, 300)["perception_obstacles"])

    def test_csv_requires_the_monitoring_contract_and_preserves_unknowns(self):
        row = {column: "0" for column in gateway.CSV_REQUIRED_COLUMNS}
        row.update({
            "timestamp_ms": "1000", "uav_id": "3",
            "pos_east_m": "1.5", "pos_north_m": "2", "pos_up_m": "3",
            "vel_east_mps": "0.1", "vel_north_mps": "0.2",
            "vel_up_mps": "0.3", "target_east_m": "-999",
            "target_north_m": "-999", "target_up_m": "-999",
            "planner": "UNKNOWN", "mode": "255", "conflict": "255",
            "tcpa_s": "-1", "dcpa_m": "-1", "min_separation_m": "-1",
            "state_age_ms": "301", "drop": "-1", "compute_time_ms": "-1",
        })
        handle, path = tempfile.mkstemp(suffix=".csv")
        os.close(handle)
        try:
            with open(path, "w", newline="", encoding="utf-8") as csv_file:
                writer = csv.DictWriter(csv_file, fieldnames=sorted(row))
                writer.writeheader()
                writer.writerow(row)
            hub = gateway.SnapshotHub(stale_after_ms=300)
            source = gateway.CsvReplaySource(
                hub, path, 100, 1.0, False,
                gateway.safety_envelope(), stale_after_ms=300)
            snapshot = source.make_snapshot(0)
            self.assertEqual("REPLAY", snapshot["data_mode"])
            self.assertEqual("STALE", snapshot["uavs"][0]["status"])
            self.assertEqual("UNKNOWN",
                             snapshot["uavs"][0]["monitoring"]["risk_level"])
            self.assertIsNone(snapshot["uavs"][0]["target_position_enu_m"])
            self.assertIsNone(snapshot["uavs"][0]["monitoring"]["tcpa_s"])
            self.assertIsNone(snapshot["uavs"][0]["monitoring"]["drop_count"])
            self.assertEqual([], snapshot["alerts"])
        finally:
            os.unlink(path)

    def test_http_snapshot_and_read_only_policy(self):
        hub = gateway.SnapshotHub(stale_after_ms=300)
        hub.publish(self.make_demo())
        server = gateway.create_server("127.0.0.1", 0, hub)
        thread = threading.Thread(target=server.serve_forever)
        thread.daemon = True
        thread.start()
        base_url = "http://127.0.0.1:{}".format(server.server_address[1])
        try:
            with urllib.request.urlopen(base_url + "/api/v1/snapshot") as response:
                payload = json.loads(response.read().decode("utf-8"))
                self.assertEqual("1.0", payload["schema_version"])
                self.assertEqual(200, response.status)

            request = urllib.request.Request(
                base_url + "/api/v1/snapshot", data=b"{}", method="POST")
            with self.assertRaises(urllib.error.HTTPError) as raised:
                urllib.request.urlopen(request)
            self.assertEqual(405, raised.exception.code)
            body = json.loads(raised.exception.read().decode("utf-8"))
            self.assertEqual("read_only_gateway", body["error"])
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2.0)

    def test_patrol_endpoint_is_opt_in_and_keeps_domain_out_of_http_body(self):
        class Control(object):
            def __init__(self):
                self.request = None

            def status(self):
                return {"protocol": "sand-table-patrol/1", "phase": "RUNNING"}

            def command(self, request):
                self.request = request
                return self.status()

        hub = gateway.SnapshotHub(stale_after_ms=300)
        hub.publish(self.make_demo())
        control = Control()
        server = gateway.create_server("127.0.0.1", 0, hub,
                                       patrol_control=control)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        base_url = "http://127.0.0.1:{}".format(server.server_port)
        try:
            request = urllib.request.Request(
                base_url + "/api/v1/patrol", data=b'{"action":"start"}',
                method="POST", headers={"Content-Type": "application/json",
                                         "Origin": "http://127.0.0.1:4173"})
            with urllib.request.urlopen(request) as response:
                self.assertEqual("RUNNING", json.loads(response.read())["phase"])
            self.assertEqual({"action": "start"}, control.request)

            forbidden = urllib.request.Request(
                base_url + "/api/v1/patrol", data=b'{"action":"start"}',
                method="POST", headers={"Content-Type": "application/json",
                                         "Origin": "https://example.invalid"})
            with self.assertRaises(urllib.error.HTTPError) as raised:
                urllib.request.urlopen(forbidden)
            self.assertEqual(403, raised.exception.code)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2.0)

    def test_websocket_endpoint_performs_upgrade_and_sends_snapshot(self):
        hub = gateway.SnapshotHub(stale_after_ms=300)
        hub.publish(self.make_demo())
        server = gateway.create_server("127.0.0.1", 0, hub)
        thread = threading.Thread(target=server.serve_forever)
        thread.daemon = True
        thread.start()
        connection = socket.create_connection(server.server_address, timeout=2.0)
        try:
            request = (
                "GET /ws HTTP/1.1\r\n"
                "Host: 127.0.0.1\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                "Sec-WebSocket-Version: 13\r\n"
                "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n"
            )
            connection.sendall(request.encode("ascii"))
            response = connection.recv(8192)
            self.assertIn(b"101 Switching Protocols", response)
            self.assertIn(b"s3pPLMBiTxaQ9kYGzzhZRbK+xOo=", response)

            # The first recv can contain only headers or headers plus a frame.
            while b"\"schema_version\":\"1.0\"" not in response:
                response += connection.recv(8192)
            self.assertIn(b"\"data_mode\":\"DEMO\"", response)
        finally:
            connection.close()
            server.shutdown()
            server.server_close()
            thread.join(timeout=2.0)


if __name__ == "__main__":
    unittest.main()
