import csv
import importlib.util
import json
import os
import socket
import tempfile
import threading
import unittest
import urllib.error
import urllib.request


GATEWAY_PATH = os.path.abspath(os.path.join(
    os.path.dirname(__file__), os.pardir, "gateway.py"))
SPEC = importlib.util.spec_from_file_location("visualization_gateway", GATEWAY_PATH)
gateway = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(gateway)


class VisualizationGatewayTests(unittest.TestCase):
    def make_demo(self):
        hub = gateway.SnapshotHub(stale_after_ms=300)
        source = gateway.DemoSource(
            hub, interval_ms=100,
            envelope=gateway.safety_envelope())
        source.started_ms = 1000
        return source.make_snapshot(0)

    def test_demo_snapshot_has_frozen_contract_without_invented_safety(self):
        snapshot = self.make_demo()
        gateway.validate_snapshot(snapshot)
        self.assertEqual("1.0", snapshot["schema_version"])
        self.assertEqual("DEMO", snapshot["data_mode"])
        self.assertEqual([1, 2, 3], [uav["uav_id"] for uav in snapshot["uavs"]])
        self.assertFalse(snapshot["safety_envelope"]["configured"])
        self.assertIsNone(snapshot["safety_envelope"]["horizontal_m"])

    def test_demo_positions_remain_bounded_and_repeat(self):
        hub = gateway.SnapshotHub(stale_after_ms=300)
        source = gateway.DemoSource(
            hub, interval_ms=100,
            envelope=gateway.safety_envelope())
        start = source.make_snapshot(0)
        repeated = source.make_snapshot(200)
        far_future = source.make_snapshot(200000)
        self.assertEqual(
            [uav["position_enu_m"] for uav in start["uavs"]],
            [uav["position_enu_m"] for uav in repeated["uavs"]])
        for uav in far_future["uavs"]:
            self.assertLessEqual(abs(uav["position_enu_m"]["east"]), 8.0)
            self.assertLessEqual(abs(uav["position_enu_m"]["north"]), 6.0)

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
