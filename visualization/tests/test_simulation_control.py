"""Portable contract/process tests. Fakes are never presented as DDS validation."""
import copy
import importlib.util
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import tempfile
import threading
import unittest
from unittest import mock
import urllib.request
import urllib.error

ROOT = Path(__file__).resolve().parents[1]
def module(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    value = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(value)
    return value
sim = module("sim_control_test", ROOT / "simulation_control.py")
gateway = module("sim_gateway_test", ROOT / "gateway.py")

def metadata():
    return json.loads((ROOT / "tests/fixtures/algorithm-controller.json").read_text())

class SimulationControlTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.hub = gateway.SnapshotHub(source_kind="SIMULATION", stale_after_ms=300)
        executable = Path(self.temp.name) / "node.exe"
        executable.touch()
        with mock.patch.object(sim.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, json.dumps({"protocol": sim.PROTOCOL, "transport": "ZRDDS"}))):
            self.source = sim.AlgorithmSimulationSource(self.hub, str(executable), str(executable), self.temp.name, gateway.validate_snapshot)
        self.addCleanup(self.source.stop)

    def test_rejects_mock_or_malformed_capability(self):
        for output in ('{"protocol":"algorithm-simulation/1","transport":"MOCK"}', '[]', 'bad'):
            with mock.patch.object(sim.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, output)):
                with self.assertRaises(ValueError):
                    sim.AlgorithmSimulationSource(self.hub, self.source.node_executable, self.source.feed_executable, self.temp.name, gateway.validate_snapshot)

    def test_metadata_is_finite_and_configuration_is_fixed(self):
        sim.validate_metadata(metadata(), "head-on", "orca")
        for key, value in (("planner", "none"), ("config_id", "tuned"), ("vehicles", []), ("duration_ms", 120000)):
            item = metadata(); item[key] = value
            with self.assertRaises(ValueError): sim.validate_metadata(item, "head-on", "orca")
        for key, value in (("minimum_separation_m", float("nan")), ("collision_pairs", True), ("state_samples", 1.5)):
            item = metadata(); item["metrics"][key] = value
            with self.assertRaises(ValueError): sim.validate_metadata(item, "head-on", "orca")

    def test_invalid_request_does_not_stop_existing_run(self):
        with mock.patch.object(self.source, "_end_run") as stop:
            for request in ({"action": "start", "scenario": "head-on", "planner": "orca", "domain_id": 80}, {"action": "start", "scenario": [], "planner": "orca"}, {"action": "stop", "exe": "arbitrary"}, None):
                with self.assertRaises(ValueError): self.source.command(request)
            stop.assert_not_called()

    def test_new_run_resets_session_and_only_spawns_allowlisted_roles(self):
        self.hub.publish(self.source._empty_snapshot()); previous = self.hub.snapshot()[0]["source"]["session_id"]
        with mock.patch.object(self.source, "_spawn") as spawn:
            self.source.command({"action": "start", "scenario": "convergence", "planner": "none"})
            self.assertEqual(5, spawn.call_count)
            for call in spawn.call_args_list:
                args = call.args[1]; self.assertEqual("84", args[args.index("--domain-id")+1])
            now = self.hub.snapshot()[0]
            self.assertNotEqual(previous, now["source"]["session_id"]); self.assertEqual([], now["uavs"])

    def test_failed_start_cleans_up_and_remains_visible(self):
        with mock.patch.object(self.source, "_spawn", side_effect=OSError("denied")):
            with self.assertRaisesRegex(ValueError, "denied"):
                self.source.command({"action": "start", "scenario": "head-on", "planner": "orca"})
        self.assertEqual("FAILED", self.source.status()["phase"])
        self.assertEqual("FAILED", self.hub.snapshot()[0]["source"]["state"])
        self.assertIsNone(self.source._epoch)

    def test_late_controller_output_cannot_contaminate_new_session(self):
        self.source._epoch = "new"
        process = mock.Mock(stdout=io.StringIO(json.dumps(metadata())+"\n"))
        self.source._read(process, "controller", "old", io.StringIO())
        self.assertIsNone(self.source.status()["current"])

    def test_only_feed_positions_reach_browser_and_metadata_only_adds_goals(self):
        self.source._scenario = "head-on"; self.source._epoch = "run"
        self.source._current = dict(metadata(), run_id="run", transport="ZRDDS", domain_id=84)
        item = gateway.DemoSource(self.hub, 100, gateway.safety_envelope()).make_snapshot(0)
        item["data_mode"] = "LIVE"
        item["uavs"][0]["uav_id"] = 64001
        expected = copy.deepcopy(item["uavs"][0]["position_enu_m"])
        item["uavs"].append(dict(item["uavs"][0], uav_id=1))
        self.source._publish_feed(item)
        result = self.hub.snapshot()[0]
        self.assertEqual([64001], [u["uav_id"] for u in result["uavs"]])
        self.assertEqual(expected, result["uavs"][0]["position_enu_m"])
        self.assertEqual(metadata()["vehicles"][0]["goal_enu_m"], result["uavs"][0]["target_position_enu_m"])

    def test_stop_terminates_only_owned_process_and_bounds_results(self):
        process = mock.Mock(); process.poll.return_value = None
        work = tempfile.mkdtemp(dir=self.temp.name)
        (Path(work)/"zrddslicence.lic").write_text("temporary test licence")
        log = io.StringIO()
        self.source._epoch = "run"
        self.source._phase = "RUNNING"
        self.source._current = dict(metadata(), run_id="run")
        self.source._processes = [("owned", process, log, work, self.temp.name)]
        self.source.command({"action": "stop"})
        process.terminate.assert_called_once(); process.wait.assert_called_once_with(timeout=1)
        self.assertFalse(os.path.exists(work)); self.assertTrue(log.closed)
        self.assertEqual("STOPPED", self.source.status()["results"][0]["phase"])
        for i in range(25):
            self.source._current = dict(metadata(), run_id=str(i)); self.source._remember()
        self.assertEqual(20, len(self.source.status()["results"]))

    def test_failed_process_cleanup_retains_ownership_and_blocks_restart(self):
        process = mock.Mock(); process.poll.return_value = None
        process.wait.side_effect = subprocess.TimeoutExpired("owned", 1)
        process.kill.side_effect = OSError("denied")
        work = tempfile.mkdtemp(dir=self.temp.name)
        log = io.StringIO()
        self.source._epoch = "run"
        self.source._processes = [("owned", process, log, work, self.temp.name)]
        with mock.patch.object(self.source, "_start_run") as start:
            with self.assertRaises(sim.SimulationBusyError):
                self.source.command({"action": "start", "scenario": "head-on", "planner": "orca"})
            start.assert_not_called()
        self.assertEqual(1, len(self.source._processes)); self.assertFalse(log.closed)
        self.assertEqual("FAILED", self.source.status()["phase"])
        process.wait.side_effect = None; process.poll.return_value = 0
        self.source.stop()
        self.assertTrue(log.closed)

    def test_actual_owned_child_is_reaped(self):
        self.source._epoch = "child-test"
        self.source._spawn("worker", [sys.executable, "-c", "import time; time.sleep(30)"],
                           self.temp.name, "child-test", None)
        process = self.source._processes[0][1]
        self.assertIsNone(process.poll())
        self.source.command({"action": "stop"})
        self.assertIsNotNone(process.poll())
        self.assertEqual([], self.source._processes)

    def test_completed_run_auto_stops_without_losing_result(self):
        self.source._epoch = "run"
        self.source._phase = "COMPLETED"
        self.source._current = dict(metadata(), run_id="run")
        self.source._last_snapshot = self.source._empty_snapshot()
        self.source._started_at = time.monotonic()
        self.source._finished_at = time.monotonic()-3
        self.source.start()
        deadline = time.monotonic()+3
        while self.source._epoch is not None and time.monotonic() < deadline:
            threading.Event().wait(0.02)
        self.source.stop(); self.source.join(2)
        self.assertIsNone(self.source._epoch)
        self.assertEqual("COMPLETED", self.source.status()["results"][0]["phase"])
        self.assertEqual("STOPPED", self.hub.snapshot()[0]["source"]["state"])

    def test_busy_operation_does_not_start_another_run(self):
        self.source._operation.acquire()
        try:
            with self.assertRaises(sim.SimulationBusyError):
                self.source.command({"action": "start", "scenario": "head-on", "planner": "orca"})
        finally: self.source._operation.release()

    def test_http_capability_and_origin_guard(self):
        manager = mock.Mock(); manager.status.return_value = {"phase": "IDLE"}; manager.command.return_value = {"phase": "WAITING"}
        server = gateway.create_server("127.0.0.1", 0, self.hub, manager)
        thread = threading.Thread(target=server.serve_forever, daemon=True); thread.start()
        def request(method, origin, body=b'{"action":"stop"}'):
            req = urllib.request.Request("http://127.0.0.1:{}/api/v1/simulation".format(server.server_port), method=method, data=body if method != "GET" else None,
                                         headers={"Content-Type": "application/json", "Origin": origin})
            try:
                with urllib.request.urlopen(req, timeout=3) as response: return response.status
            except urllib.error.HTTPError as error: return error.code
        try:
            self.assertEqual(200, request("POST", "http://127.0.0.1:4173"))
            for origin in ("http://127.0.0.1.evil.test", "null", "https://evil.test", "http://user@localhost"):
                self.assertEqual(403, request("POST", origin))
            self.assertEqual(405, request("PUT", "http://localhost:4173"))
            self.assertEqual(405, request("DELETE", "http://localhost:4173"))
            self.assertEqual(400, request("POST", "http://localhost:4173", b'x'*4097))
            manager.command.assert_called_once()
        finally:
            server.shutdown(); server.server_close(); thread.join(2)

    def test_readonly_gateway_has_no_control_endpoint(self):
        server = gateway.create_server("127.0.0.1", 0, self.hub)
        thread = threading.Thread(target=server.serve_forever, daemon=True); thread.start()
        try:
            for method, expected in (("POST", 405), ("GET", 404)):
                req = urllib.request.Request("http://127.0.0.1:{}/api/v1/simulation".format(server.server_port), method=method, data=b'{}' if method == "POST" else None)
                with self.assertRaises(urllib.error.HTTPError) as caught: urllib.request.urlopen(req, timeout=3)
                self.assertEqual(expected, caught.exception.code)
        finally:
            server.shutdown(); server.server_close(); thread.join(2)

if __name__ == "__main__": unittest.main()
