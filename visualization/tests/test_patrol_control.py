import importlib.util
import os
import tempfile
import unittest
from unittest import mock


MODULE_PATH = os.path.join(os.path.dirname(os.path.dirname(__file__)),
                           "patrol_control.py")
SPEC = importlib.util.spec_from_file_location("managed_patrol_control", MODULE_PATH)
PATROL = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(PATROL)


class Hub(object):
    def __init__(self):
        self.resets = 0
        self.events = []
        self.value = None

    def reset_session(self):
        self.resets += 1
        self.events.append("hub-reset")

    def snapshot(self):
        return self.value, 0


class Process(object):
    next_pid = 100

    def __init__(self, command, **kwargs):
        del kwargs
        self.command = command
        self.pid = Process.next_pid
        Process.next_pid += 1
        self.returncode = None

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        del timeout
        self.returncode = 0
        return 0

    def terminate(self):
        self.returncode = 0

    def kill(self):
        self.returncode = -9


class ManagedPatrolControlTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.map_executable = os.path.join(self.directory.name, "map.exe")
        self.patrol_executable = os.path.join(self.directory.name, "patrol.exe")
        for path in (self.map_executable, self.patrol_executable):
            with open(path, "wb") as stream:
                stream.write(b"test")
        self.hub = Hub()
        self.feed_restarts = 0
        def restart_feed():
            self.feed_restarts += 1
            self.hub.events.append("feed-restart")
        self.control = PATROL.ManagedPatrolControl(
            self.hub, self.map_executable, self.patrol_executable, 93,
            os.path.join(self.directory.name, "logs"), restart_feed=restart_feed)

    def tearDown(self):
        self.control.stop()
        self.directory.cleanup()

    @mock.patch.object(PATROL.subprocess, "Popen", side_effect=Process)
    def test_start_owns_one_map_and_three_unique_uavs_and_restart(self, popen):
        with mock.patch.object(PATROL.time, "sleep"):
            first = self.control.command({"action": "start"})
        self.assertEqual("STARTING", first["phase"])
        self.assertEqual(4, popen.call_count)
        commands = [call.args[0] for call in popen.call_args_list]
        self.assertEqual(["7201", "7202", "7203"],
                         [command[command.index("--uav-id") + 1]
                          for command in commands[1:]])
        self.assertTrue(all("--synthetic-perception" in command
                            for command in commands[1:]))
        seeds = [command[command.index("--incident-seed") + 1]
                 for command in commands[1:]]
        self.assertEqual(1, len(set(seeds)))
        self.assertEqual(int(first["run_id"][:13], 16), int(seeds[0]))
        self.assertEqual(seeds[0], commands[0][commands[0].index(
            "--incident-seed") + 1])
        self.assertEqual(1, self.hub.resets)
        self.assertEqual(0, self.feed_restarts)
        self.assertEqual(["hub-reset"], self.hub.events)
        with mock.patch.object(PATROL.time, "sleep"):
            second = self.control.command({"action": "start"})
        self.assertEqual("STARTING", second["phase"])
        self.assertNotEqual(first["run_id"], second["run_id"])
        self.assertEqual(8, popen.call_count)
        self.assertEqual(2, self.hub.resets)
        self.assertEqual(1, self.feed_restarts)
        self.assertEqual(["hub-reset", "feed-restart", "hub-reset"],
                         self.hub.events)

    def test_running_requires_fresh_map_and_all_three_new_uav_states(self):
        self.hub.value = {
            "environment_maps": [{"source_id": 7001, "map_id": 1,
                                   "revision": 2, "complete": True,
                                   "timestamp_ms": 1000}],
            "uavs": [{"uav_id": uav_id, "status": "ONLINE",
                      "state_timestamp_ms": 999}
                     for uav_id in (7201, 7202, 7203)],
        }
        self.assertFalse(self.control._update_observed_readiness(1000))
        self.assertEqual([], self.control.status()["online_uav_ids"])
        for uav in self.hub.value["uavs"]:
            uav["state_timestamp_ms"] = 1000
        self.assertTrue(self.control._update_observed_readiness(1000))
        status = self.control.status()
        self.assertTrue(status["map_ready"])
        self.assertEqual([7201, 7202, 7203], status["online_uav_ids"])

    def test_rejects_path_domain_and_http_shape_expansion(self):
        with self.assertRaises(ValueError):
            self.control.command({"action": "start", "domain_id": 1})
        with self.assertRaises(ValueError):
            self.control.command({"action": "launch"})
        with self.assertRaises(ValueError):
            PATROL.ManagedPatrolControl(self.hub, "missing", self.patrol_executable,
                                        93, self.directory.name)


if __name__ == "__main__":
    unittest.main()
