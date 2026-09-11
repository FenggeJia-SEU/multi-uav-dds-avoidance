import importlib.util
import os
import unittest


MODULE_PATH = os.path.join(
    os.path.dirname(os.path.dirname(__file__)),
    "sand_table_patrol_launcher.py",
)
SPEC = importlib.util.spec_from_file_location("sand_table_patrol_launcher", MODULE_PATH)
LAUNCHER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(LAUNCHER)


class SandTablePatrolLauncherTests(unittest.TestCase):
    def test_builds_one_map_and_three_unique_patrol_processes(self):
        specs = LAUNCHER.build_child_specs("map.exe", "patrol.exe", 93, 123456, 77)
        self.assertEqual(4, len(specs))
        self.assertEqual("environment-map", specs[0].name)
        self.assertEqual("77", specs[0].command[
            specs[0].command.index("--incident-seed") + 1])
        self.assertEqual(["uav-7201", "uav-7202", "uav-7203"],
                         [spec.name for spec in specs[1:]])
        for slot, spec in enumerate(specs[1:]):
            self.assertEqual(str(7201 + slot),
                             spec.command[spec.command.index("--uav-id") + 1])
            self.assertEqual(str(slot),
                             spec.command[spec.command.index("--slot-index") + 1])
            self.assertEqual("123456",
                             spec.command[spec.command.index("--start-at-ms") + 1])
            self.assertEqual("93",
                             spec.command[spec.command.index("--domain-id") + 1])
            self.assertIn("--synthetic-perception", spec.command)
            self.assertEqual("77",
                             spec.command[spec.command.index("--incident-seed") + 1])

    def test_log_marker_and_tail_are_diagnostic(self):
        import tempfile
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "uav.log")
            with open(path, "w", encoding="utf-8") as stream:
                stream.write("one\nmap complete; whole-table coverage route ready\nthree\n")
            self.assertTrue(LAUNCHER.log_contains(
                path, "map complete; whole-table coverage route ready"))
            self.assertIn("three", LAUNCHER.tail(path, 1))

    def test_extracts_only_online_patrol_identities(self):
        snapshot = {"uavs": [
            {"uav_id": 7203, "status": "ONLINE", "velocity_enu_mps": {"east": 0.2, "north": 0, "up": 0}},
            {"uav_id": 7201, "status": "ONLINE", "velocity_enu_mps": {"east": 0.3, "north": 0, "up": 0}},
            {"uav_id": 7202, "status": "STALE"},
            {"uav_id": 64001, "status": "ONLINE"},
        ]}
        self.assertEqual([7201, 7203], LAUNCHER.online_patrol_uav_ids(snapshot))
        self.assertEqual([7201, 7203], LAUNCHER.moving_patrol_uav_ids(snapshot))
        self.assertEqual([], LAUNCHER.online_patrol_uav_ids({"uavs": "invalid"}))


if __name__ == "__main__":
    unittest.main()
