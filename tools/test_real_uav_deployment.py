#!/usr/bin/env python3

import hashlib
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import real_uav_deployment as deployment


ROOT = Path(__file__).resolve().parents[1]
PROFILE_PATH = ROOT / "deploy" / "real_uav" / "fanciswarm_lab.json"


class RealUavDeploymentTests(unittest.TestCase):
    def setUp(self):
        self.profile, self.path = deployment.load_profile(PROFILE_PATH)

    def test_checked_in_profile_is_valid(self):
        self.assertEqual([], deployment.validate_profile(self.profile))

    def test_plan_contains_separate_dry_run_and_flight_gates(self):
        dry = deployment.render_plan(self.profile, self.path, "192.168.1.10",
                                     ROOT, ROOT / "out" / "build", "dry-run")
        flight = deployment.render_plan(self.profile, self.path, "192.168.1.10",
                                        ROOT, ROOT / "out" / "build", "flight")
        zero = deployment.render_plan(self.profile, self.path, "192.168.1.10",
                                      ROOT, ROOT / "out" / "build", "zero-output")
        self.assertNotIn("--enable-real-output",
                         dry["raspberry_pi"][0]["command_adapter"])
        self.assertIn("--enable-real-output",
                      flight["raspberry_pi"][0]["command_adapter"])
        self.assertIn("--allow-nonzero-output",
                      flight["raspberry_pi"][0]["command_adapter"])
        self.assertIn("--enable-real-output",
                      zero["raspberry_pi"][0]["command_adapter"])
        self.assertNotIn("--allow-nonzero-output",
                         zero["raspberry_pi"][0]["command_adapter"])
        self.assertTrue(any("real_uav_zrdds_command_dry_run.exe" in item["argv"][0]
                            for item in dry["windows"]))
        self.assertTrue(any("real_uav_zrdds_udp_command_sender.exe" in item["argv"][0]
                            for item in flight["windows"]))
        self.assertTrue(any("real_uav_zrdds_udp_command_sender.exe" in item["argv"][0]
                            for item in zero["windows"]))
        self.assertEqual("+y,+x,+z",
                         flight["raspberry_pi"][0]["state_uplink"][
                             flight["raspberry_pi"][0]["state_uplink"].index(
                                 "--position-axes") + 1])
        self.assertEqual("+y,+x,+z",
                         flight["raspberry_pi"][0]["state_uplink"][
                             flight["raspberry_pi"][0]["state_uplink"].index(
                                 "--velocity-axes") + 1])
        egress = next(item["argv"] for item in flight["windows"]
                      if item["name"] == "egress-uav1")
        self.assertEqual("200", egress[egress.index("--min-age-ms") + 1])
        self.assertEqual("300", egress[egress.index("--max-age-ms") + 1])

    def test_coordinate_contract_and_freshness_bounds_are_mandatory(self):
        wrong_axis = json.loads(json.dumps(self.profile))
        wrong_axis["coordinates"]["uplink_position_axes"] = "+x,+y,+z"
        self.assertTrue(any("uplink_position_axes" in error
                            for error in deployment.validate_profile(wrong_axis)))
        unsafe_age = json.loads(json.dumps(self.profile))
        unsafe_age["runtime"]["command_freshness"]["maximum_ms"] = 301
        self.assertTrue(any("command freshness" in error
                            for error in deployment.validate_profile(unsafe_age)))

    def test_unsafe_formation_is_rejected(self):
        unsafe = json.loads(json.dumps(self.profile))
        unsafe["task"]["followers"][0]["offset_enu_m"] = [0.1, 0.1, 0.0]
        self.assertTrue(any("separation" in error
                            for error in deployment.validate_profile(unsafe)))

    def test_plan_rejects_non_lab_windows_address(self):
        with self.assertRaises(ValueError):
            deployment.render_plan(self.profile, self.path, "2001:db8::1",
                                   ROOT, ROOT / "out" / "build", "dry-run")

    def _make_session(self, directory, moving=True):
        digest = hashlib.sha256(PROFILE_PATH.read_bytes()).hexdigest()
        (directory / "session.json").write_text(json.dumps({
            "mode": "flight", "profile_sha256": digest,
            "real_output_enabled": True, "nonzero_output_enabled": True
        }), encoding="utf-8")
        (directory / "supervisor.out.log").write_text(
            "[MISSION] command=START published=1\n"
            "[MISSION] command=ABORT published=1\n"
            "[FORMATION] stop_leases_published=1\n", encoding="utf-8")
        for aircraft in self.profile["aircraft"]:
            uav_id = aircraft["uav_id"]
            status = "goal_tracking" if aircraft["role"] == "leader" else "formation_tracking"
            second = 0.2 if moving else 0.0
            (directory / f"bridge-uav{uav_id}.out.log").write_text(
                "Published UAV_STATE samples: 50\n", encoding="utf-8")
            (directory / f"avoidance-uav{uav_id}.out.log").write_text(
                f"[MISSION] state=RUNNING\n[MISSION] state=ABORTED\n"
                f"[TASK] guidance_status={status}\n"
                f"[STATE] uav_id={uav_id} position_enu_m=(0,0,0.8)\n"
                f"[STATE] uav_id={uav_id} position_enu_m=(0,{second},0.8)\n"
                f"[COMMAND] uav_id={uav_id} velocity_enu_mps=(0,0.2,0)\n",
                encoding="utf-8")
            (directory / f"egress-uav{uav_id}.out.log").write_text(
                "[SAFETY] adaptive_validity=true min_age_ms=200 "
                "initial_age_ms=300 max_age_ms=300\n"
                "[UDP] sent command timestamp=1 validity_window_ms=200\n",
                encoding="utf-8")
            (directory / f"pi-uav{uav_id}.log").write_text(
                "[UDP] accepted source=192.168.1.10:1\n"
                "[ADAPTER] status=published resolution=fresh\n"
                "[SAFETY] shutdown_stop=published\n", encoding="utf-8")

    def test_complete_hardware_evidence_is_eligible(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            self._make_session(directory)
            result = deployment.verify_evidence(
                self.profile, self.path, directory, "flight")
            self.assertTrue(result["passed"])
            self.assertTrue(result["flight_claim_eligible"])

    def test_no_measured_motion_cannot_pass_as_flight(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            self._make_session(directory, moving=False)
            result = deployment.verify_evidence(
                self.profile, self.path, directory, "flight")
            self.assertFalse(result["passed"])
            self.assertTrue(any("measured_motion" in failure
                                for failure in result["failures"]))


if __name__ == "__main__":
    unittest.main()
