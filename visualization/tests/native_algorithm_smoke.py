"""Windows/ZRDDS integration gate: separate DDS processes, fixed test domain 85.

No Mock fallback. The observer receives UAV_STATE/commands/alerts/status through
DDS. Three complete head-on trials plus controller-loss/vehicle-watchdog check.
"""
import argparse
import json
import math
from pathlib import Path
import queue
import shutil
import subprocess
import tempfile
import threading
import time


class Run:
    def __init__(self, node, feed, planner, logs, scenario="head-on", fault="none"):
        self.processes = []
        self.readers = []
        self.messages = queue.Queue()
        self.controller_completed = False
        self.logs = logs
        self.logs.mkdir(parents=True, exist_ok=True)
        common = ["--domain-id", "85", "--scenario", scenario, "--planner", planner,
                  "--duration-ms", "60000", "--lifetime-ms", "90000"]
        if fault != "none": common += ["--fault", fault]
        try:
            self.spawn("feed", [str(feed), "--domain-id", "85", "--monitor-id", "64010", "--interval-ms", "100", "--stale-after-ms", "300", "--horizontal-safety-m", "3", "--vertical-safety-m", "1"])
            count = 4 if scenario == "formation-recovery" else 3 if scenario == "formation-switch" else 2
            for identity in range(64001,64001+count):
                self.spawn("uav-{}".format(identity), [str(node), "--role", "uav", "--uav-id", str(identity)] + common)
            self.controller = self.spawn("controller", [str(node), "--role", "controller"] + common)
        except Exception:
            self.close()
            raise

    def spawn(self, name, command):
        work = Path(tempfile.mkdtemp(prefix="dds-native-pr3-"))
        licence = Path(command[0]).parent / "zrddslicence.lic"
        log = None
        try:
            if licence.is_file(): shutil.copy2(str(licence), str(work / licence.name))
            log = (self.logs / (name+".log")).open("w", encoding="utf-8")
            process = subprocess.Popen(command, cwd=str(work), stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                       stderr=log, universal_newlines=True, encoding="utf-8", errors="replace", bufsize=1)
        except Exception:
            if log: log.close()
            shutil.rmtree(str(work), ignore_errors=True)
            raise
        self.processes.append((name, process, work, log))
        def read():
            try:
                for line in process.stdout:
                    log.write(line); log.flush()
                    if line.lstrip().startswith("{"):
                        try: self.messages.put((name, json.loads(line)))
                        except ValueError: pass
            finally: process.stdout.close()
        thread = threading.Thread(target=read, daemon=True); self.readers.append(thread); thread.start()
        return process

    def receive(self, timeout=1):
        for name, process, _, _ in self.processes:
            controller_exit = name == "controller" and (
                getattr(self, "controller_stopped", False) or self.controller_completed)
            completed_vehicle_exit = self.controller_completed and name.startswith("uav-")
            if process.poll() is not None and not (controller_exit or completed_vehicle_exit):
                raise AssertionError("{} exited: {}; inspect {}".format(name, process.returncode, self.logs))
        try: return self.messages.get(timeout=timeout)
        except queue.Empty: return None, None

    def close(self):
        for _, p, _, _ in self.processes:
            if p.poll() is None: p.terminate()
        for _, p, _, _ in self.processes:
            try: p.wait(timeout=2)
            except subprocess.TimeoutExpired: p.kill(); p.wait(timeout=2)
        for reader in self.readers: reader.join(timeout=2)
        for name, _, work, log in self.processes:
            log.close()
            for path in work.glob("*.ddslog"): shutil.copy2(str(path), str(self.logs / (name+"-"+path.name)))
            shutil.rmtree(str(work), ignore_errors=True)
        self.processes = []


def speed(uav):
    return math.sqrt(sum(v*v for v in uav["velocity_enu_mps"].values()))


def trial(node, feed, planner, logs, watchdog=False):
    run = Run(node, feed, planner, logs)
    deadline = time.monotonic() + 80
    topics = set()
    moving = set()
    commands = set()
    seen_alert = False
    seen_status = False
    result = None
    required_topics = {"UAV_STATE", "AVOIDANCE_COMMAND", "COLLISION_ALERT",
                       "MISSION_COMMAND", "SYSTEM_STATUS"}
    stopped_at = None
    stopped_frames = 0
    try:
        while time.monotonic() < deadline:
            kind, value = run.receive()
            if kind == "controller":
                if value.get("phase") == "FAILED": raise AssertionError("controller FAILED")
                if value.get("phase") in ("COMPLETED", "TIMED_OUT"):
                    result = value
                    run.controller_completed = True
            elif kind == "feed":
                if value.get("dds", {}).get("domain_id") != 85: raise AssertionError("wrong DDS domain")
                for topic in value["dds"].get("topics", []):
                    if topic.get("samples_total", 0) > 0: topics.add(topic["name"])
                uavs = [u for u in value["uavs"] if u["uav_id"] in (64001, 64002)]
                for uav in uavs:
                    if uav["status"] == "ONLINE" and speed(uav) > 0.2: moving.add(uav["uav_id"])
                    if uav["latest_command"]: commands.add(uav["uav_id"])
                seen_alert = seen_alert or bool(value["alerts"])
                seen_status = seen_status or any(s["reporter_id"] == 64000 for s in value["system_status"])
                if watchdog and stopped_at is None and len(moving) == 2 and len(commands) == 2:
                    run.controller_stopped = True
                    run.controller.terminate(); run.controller.wait(timeout=3)
                    stopped_at = time.monotonic()
                if stopped_at is not None and time.monotonic()-stopped_at > 1:
                    if len(uavs) == 2 and all(u["status"] == "ONLINE" and speed(u) < 1e-6 for u in uavs):
                        stopped_frames += 1
                        if stopped_frames >= 5: return {"watchdog": "PASS", "domain": 85}
                    else: stopped_frames = 0
                    if time.monotonic()-stopped_at > 6: raise AssertionError("vehicle watchdog did not stop both UAVs")
            if result and not watchdog:
                assert result["phase"] == "COMPLETED", "head-on trial did not complete"
                metrics = result["metrics"]
                assert metrics["reached_uavs"] == 2
                assert metrics["commands_published"] > 0 and metrics["alerts_observed"] > 0
                if planner == "none": assert metrics["collision_pairs"] > 0, "no-avoidance collision contrast missing"
                else: assert metrics["collision_pairs"] == 0, "ORCA head-on collision"
                if planner == "prediction-assisted-orca":
                    prediction = result.get("prediction_assistance")
                    assert prediction and prediction.get("version") == 1
                    assert prediction.get("source") == "CPP_TRAJECTORY_WORLD_MODEL"
                    assert prediction.get("baseline_planner") == "ORCA"
                    assert prediction.get("model_ready_plans", 0) > 0
                    assert prediction.get("evaluated_peer_tracks", 0) > 0
                    assert prediction.get("predicted_conflict_plans", 0) > 0
                    assert prediction.get("interventions", 0) > 0
                    assert prediction.get("first_intervention_ms") is not None
                    assert prediction.get("maximum_lead_time_ms", 0) >= 500
                # The terminal controller record and the feed are emitted by
                # independent DDS processes.  Let the feed consume its queued
                # samples after the controller exits.  An active alert may
                # already have been cleared at mission completion, so validate
                # the controller's alert metric plus the feed's monotonic Topic
                # sample counter instead of requiring a transient alert in the
                # final snapshot.
                if (moving == {64001, 64002} and commands == moving and
                        seen_status and required_topics <= topics):
                    return result
        raise AssertionError(
            "native DDS trial timed out: result={}, moving={}, commands={}, "
            "active_alert_seen={}, controller_status_seen={}, missing_topics={}".format(
                bool(result), sorted(moving), sorted(commands), seen_alert,
                seen_status, sorted(required_topics - topics)))
    finally: run.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--node", required=True, type=Path)
    parser.add_argument("--feed", required=True, type=Path)
    parser.add_argument("--log-dir", required=True, type=Path)
    args = parser.parse_args()
    node, feed = args.node.resolve(), args.feed.resolve()
    probe = subprocess.run([str(node), "--describe"], check=True, stdout=subprocess.PIPE, universal_newlines=True, timeout=10)
    capability = json.loads(probe.stdout)
    if capability.get("transport") != "ZRDDS": raise ValueError("native ZRDDS executable required")
    if capability.get("prediction_assistance_version") != 1:
        raise ValueError("rebuild native node with prediction-assistance v1")
    stamp = time.strftime("%Y%m%d-%H%M%S")
    results = []
    for planner, watchdog in (("none", False), ("orca", False),
                              ("prediction-assisted-orca", False), ("none", True)):
        name = "watchdog" if watchdog else planner
        result = trial(node, feed, planner, args.log_dir / stamp / name, watchdog)
        results.append(result)
        print("PASS native DDS / {}".format(name), flush=True)
    output = args.log_dir / stamp / "results.json"
    output.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print("Native DDS evidence: {}".format(output), flush=True)

if __name__ == "__main__": main()
