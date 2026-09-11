"""Own only the software simulation processes explicitly started by this gateway.

Flight telemetry still uses gateway.py's read-only live mode. This module never
opens a UDP flight-control socket or accepts executable paths/domain IDs over HTTP.
"""
import copy
import json
import math
import os
import shutil
import subprocess
import tempfile
import threading
import time
import uuid

PROTOCOL = "algorithm-simulation/1"
FORMATION_SCENARIOS = ("formation-switch", "formation-recovery")
SCENARIOS = ("head-on", "crossing", "overtaking", "convergence") + FORMATION_SCENARIOS
PLANNERS = ("none", "apf", "vo", "rvo", "orca", "delay-aware-orca", "prediction-assisted-orca")
TERMINAL = ("COMPLETED", "TIMED_OUT", "STOPPED", "FAILED")
DOMAIN = 84
FAULTS = ("none", "state-delay", "state-loss", "state-outage")


def finite_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def scenario_ids(scenario):
    count = 4 if scenario == "formation-recovery" else 3 if scenario in ("convergence", "formation-switch") else 2
    return list(range(64001, 64001+count))


def config_id(scenario, fault="none"):
    base = ("formation-fusion-v2:" if scenario in FORMATION_SCENARIOS else "pr3-v1:") + scenario + ":60000"
    return base if fault == "none" else base + ":pr6-v1:" + fault


def fault_metadata(profile):
    return {"version": 1, "profile": profile, "target_uav_id": 64002,
            "start_ms": 4000, "end_ms": 7000, "scope": "PRE_DDS_STATE_WRITER"}


def validate_formation(f):
    if not isinstance(f, dict) or f.get("version") != 2:
        raise ValueError("formation metadata missing or unsupported")
    if f.get("control_source") != "MEASURED_LEADER" or f.get("leader_uav_id") != 64001:
        raise ValueError("invalid formation control source")
    if (f.get("shape") not in ("TRIANGLE", "LINE", "COLUMN") or
            f.get("tracking_state") not in ("WAITING", "HOLDING", "TRACKING", "STABLE", "SWITCHING", "AVOIDING", "RECOVERING")):
        raise ValueError("invalid formation state")
    for key in ("available", "transitioning", "avoidance_intervention", "recovery_pending"):
        if not isinstance(f.get(key), bool): raise ValueError("invalid formation flag: " + key)
    for key in ("script_time_ms", "sample_count", "recovery_count"):
        if not isinstance(f.get(key), int) or isinstance(f[key], bool) or f[key] < 0:
            raise ValueError("invalid formation count: " + key)
    if f["script_time_ms"] > 35000 or f["sample_count"] % 3:
        raise ValueError("invalid formation script/sample count")
    def metric(key, present):
        if key not in f or (present and (not finite_number(f[key]) or f[key] < 0)) or (not present and f[key] is not None):
            raise ValueError("invalid formation metric: " + key)
    for key in ("rms_error_m", "max_error_m"): metric(key, f["available"])
    for key in ("overall_rms_m", "peak_error_m"): metric(key, f["sample_count"] > 0)
    metric("last_recovery_ms", f["recovery_count"] > 0)
    def vector(value):
        return isinstance(value, dict) and all(finite_number(value.get(axis)) for axis in ("east", "north", "up"))
    if not vector(f.get("reference_enu_m")): raise ValueError("invalid formation reference")
    slots = f.get("slots")
    if not isinstance(slots, list) or len(slots) != 3: raise ValueError("invalid formation slots")
    for i, slot in enumerate(slots):
        if not isinstance(slot, dict) or slot.get("uav_id") != 64001+i or not vector(slot.get("target_enu_m")):
            raise ValueError("invalid formation member/target")
        if (slot.get("role") != ("LEADER" if i == 0 else "FOLLOWER") or
                slot.get("fusion_state") not in ("HOLDING", "TRACKING", "AVOIDING", "RECOVERING", "STABLE") or
                not isinstance(slot.get("command_available"), bool) or
                not isinstance(slot.get("avoidance_intervention"), bool)):
            raise ValueError("invalid formation fusion member")
        error = slot.get("error_m")
        if "error_m" not in slot or (f["available"] and (not finite_number(error) or error < 0)) or (not f["available"] and error is not None):
            raise ValueError("invalid formation member error")


def validate_metadata(value, scenario, planner, fault="none"):
    if not isinstance(value, dict) or value.get("protocol") != PROTOCOL:
        raise ValueError("invalid controller protocol")
    if fault not in FAULTS:
        raise ValueError("unsupported fault")
    if fault == "none":
        if "fault" in value: raise ValueError("unexpected fault metadata")
    else:
        expected = fault_metadata(fault); actual = value.get("fault")
        if (not isinstance(actual, dict) or set(actual) != set(expected) or
                any(type(actual[k]) is not type(v) or actual[k] != v for k,v in expected.items())):
            raise ValueError("controller fault profile mismatch")
    if value.get("scenario") != scenario or value.get("planner") != planner:
        raise ValueError("controller scenario/planner mismatch")
    if (value.get("config_id") != config_id(scenario, fault) or
            value.get("duration_ms") != 60000 or value.get("step_ms") != 100 or
            value.get("safety_distance_m") != 3 or value.get("collision_distance_m") != 1 or
            value.get("goal_tolerance_m") != 0.25):
        raise ValueError("controller comparison configuration mismatch")
    if value.get("phase") not in ("WAITING", "RUNNING", "COMPLETED", "TIMED_OUT", "FAILED"):
        raise ValueError("invalid controller phase")
    if not finite_number(value.get("timestamp_ms")) or value["timestamp_ms"] <= 0:
        raise ValueError("invalid controller timestamp")
    metrics = value.get("metrics")
    if not isinstance(metrics, dict):
        raise ValueError("controller metrics missing")
    for key in ("elapsed_ms", "state_samples", "complete_state_ticks", "incomplete_state_ticks",
                "commands_published", "alerts_observed", "reached_uavs", "collision_pairs",
                "safety_violation_pairs", "path_length_m", "max_compute_time_ms"):
        if not finite_number(metrics.get(key)) or metrics[key] < 0:
            raise ValueError("invalid controller metric: " + key)
    for key in ("elapsed_ms", "state_samples", "complete_state_ticks", "incomplete_state_ticks",
                "commands_published", "alerts_observed", "reached_uavs", "collision_pairs", "safety_violation_pairs"):
        if not isinstance(metrics[key], int) or isinstance(metrics[key], bool):
            raise ValueError("controller count must be an integer: " + key)
    minimum = metrics.get("minimum_separation_m")
    if "minimum_separation_m" not in metrics or (minimum is not None and
            (not finite_number(minimum) or minimum < 0)):
        raise ValueError("invalid minimum separation")
    vehicles = value.get("vehicles")
    ids = scenario_ids(scenario)
    if not isinstance(vehicles, list) or len(vehicles) != len(ids):
        raise ValueError("invalid controller vehicle count")
    for vehicle, expected_id in zip(vehicles, ids):
        if not isinstance(vehicle, dict) or vehicle.get("uav_id") != expected_id:
            raise ValueError("invalid controller vehicle identity")
        for key in ("start_enu_m", "goal_enu_m"):
            vector = vehicle.get(key)
            if not isinstance(vector, dict) or not all(finite_number(vector.get(axis)) for axis in ("east", "north", "up")):
                raise ValueError("invalid scenario coordinates")
        if not finite_number(vehicle.get("cruise_speed_mps")) or vehicle["cruise_speed_mps"] <= 0:
            raise ValueError("invalid cruise speed")
    if (metrics["reached_uavs"] > len(ids) or metrics["collision_pairs"] > len(ids)*(len(ids)-1)//2
            or metrics["safety_violation_pairs"] > len(ids)*(len(ids)-1)//2):
        raise ValueError("invalid controller counts")
    if scenario in FORMATION_SCENARIOS:
        validate_formation(value.get("formation"))
    elif "formation" in value:
        raise ValueError("formation metadata on non-formation scenario")
    prediction = value.get("prediction_assistance")
    if planner == "prediction-assisted-orca":
        if not isinstance(prediction, dict) or prediction.get("version") != 1 or \
                prediction.get("source") != "CPP_TRAJECTORY_WORLD_MODEL" or \
                prediction.get("baseline_planner") != "ORCA":
            raise ValueError("prediction-assistance metadata missing or unsupported")
        for key in ("model_ready_plans", "evaluated_peer_tracks",
                    "predicted_conflict_plans", "interventions",
                    "maximum_lead_time_ms"):
            if not isinstance(prediction.get(key), int) or isinstance(prediction[key], bool) or prediction[key] < 0:
                raise ValueError("invalid prediction-assistance count: " + key)
        first = prediction.get("first_intervention_ms")
        if first is not None and (not isinstance(first, int) or isinstance(first, bool) or first < 0):
            raise ValueError("invalid first prediction intervention")
        if (prediction["interventions"] == 0) != (first is None):
            raise ValueError("prediction intervention evidence is inconsistent")
    elif prediction is not None:
        raise ValueError("prediction-assistance metadata on baseline planner")


class SimulationBusyError(RuntimeError):
    pass


class AlgorithmSimulationSource(threading.Thread):
    def __init__(self, hub, node_executable, feed_executable, log_dir, validate_snapshot):
        threading.Thread.__init__(self, daemon=True)
        self.hub = hub
        self.node_executable = os.path.abspath(node_executable)
        self.feed_executable = os.path.abspath(feed_executable)
        self.log_dir = os.path.abspath(log_dir)
        self.validate_snapshot = validate_snapshot
        for executable in (self.node_executable, self.feed_executable):
            if not os.path.isfile(executable):
                raise ValueError("simulation executable missing: " + executable)
        try:
            probe = subprocess.run([self.node_executable, "--describe"], stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE, universal_newlines=True, timeout=8)
            capability = json.loads(probe.stdout.strip())
            if probe.returncode != 0 or not isinstance(capability, dict) or capability.get("protocol") != PROTOCOL or capability.get("transport") != "ZRDDS":
                raise ValueError("algorithm_simulation_node with native ZRDDS is required")
        except (subprocess.SubprocessError, ValueError) as error:
            raise ValueError("native simulation capability check failed: {}".format(error))
        self.formation_supported = capability.get("formation_version") == 2
        self.fault_supported = capability.get("fault_version") == 1
        self.prediction_supported = capability.get("prediction_assistance_version") == 1
        self._fault = "none"
        self.simulation_control = self
        self.stop_event = threading.Event()
        self._operation = threading.Lock()
        self._lock = threading.RLock()
        self._epoch = None
        self._current = None
        self._results = []
        self._phase = "IDLE"
        self._error = None
        self._pending_error = None
        self._processes = []
        self._readers = []
        self._scenario = None
        self._planner = None
        self._last_snapshot = None
        self._started_at = 0
        self._metadata_at = 0
        self._feed_at = 0
        self._finished_at = 0

    def _empty_snapshot(self):
        return {"schema_version": "1.0", "timestamp_ms": int(time.time()*1000), "data_mode": "LIVE",
                "uavs": [], "alerts": [], "system_status": [],
                "safety_envelope": {"configured": True, "horizontal_m": 3.0,
                                    "vertical_m": 1.0, "source": "C++ algorithm simulation pr3-v1"}}

    def status(self):
        with self._lock:
            return {"protocol": PROTOCOL, "transport": "ZRDDS", "domain_id": DOMAIN,
                    "phase": self._phase, "current": copy.deepcopy(self._current),
                    "results": copy.deepcopy(self._results), "error": self._error,
                    "formation_version": 2 if self.formation_supported else 0,
                    "fault_version": 1 if self.fault_supported else 0,
                    "prediction_assistance_version": 1 if self.prediction_supported else 0,
                    "scenarios": list(SCENARIOS if self.formation_supported else SCENARIOS[:-2]),
                    "planners": list(PLANNERS if self.prediction_supported else PLANNERS[:-1])}

    def command(self, request):
        if not isinstance(request, dict):
            raise ValueError("request must be an object")
        action = request.get("action")
        if action == "start":
            if set(request) not in ({"action", "scenario", "planner"}, {"action", "scenario", "planner", "fault"}):
                raise ValueError("start accepts only action, scenario, planner, optional fault")
            fault = request.get("fault", "none")
            if fault not in FAULTS or (fault != "none" and not self.fault_supported):
                raise ValueError("unsupported fault profile; rebuild PR6 node and restart gateway")
            if request["scenario"] not in SCENARIOS or request["planner"] not in PLANNERS:
                raise ValueError("unsupported scenario or planner")
            if request["scenario"] in FORMATION_SCENARIOS and not self.formation_supported:
                raise ValueError("rebuild algorithm_simulation_node with formation-fusion v2 support")
            if request["planner"] == "prediction-assisted-orca" and not self.prediction_supported:
                raise ValueError("rebuild algorithm_simulation_node with prediction-assistance v1 support")
            if request["planner"] == "prediction-assisted-orca" and request["scenario"] in FORMATION_SCENARIOS:
                raise ValueError("prediction-assisted ORCA is restricted to avoidance scenarios")
        elif action != "stop" or set(request) != {"action"}:
            raise ValueError("unsupported simulation action")
        if not self._operation.acquire(False):
            raise SimulationBusyError("simulation is changing; retry after status refresh")
        try:
            if self.stop_event.is_set():
                raise SimulationBusyError("gateway is stopping")
            self._end_run()
            if self._processes:
                raise SimulationBusyError("previous simulation processes could not be stopped; inspect gateway logs")
            if action == "start":
                self._start_run(request["scenario"], request["planner"], fault)
            return self.status()
        finally:
            self._operation.release()

    def _remember(self):
        if self._current is None:
            return
        self._results = [r for r in self._results if r["run_id"] != self._current["run_id"]]
        self._results.append(copy.deepcopy(self._current))
        self._results = self._results[-20:]

    def _start_run(self, scenario, planner, fault="none"):
        run_id = uuid.uuid4().hex
        run_dir = os.path.join(self.log_dir, run_id)
        os.makedirs(run_dir)
        with self._lock:
            self._epoch = run_id
            self._current = None
            self._phase = "WAITING"
            self._error = self._pending_error = None
            self._scenario, self._planner, self._fault = scenario, planner, fault
            self._started_at = time.monotonic()
            self._metadata_at = self._feed_at = self._finished_at = 0
            self._last_snapshot = self._empty_snapshot()
            self.hub.reset_session()
            self.hub.publish(self._last_snapshot)
        common = ["--domain-id", str(DOMAIN), "--scenario", scenario, "--planner", planner,
                  "--duration-ms", "60000", "--lifetime-ms", "180000"]
        if fault != "none": common += ["--fault", fault]
        try:
            self._spawn("feed", [self.feed_executable, "--domain-id", str(DOMAIN),
                        "--monitor-id", "64010", "--interval-ms", "100", "--stale-after-ms", "300",
                        "--horizontal-safety-m", "3", "--vertical-safety-m", "1"], run_dir, run_id, "feed")
            for uav_id in scenario_ids(scenario):
                self._spawn("uav-{}".format(uav_id), [self.node_executable, "--role", "uav",
                            "--uav-id", str(uav_id)] + common, run_dir, run_id, None)
            self._spawn("controller", [self.node_executable, "--role", "controller"] + common,
                        run_dir, run_id, "controller")
        except Exception as error:
            self._end_run("process startup failed: {}".format(error))
            raise ValueError(self._error)

    def _spawn(self, label, command, run_dir, run_id, stream):
        work_dir = tempfile.mkdtemp(prefix="dds-pr3-{}-".format(label))
        log = None
        try:
            # ZRDDS can look for the licence in cwd. Runtime DLLs resolve from
            # the executable directory. Per-process cwd also separates SDK logs.
            licence = os.path.join(os.path.dirname(command[0]), "zrddslicence.lic")
            if os.path.isfile(licence):
                shutil.copy2(licence, os.path.join(work_dir, "zrddslicence.lic"))
            log = open(os.path.join(run_dir, label + ".log"), "w", encoding="utf-8")
            process = subprocess.Popen(command, cwd=work_dir, stdin=subprocess.DEVNULL,
                                       stdout=subprocess.PIPE if stream else log, stderr=log,
                                       universal_newlines=True, encoding="utf-8", errors="replace", bufsize=1)
        except Exception:
            if log is not None:
                log.close()
            shutil.rmtree(work_dir, ignore_errors=True)
            raise
        with self._lock:
            self._processes.append((label, process, log, work_dir, run_dir))
        if stream:
            reader = threading.Thread(target=self._read, args=(process, stream, run_id, log), daemon=True)
            self._readers.append(reader)
            reader.start()

    def _read(self, process, stream, run_id, log):
        try:
            for line in iter(process.stdout.readline, ""):
                # Keep the C++ sideband and any SDK banner for diagnosis.
                log.write(line)
                log.flush()
                if not line.lstrip().startswith("{"):
                    continue
                value = json.loads(line)
                with self._lock:
                    if self._epoch != run_id:
                        return
                    if stream == "controller":
                        validate_metadata(value, self._scenario, self._planner, self._fault)
                        self._metadata_at = time.monotonic()
                        value.update(run_id=run_id, transport="ZRDDS", domain_id=DOMAIN)
                        self._current = value
                        self._phase = value["phase"]
                        if self._phase in TERMINAL:
                            if not self._finished_at:
                                self._finished_at = time.monotonic()
                            self._remember()
                        if self._phase == "FAILED":
                            self._pending_error = "C++ controller failed to discover the complete fleet or publish DDS data"
                    else:
                        self.validate_snapshot(value)
                        if value["data_mode"] != "LIVE" or value.get("dds", {}).get("domain_id") != DOMAIN:
                            raise ValueError("feed is not a native DDS snapshot from domain 84")
                        self._feed_at = time.monotonic()
                        self._publish_feed(value)
        except Exception as error:
            with self._lock:
                if self._epoch == run_id:
                    self._pending_error = "{} output failed: {}".format(stream, error)
        finally:
            process.stdout.close()

    def _publish_feed(self, snapshot):
        # Metrics/configuration come from the C++ controller. Displayed position,
        # velocity, commands, alerts and DDS diagnostics come only from the feed.
        ids = scenario_ids(self._scenario)
        snapshot["uavs"] = [u for u in snapshot["uavs"] if u["uav_id"] in ids]
        snapshot["alerts"] = [a for a in snapshot["alerts"] if a["self_id"] in ids and a["peer_id"] in ids]
        snapshot["system_status"] = [s for s in snapshot["system_status"] if s["reporter_id"] == 64000]
        if self._current is not None:
            snapshot["simulation"] = copy.deepcopy(self._current)
            goals = {v["uav_id"]: v["goal_enu_m"] for v in self._current["vehicles"]}
            for uav in snapshot["uavs"]:
                uav["target_position_enu_m"] = copy.deepcopy(goals[uav["uav_id"]])
        self._last_snapshot = copy.deepcopy(snapshot)
        self.hub.publish(snapshot)

    def _end_run(self, error=None):
        with self._lock:
            had_run = self._epoch is not None
            self._epoch = None  # Late output from the old run is now rejected.
            resources, self._processes = self._processes, []
            readers, self._readers = self._readers, []
            if error:
                self._phase, self._error = "FAILED", error
            elif had_run and self._phase not in TERMINAL:
                self._phase = "STOPPED"
            if self._current is not None:
                self._current["phase"] = self._phase
                self._remember()
            if had_run and self._last_snapshot is not None:
                if self._current is not None:
                    self._last_snapshot["simulation"] = copy.deepcopy(self._current)
                self.hub.publish(self._last_snapshot)
                if error:
                    self.hub.fail(error)
                else:
                    self.hub.stop("software simulation ended")
        # Terminate only PIDs owned by this run, never process-name-wide kills.
        for _, process, _, _, _ in resources:
            if process.poll() is None:
                try:
                    process.terminate()
                except OSError:
                    pass
        retained = []
        for resource in resources:
            _, process, _, _, _ = resource
            try:
                process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                try:
                    process.kill()
                    process.wait(timeout=2)
                except (OSError, subprocess.TimeoutExpired):
                    retained.append(resource)
            except OSError:
                retained.append(resource)
        for reader in readers:
            reader.join(timeout=2)
        for resource in resources:
            if resource in retained:
                continue
            label, _, log, work_dir, run_dir = resource
            log.close()
            if os.path.isdir(work_dir):
                for name in os.listdir(work_dir):
                    if name.endswith(".ddslog"):
                        try:
                            shutil.copy2(os.path.join(work_dir, name), os.path.join(run_dir, label + "-" + name))
                        except OSError:
                            pass
            # The licence remains temporary; it is not included in evidence logs.
            shutil.rmtree(work_dir, ignore_errors=True)
        if retained:
            with self._lock:
                self._processes = retained
                self._readers = [reader for reader in readers if reader.is_alive()]
                self._phase = "FAILED"
                self._error = "owned simulation process did not exit; another run is blocked"
                if self._current is not None:
                    self._current["phase"] = "FAILED"
                    self._remember()
                self.hub.fail(self._error)

    def run(self):
        with self._lock:
            if self._epoch is None:
                self.hub.publish(self._empty_snapshot())
        while not self.stop_event.wait(0.25):
            if not self._operation.acquire(False):
                continue
            try:
                with self._lock:
                    if self._epoch is None:
                        continue
                    error = self._pending_error
                    finished = self._phase in ("COMPLETED", "TIMED_OUT")
                    for label, process, _, _, _ in self._processes:
                        if process.poll() is not None:
                            error = "{} exited with code {}".format(label, process.returncode)
                            break
                    now = time.monotonic()
                    for label, updated in (("controller", self._metadata_at), ("feed", self._feed_at)):
                        if now-(updated or self._started_at) > (3 if updated else 15):
                            error = "{} stopped producing data".format(label)
                if finished and self._finished_at and time.monotonic()-self._finished_at > 2:
                    self._end_run(self._pending_error)
                elif error:
                    self._end_run(None if finished and not self._pending_error else error)
            finally:
                self._operation.release()

    def stop(self):
        self.stop_event.set()
        with self._operation:
            self._end_run()
