"""Manage only the software map publisher and three area-inspection DDS nodes.

Executable paths and the DDS domain are fixed by the gateway command line.  The
HTTP API can only start/restart or stop those pre-authorized local processes;
it cannot publish aircraft commands or change a domain at runtime.
"""

import os
import shutil
import subprocess
import tempfile
import threading
import time
import uuid


PROTOCOL = "sand-table-patrol/1"
PHASES = ("IDLE", "STARTING", "RUNNING", "STOPPING", "FAILED")


class PatrolBusyError(RuntimeError):
    pass


class ManagedPatrolControl(object):
    def __init__(self, hub, map_executable, patrol_executable, domain_id,
                 log_dir, start_delay_ms=8000, restart_feed=None):
        self.hub = hub
        self.map_executable = os.path.abspath(map_executable)
        self.patrol_executable = os.path.abspath(patrol_executable)
        self.domain_id = domain_id
        self.log_dir = os.path.abspath(log_dir)
        self.start_delay_ms = start_delay_ms
        self.restart_feed = restart_feed
        for executable in (self.map_executable, self.patrol_executable):
            if not os.path.isfile(executable):
                raise ValueError("patrol executable missing: " + executable)
        if not 0 <= domain_id <= 230:
            raise ValueError("patrol domain must be in [0, 230]")
        if start_delay_ms < 5000:
            raise ValueError("patrol start delay must be at least 5000 ms")
        os.makedirs(self.log_dir, exist_ok=True)
        self._lock = threading.RLock()
        self._operation = threading.Lock()
        self._stop_event = threading.Event()
        self._monitor = None
        self._phase = "IDLE"
        self._run_id = None
        self._started_at_ms = None
        self._motion_start_at_ms = None
        self._error = None
        self._resources = []
        self._run_dir = None
        self._stop_file = None
        self._ready_deadline = None
        self._map_ready = False
        self._online_uav_ids = []
        self._feed_has_session = False
        self._incident_seed = None

    def status(self):
        with self._lock:
            return {
                "protocol": PROTOCOL,
                "transport": "ZRDDS",
                "domain_id": self.domain_id,
                "phase": self._phase,
                "run_id": self._run_id,
                "started_at_ms": self._started_at_ms,
                "motion_start_at_ms": self._motion_start_at_ms,
                "fleet_size": 3,
                "map_ready": self._map_ready,
                "online_uav_ids": list(self._online_uav_ids),
                "incident_seed": self._incident_seed,
                "error": self._error,
            }

    def start(self, auto_start=True):
        if self._monitor is None:
            self._monitor = threading.Thread(target=self._monitor_processes,
                                             daemon=True)
            self._monitor.start()
        if auto_start:
            self.command({"action": "start"})

    def command(self, request):
        if not isinstance(request, dict) or set(request) != {"action"}:
            raise ValueError("patrol command accepts only an action")
        action = request.get("action")
        if action not in ("start", "stop"):
            raise ValueError("unsupported patrol action")
        if not self._operation.acquire(False):
            raise PatrolBusyError("patrol processes are changing; retry after status refresh")
        try:
            if self._stop_event.is_set():
                raise PatrolBusyError("gateway is stopping")
            self._end_run()
            if self._resources:
                raise PatrolBusyError("previous patrol processes did not exit")
            if action == "start":
                self._start_run()
            return self.status()
        finally:
            self._operation.release()

    def _start_run(self):
        run_id = uuid.uuid4().hex
        run_dir = os.path.join(self.log_dir, run_id)
        os.makedirs(run_dir)
        stop_file = os.path.join(run_dir, "stop.requested")
        motion_start_at_ms = int(time.time() * 1000) + self.start_delay_ms
        # Keep the seed exactly representable in the browser's JSON number.
        incident_seed = int(run_id[:13], 16) or 1
        with self._lock:
            self._run_id = run_id
            self._run_dir = run_dir
            self._stop_file = stop_file
            self._started_at_ms = int(time.time() * 1000)
            self._motion_start_at_ms = motion_start_at_ms
            self._incident_seed = incident_seed
            self._ready_deadline = time.monotonic() + 35.0
            self._phase = "STARTING"
            self._map_ready = False
            self._online_uav_ids = []
            self._error = None
        try:
            # The native feed caches DDS samples and per-writer sequence
            # state. Replace it before accepting the new run's reset
            # sequences, then retire the browser-visible old session.
            if self._feed_has_session and self.restart_feed is not None:
                self.restart_feed()
            self._feed_has_session = True
            self.hub.reset_session()
            self._spawn("environment-map", [self.map_executable,
                        "--domain-id", str(self.domain_id),
                        "--incident-seed", str(incident_seed),
                        "--stop-file", stop_file], run_dir,
                        "[ENVIRONMENT-MAP] source=")
            time.sleep(1.2)
            for slot in range(3):
                uav_id = 7201 + slot
                self._spawn("uav-{}".format(uav_id), [self.patrol_executable,
                            "--domain-id", str(self.domain_id),
                            "--uav-id", str(uav_id),
                            "--slot-index", str(slot),
                            "--start-at-ms", str(motion_start_at_ms),
                            "--incident-seed", str(incident_seed),
                            "--synthetic-perception",
                            "--stop-file", stop_file], run_dir,
                            "map complete; whole-table coverage route ready")
                if slot < 2:
                    time.sleep(0.6)
        except Exception as error:
            self._end_run("patrol process startup failed: {}".format(error))
            raise OSError(self._error)

    def _spawn(self, label, command, run_dir, ready_marker):
        work_dir = tempfile.mkdtemp(prefix="dds-patrol-{}-".format(label))
        log = None
        try:
            licence = os.path.join(os.path.dirname(command[0]), "zrddslicence.lic")
            if os.path.isfile(licence):
                shutil.copy2(licence, os.path.join(work_dir, "zrddslicence.lic"))
            log_path = os.path.join(run_dir, label + ".log")
            log = open(log_path, "w", encoding="utf-8")
            process = subprocess.Popen(command, cwd=work_dir,
                                       stdin=subprocess.DEVNULL,
                                       stdout=log, stderr=subprocess.STDOUT,
                                       shell=False)
        except Exception:
            if log is not None:
                log.close()
            shutil.rmtree(work_dir, ignore_errors=True)
            raise
        with self._lock:
            self._resources.append({"label": label, "process": process,
                                    "log": log, "log_path": log_path,
                                    "work_dir": work_dir,
                                    "ready_marker": ready_marker})

    @staticmethod
    def _log_contains(resource):
        try:
            resource["log"].flush()
            with open(resource["log_path"], "r", encoding="utf-8",
                      errors="replace") as stream:
                return resource["ready_marker"] in stream.read()
        except OSError:
            return False

    def _monitor_processes(self):
        while not self._stop_event.wait(0.2):
            with self._lock:
                resources = list(self._resources)
                phase = self._phase
                deadline = self._ready_deadline
                run_id = self._run_id
                started_at_ms = self._started_at_ms
            if not resources or phase not in ("STARTING", "RUNNING"):
                continue
            failed = next((resource for resource in resources
                           if resource["process"].poll() is not None), None)
            if failed is not None:
                with self._lock:
                    if self._resources and self._run_id == run_id:
                        self._phase = "FAILED"
                        self._error = "{} exited with code {}; see {}".format(
                            failed["label"], failed["process"].returncode,
                            failed["log_path"])
                continue
            if phase == "STARTING":
                process_ready = all(self._log_contains(resource) for resource in resources)
                snapshot_ready = self._update_observed_readiness(started_at_ms)
                if process_ready and snapshot_ready:
                    with self._lock:
                        if self._resources and self._run_id == run_id:
                            self._phase = "RUNNING"
                elif deadline is not None and time.monotonic() > deadline:
                    with self._lock:
                        if self._resources and self._run_id == run_id:
                            self._phase = "FAILED"
                            self._error = "patrol readiness timeout; see {}".format(
                                self._run_dir)

    def _update_observed_readiness(self, started_at_ms):
        snapshot, unused_generation = self.hub.snapshot()
        del unused_generation
        map_ready = False
        online = []
        if snapshot is not None:
            map_ready = any(item.get("source_id") == 7001 and
                item.get("map_id") == 1 and item.get("revision", 0) >= 2 and
                item.get("complete") is True and
                isinstance(item.get("timestamp_ms"), int) and
                started_at_ms is not None and item["timestamp_ms"] >= started_at_ms
                for item in snapshot.get("environment_maps", []))
            for uav in snapshot.get("uavs", []):
                if (uav.get("uav_id") in (7201, 7202, 7203) and
                        uav.get("status") == "ONLINE" and
                        isinstance(uav.get("state_timestamp_ms"), int) and
                        started_at_ms is not None and
                        uav["state_timestamp_ms"] >= started_at_ms):
                    online.append(uav["uav_id"])
        online = sorted(set(online))
        with self._lock:
            self._map_ready = map_ready
            self._online_uav_ids = online
        return map_ready and online == [7201, 7202, 7203]

    def _end_run(self, error=None):
        with self._lock:
            resources, self._resources = self._resources, []
            stop_file = self._stop_file
            if resources:
                self._phase = "STOPPING"
        if resources and stop_file:
            try:
                with open(stop_file, "w", encoding="ascii") as marker:
                    marker.write("stop\n")
            except OSError:
                pass
        deadline = time.monotonic() + 5.0
        for resource in resources:
            remaining = max(0.0, deadline - time.monotonic())
            try:
                resource["process"].wait(timeout=remaining)
            except (OSError, subprocess.TimeoutExpired):
                pass
        retained = []
        for resource in resources:
            process = resource["process"]
            if process.poll() is None:
                try:
                    process.terminate()
                    process.wait(timeout=2.0)
                except (OSError, subprocess.TimeoutExpired):
                    try:
                        process.kill()
                        process.wait(timeout=1.0)
                    except (OSError, subprocess.TimeoutExpired):
                        retained.append(resource)
            if resource in retained:
                continue
            resource["log"].close()
            if os.path.isdir(resource["work_dir"]):
                for name in os.listdir(resource["work_dir"]):
                    if name.endswith(".ddslog"):
                        try:
                            shutil.copy2(os.path.join(resource["work_dir"], name),
                                         os.path.join(self._run_dir,
                                         resource["label"] + "-" + name))
                        except OSError:
                            pass
            shutil.rmtree(resource["work_dir"], ignore_errors=True)
        with self._lock:
            if retained:
                self._resources = retained
                self._phase = "FAILED"
                self._error = "managed patrol process did not exit; restart is blocked"
            elif error:
                self._phase = "FAILED"
                self._error = error
            elif resources:
                self._phase = "IDLE"
                self._error = None
            self._ready_deadline = None
            self._map_ready = False
            self._online_uav_ids = []
            self._stop_file = None
            if resources and not retained:
                self._run_id = None
                self._started_at_ms = None
                self._motion_start_at_ms = None
                self._incident_seed = None

    def stop(self):
        self._stop_event.set()
        with self._operation:
            self._end_run()
        if self._monitor is not None:
            self._monitor.join(timeout=2.0)
