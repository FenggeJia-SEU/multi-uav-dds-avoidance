#!/usr/bin/env python3
"""Launch the surveyed map publisher and all three patrol DDS processes."""

import argparse
import dataclasses
import json
import os
import subprocess
import sys
import time
from typing import List
from urllib.parse import urlparse
from urllib.request import urlopen


@dataclasses.dataclass(frozen=True)
class ChildSpec:
    name: str
    command: List[str]
    ready_marker: str


def build_child_specs(map_executable: str, patrol_executable: str,
                      domain_id: int, start_at_ms: int,
                      incident_seed: int = 1) -> List[ChildSpec]:
    specs = [ChildSpec(
        "environment-map",
        [map_executable, "--domain-id", str(domain_id),
         "--incident-seed", str(incident_seed)],
        "[ENVIRONMENT-MAP] source=",
    )]
    for slot in range(3):
        uav_id = 7201 + slot
        specs.append(ChildSpec(
            "uav-{}".format(uav_id),
            [patrol_executable,
             "--domain-id", str(domain_id),
             "--uav-id", str(uav_id),
             "--slot-index", str(slot),
             "--start-at-ms", str(start_at_ms),
             "--incident-seed", str(incident_seed),
             "--synthetic-perception"],
            "map complete; whole-table coverage route ready",
        ))
    return specs


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Launch one map publisher and three unique sand-table patrol DDS nodes")
    parser.add_argument("--map-executable", required=True)
    parser.add_argument("--patrol-executable", required=True)
    parser.add_argument("--domain-id", type=int, default=93)
    parser.add_argument("--start-delay-ms", type=int, default=12000,
                        help="shared motion start delay (default: 12000)")
    parser.add_argument("--launch-stagger-ms", type=int, default=600,
                        help="delay between patrol process starts (default: 600)")
    parser.add_argument("--ready-timeout-ms", type=int, default=20000)
    parser.add_argument("--gateway-snapshot-url",
                        help="optional live gateway snapshot used to verify 3/3 ONLINE")
    parser.add_argument("--log-dir")
    parser.add_argument("--incident-seed", type=int,
                        help="shared reproducible fire seed; default uses current time")
    args = parser.parse_args(argv)
    if not 0 <= args.domain_id <= 230:
        parser.error("--domain-id must be in [0, 230]")
    if args.start_delay_ms < 5000:
        parser.error("--start-delay-ms must be at least 5000")
    if not 0 <= args.launch_stagger_ms <= 5000:
        parser.error("--launch-stagger-ms must be in [0, 5000]")
    if args.ready_timeout_ms < 1000:
        parser.error("--ready-timeout-ms must be at least 1000")
    if args.incident_seed is not None and args.incident_seed <= 0:
        parser.error("--incident-seed must be positive")
    if args.gateway_snapshot_url:
        parsed = urlparse(args.gateway_snapshot_url)
        if (parsed.scheme != "http" or parsed.hostname not in ("127.0.0.1", "localhost")
                or parsed.username or parsed.password
                or parsed.path != "/api/v1/snapshot"):
            parser.error("--gateway-snapshot-url must be a loopback HTTP /api/v1/snapshot URL")
    for option, path in (("--map-executable", args.map_executable),
                         ("--patrol-executable", args.patrol_executable)):
        if not os.path.isfile(path):
            parser.error("{} does not exist: {}".format(option, path))
    return args


def log_contains(path: str, marker: str) -> bool:
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as stream:
            return marker in stream.read()
    except OSError:
        return False


def tail(path: str, line_count: int = 12) -> str:
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as stream:
            return "".join(stream.readlines()[-line_count:]).strip()
    except OSError as error:
        return "cannot read log: {}".format(error)


def online_patrol_uav_ids(snapshot) -> List[int]:
    if not isinstance(snapshot, dict) or not isinstance(snapshot.get("uavs"), list):
        return []
    return sorted(uav.get("uav_id") for uav in snapshot["uavs"]
                  if isinstance(uav, dict) and uav.get("status") == "ONLINE"
                  and uav.get("uav_id") in (7201, 7202, 7203))


def moving_patrol_uav_ids(snapshot) -> List[int]:
    if not isinstance(snapshot, dict) or not isinstance(snapshot.get("uavs"), list):
        return []
    result = []
    for uav in snapshot["uavs"]:
        if (not isinstance(uav, dict) or uav.get("status") != "ONLINE"
                or uav.get("uav_id") not in (7201, 7202, 7203)):
            continue
        velocity = uav.get("velocity_enu_mps")
        if not isinstance(velocity, dict):
            continue
        values = [velocity.get(axis) for axis in ("east", "north", "up")]
        if (all(isinstance(value, (int, float)) for value in values)
                and sum(value * value for value in values) >= 0.05 * 0.05):
            result.append(uav["uav_id"])
    return sorted(result)


def wait_for_gateway_fleet(url: str, timeout_s: float, require_moving=False) -> List[int]:
    deadline = time.monotonic() + timeout_s
    last_seen = []
    while time.monotonic() < deadline:
        try:
            with urlopen(url, timeout=1.0) as response:
                snapshot = json.loads(response.read().decode("utf-8"))
                last_seen = (moving_patrol_uav_ids(snapshot) if require_moving
                             else online_patrol_uav_ids(snapshot))
            if last_seen == [7201, 7202, 7203]:
                return last_seen
        except (OSError, ValueError, json.JSONDecodeError):
            pass
        time.sleep(0.25)
    return last_seen


def stop_children(children):
    # Ctrl+C is delivered to all processes sharing this console. Give the C++
    # nodes time to run their DDS stop path before terminating any survivor.
    deadline = time.monotonic() + 6.0
    for _, process, _ in children:
        remaining = max(0.0, deadline - time.monotonic())
        if process.poll() is None:
            try:
                process.wait(timeout=remaining)
            except subprocess.TimeoutExpired:
                pass
    for _, process, _ in children:
        if process.poll() is None:
            process.terminate()
    for _, process, _ in children:
        if process.poll() is None:
            try:
                process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                process.kill()


def run(args) -> int:
    stamp = "{}-{:03d}".format(
        time.strftime("%Y%m%d-%H%M%S"), int(time.time() * 1000) % 1000)
    log_dir = os.path.abspath(args.log_dir or os.path.join(
        os.path.dirname(os.path.abspath(args.patrol_executable)),
        "sand-table-patrol-{}".format(stamp)))
    os.makedirs(log_dir, exist_ok=False)
    start_at_ms = int(time.time() * 1000) + args.start_delay_ms
    incident_seed = args.incident_seed or max(1, int(time.time_ns() & 0x1fffffffffffff))
    specs = build_child_specs(os.path.abspath(args.map_executable),
                              os.path.abspath(args.patrol_executable),
                              args.domain_id, start_at_ms, incident_seed)
    children = []
    print("[SAND-TABLE-LAUNCHER] logs={}".format(log_dir), flush=True)
    print("[SAND-TABLE-LAUNCHER] shared_start_at_ms={}".format(start_at_ms), flush=True)
    print("[SAND-TABLE-LAUNCHER] incident_seed={}".format(incident_seed), flush=True)
    try:
        for index, spec in enumerate(specs):
            log_path = os.path.join(log_dir, "{}.log".format(spec.name))
            with open(log_path, "w", encoding="utf-8") as log_stream:
                process = subprocess.Popen(
                    spec.command,
                    cwd=os.path.dirname(spec.command[0]),
                    stdout=log_stream,
                    stderr=subprocess.STDOUT,
                    shell=False,
                )
            children.append((spec, process, log_path))
            print("[SAND-TABLE-LAUNCHER] started {} pid={} log={}".format(
                spec.name, process.pid, log_path), flush=True)
            if index == 0:
                time.sleep(1.2)
            elif index + 1 < len(specs):
                time.sleep(args.launch_stagger_ms / 1000.0)
            if process.poll() is not None:
                raise RuntimeError("{} exited with code {}\n{}".format(
                    spec.name, process.returncode, tail(log_path)))

        ready_deadline = time.monotonic() + args.ready_timeout_ms / 1000.0
        while time.monotonic() < ready_deadline:
            failed = [(spec, process, path) for spec, process, path in children
                      if process.poll() is not None]
            if failed:
                spec, process, path = failed[0]
                raise RuntimeError("{} exited with code {}\n{}".format(
                    spec.name, process.returncode, tail(path)))
            if all(log_contains(path, spec.ready_marker)
                   for spec, _, path in children):
                print("[SAND-TABLE-LAUNCHER] ready: map + UAV-7201/7202/7203 (4/4)",
                      flush=True)
                break
            time.sleep(0.2)
        else:
            missing = [spec.name for spec, _, path in children
                       if not log_contains(path, spec.ready_marker)]
            raise RuntimeError("readiness timeout; missing={} logs={}".format(
                ",".join(missing), log_dir))

        if args.gateway_snapshot_url:
            online_ids = wait_for_gateway_fleet(args.gateway_snapshot_url, 10.0)
            if online_ids != [7201, 7202, 7203]:
                raise RuntimeError("live gateway did not observe 3/3 ONLINE; seen={} url={}".format(
                    online_ids, args.gateway_snapshot_url))
            print("[SAND-TABLE-LAUNCHER] gateway verified ONLINE=[7201,7202,7203]",
                  flush=True)
            motion_timeout_s = max(0.0, (start_at_ms - int(time.time() * 1000)) / 1000.0) + 8.0
            moving_ids = wait_for_gateway_fleet(
                args.gateway_snapshot_url, motion_timeout_s, require_moving=True)
            if moving_ids != [7201, 7202, 7203]:
                raise RuntimeError("live gateway did not observe 3/3 moving; seen={} logs={}".format(
                    moving_ids, log_dir))
            print("[SAND-TABLE-LAUNCHER] gateway verified MOVING=[7201,7202,7203]",
                  flush=True)

        while True:
            for spec, process, path in children:
                code = process.poll()
                if code is not None:
                    raise RuntimeError("{} exited with code {}\n{}".format(
                        spec.name, code, tail(path)))
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("[SAND-TABLE-LAUNCHER] Ctrl+C received; waiting for DDS cleanup", flush=True)
        return 0
    except RuntimeError as error:
        print("[SAND-TABLE-LAUNCHER] FAILED: {}".format(error), file=sys.stderr, flush=True)
        return 1
    finally:
        stop_children(children)


def main(argv=None) -> int:
    return run(parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
