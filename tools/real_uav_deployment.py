#!/usr/bin/env python3
"""Validate, render and verify the FanciSwarm three-UAV deployment."""

import argparse
import hashlib
import ipaddress
import json
import math
import re
import sys
from pathlib import Path


STATE_PATTERN = re.compile(
    r"\[STATE\] uav_id=(\d+).*position_enu_m=\("
    r"([-+0-9.eE]+),([-+0-9.eE]+),([-+0-9.eE]+)\)")
COMMAND_PATTERN = re.compile(
    r"\[COMMAND\] uav_id=(\d+).*velocity_enu_mps=\("
    r"([-+0-9.eE]+),([-+0-9.eE]+),([-+0-9.eE]+)\)")


def load_profile(path):
    profile_path = Path(path)
    with profile_path.open("r", encoding="utf-8") as stream:
        return json.load(stream), profile_path


def _finite_number(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


def _vector(value):
    return (isinstance(value, list) and len(value) == 3 and
            all(_finite_number(component) for component in value))


def validate_profile(profile):
    errors = []
    if profile.get("schema_version") != "real-uav-deployment/1":
        errors.append("unsupported schema_version")
    if profile.get("flight_claim_status") != "requires_hardware_run":
        errors.append("flight_claim_status must remain requires_hardware_run")

    domain = profile.get("dds_domain_id")
    if not isinstance(domain, int) or not 0 <= domain <= 230:
        errors.append("dds_domain_id must be in 0..230")
    if not isinstance(profile.get("mission_id"), int) or profile["mission_id"] <= 0:
        errors.append("mission_id must be positive")

    coordinates = profile.get("coordinates", {})
    expected_coordinates = {
        "fanciswarm_uwb_frame": "X_NORTH_Y_EAST_Z_UP",
        "dds_frame": "ENU_EAST_NORTH_UP",
        "uplink_position_axes": "+y,+x,+z",
        "uplink_velocity_axes": "+y,+x,+z",
        "downlink_velocity_axes": "+north,+east,+up",
    }
    for key, expected in expected_coordinates.items():
        if coordinates.get(key) != expected:
            errors.append(f"coordinates.{key} must be {expected}")

    runtime = profile.get("runtime", {})
    period = runtime.get("formation_lease_period_ms")
    duration = runtime.get("formation_lease_duration_ms")
    if (not isinstance(period, int) or not isinstance(duration, int) or
            period <= 0 or duration <= period or duration > 5000):
        errors.append("formation lease must satisfy 0 < period < duration <= 5000")
    freshness = runtime.get("command_freshness", {})
    minimum_age = freshness.get("minimum_ms")
    initial_age = freshness.get("initial_ms")
    maximum_age = freshness.get("maximum_ms")
    if (freshness.get("adaptive") is not True or
            not all(isinstance(value, int)
                    for value in (minimum_age, initial_age, maximum_age)) or
            not 0 < minimum_age <= initial_age <= maximum_age <= 300):
        errors.append(
            "adaptive command freshness must satisfy 0 < minimum <= initial <= maximum <= 300 ms")

    safety = profile.get("safety", {})
    required_positive = (
        "horizontal_warning_m", "minimum_planning_distance_m",
        "vertical_warning_m", "maximum_planning_distance_m",
        "maximum_horizontal_speed_mps", "maximum_vertical_speed_mps",
        "maximum_horizontal_position_m", "maximum_up_m",
        "maximum_state_age_ms")
    for key in required_positive:
        if not _finite_number(safety.get(key)) or safety[key] <= 0:
            errors.append(f"safety.{key} must be positive")
    if (_finite_number(safety.get("minimum_up_m")) and
            _finite_number(safety.get("maximum_up_m")) and
            safety["minimum_up_m"] >= safety["maximum_up_m"]):
        errors.append("safety altitude envelope is empty")
    if (safety.get("horizontal_warning_m", 0) < 1.5 or
            safety.get("minimum_planning_distance_m", 0) < 1.0 or
            safety.get("vertical_warning_m", 0) < 1.0):
        errors.append("reviewed real-flight safety floors were reduced")

    aircraft = profile.get("aircraft")
    if not isinstance(aircraft, list) or len(aircraft) != 3:
        errors.append("exactly three aircraft are required")
        aircraft = []
    ids, controllers, ports, addresses = set(), set(), set(), set()
    expected_pi = {1: "192.168.1.133", 2: "192.168.1.143", 3: "192.168.1.144"}
    for item in aircraft:
        uav_id = item.get("uav_id")
        if not isinstance(uav_id, int) or uav_id <= 0 or uav_id in ids:
            errors.append("aircraft uav_id must be unique and positive")
            continue
        ids.add(uav_id)
        controller = item.get("controller_id")
        if (not isinstance(controller, int) or controller <= 0 or
                controller == uav_id or controller in controllers):
            errors.append(f"UAV{uav_id} controller_id is invalid or duplicated")
        controllers.add(controller)
        for key in ("state_udp_port", "command_udp_port"):
            port = item.get(key)
            if not isinstance(port, int) or not 1024 <= port <= 65535 or port in ports:
                errors.append(f"UAV{uav_id} {key} is invalid or duplicated")
            ports.add(port)
        address = item.get("raspberry_pi_ip")
        try:
            parsed = ipaddress.ip_address(address)
            if not parsed.is_private or parsed.version != 4 or address in addresses:
                errors.append(f"UAV{uav_id} Raspberry Pi address is not unique private IPv4")
        except ValueError:
            errors.append(f"UAV{uav_id} Raspberry Pi address is invalid")
        addresses.add(address)
        if expected_pi.get(uav_id) != address:
            errors.append(f"UAV{uav_id} Raspberry Pi address differs from lab inventory")
        if item.get("role") not in ("leader", "follower"):
            errors.append(f"UAV{uav_id} role is invalid")
        for key in ("odometry_topic", "mission_topic"):
            topic = item.get(key)
            if not isinstance(topic, str) or not topic.startswith("/"):
                errors.append(f"UAV{uav_id} {key} must be an absolute ROS topic")
        ros_domain = item.get("ros_domain_id")
        if not isinstance(ros_domain, int) or not 0 <= ros_domain <= 232:
            errors.append(f"UAV{uav_id} ros_domain_id is invalid")

    leader = profile.get("leader_uav_id")
    leader_items = [item for item in aircraft if item.get("role") == "leader"]
    if leader not in ids or len(leader_items) != 1 or leader_items[0].get("uav_id") != leader:
        errors.append("leader_uav_id must identify the single leader aircraft")

    task = profile.get("task", {})
    if not _vector(task.get("leader_relative_goal_enu_m")):
        errors.append("task leader relative goal must be a finite ENU vector")
    guidance_speed = task.get("guidance_speed_mps")
    if (not _finite_number(guidance_speed) or guidance_speed <= 0 or
            guidance_speed > safety.get("maximum_horizontal_speed_mps", 0)):
        errors.append("task guidance speed exceeds the safety envelope")
    followers = task.get("followers")
    if not isinstance(followers, list) or len(followers) != 2:
        errors.append("task must contain exactly two followers")
        followers = []
    positions = {leader: [0.0, 0.0, 0.0]}
    follower_ids = set()
    for follower in followers:
        follower_id = follower.get("uav_id")
        offset = follower.get("offset_enu_m")
        if follower_id in follower_ids or follower_id == leader or follower_id not in ids:
            errors.append("task follower IDs must be unique non-leader aircraft")
        follower_ids.add(follower_id)
        if not _vector(offset):
            errors.append(f"UAV{follower_id} formation offset must be a finite ENU vector")
        else:
            positions[follower_id] = offset
    if follower_ids != ids - {leader}:
        errors.append("task followers do not match aircraft inventory")
    minimum = safety.get("horizontal_warning_m", float("inf"))
    values = list(positions.items())
    for index, (first_id, first) in enumerate(values):
        for second_id, second in values[index + 1:]:
            horizontal = math.hypot(first[0] - second[0], first[1] - second[1])
            if horizontal < minimum:
                errors.append(
                    f"formation UAV{first_id}/UAV{second_id} separation {horizontal:.3f} m "
                    f"is below {minimum:.3f} m")
    return errors


def _command(executable, *arguments):
    return [str(executable)] + [str(argument) for argument in arguments]


def render_plan(profile, profile_path, windows_ip, repo_root, build_dir, mode):
    parsed_windows_ip = ipaddress.ip_address(windows_ip)
    if (parsed_windows_ip.version != 4 or not parsed_windows_ip.is_private or
            parsed_windows_ip.is_multicast or parsed_windows_ip.is_unspecified):
        raise ValueError("Windows address must be a private unicast IPv4")
    root = Path(repo_root)
    build = Path(build_dir)
    safety = profile["safety"]
    task = profile["task"]
    runtime = profile["runtime"]
    coordinates = profile["coordinates"]
    freshness = runtime["command_freshness"]
    domain = profile["dds_domain_id"]
    leader = profile["leader_uav_id"]
    followers = {item["uav_id"]: item for item in task["followers"]}
    plan = {
        "profile": str(profile_path),
        "profile_sha256": hashlib.sha256(profile_path.read_bytes()).hexdigest(),
        "mode": mode,
        "windows_ip": windows_ip,
        "raspberry_pi": [],
        "windows": []
    }
    for aircraft in profile["aircraft"]:
        uav_id = aircraft["uav_id"]
        plan["raspberry_pi"].append({
            "uav_id": uav_id,
            "raspberry_pi_ip": aircraft["raspberry_pi_ip"],
            "ros_domain_id": aircraft["ros_domain_id"],
            "preflight_topics": [aircraft["odometry_topic"], aircraft["mission_topic"]],
            "state_uplink": _command(
                "python3", root / "tools/ros2_udp_state_bridge.py",
                "--source-ip", aircraft["raspberry_pi_ip"],
                "--windows-ip", windows_ip,
                "--udp-port", aircraft["state_udp_port"],
                "--uav-id", uav_id,
                "--odom-topic", aircraft["odometry_topic"],
                "--position-axes", coordinates["uplink_position_axes"],
                "--velocity-axes", coordinates["uplink_velocity_axes"],
                "--expected-frame-id", aircraft["expected_frame_id"]),
            "command_adapter": _command(
                build / "real_uav_ros2_command_adapter",
                "--uav-id", uav_id,
                "--listen-port", aircraft["command_udp_port"],
                "--source-address", windows_ip,
                "--max-horizontal-speed-mps", safety["maximum_horizontal_speed_mps"],
                "--max-vertical-speed-mps", safety["maximum_vertical_speed_mps"],
                "--max-validity-ms", freshness["maximum_ms"],
                "--max-horizontal-position-m", safety["maximum_horizontal_position_m"],
                "--min-up-m", safety["minimum_up_m"],
                "--max-up-m", safety["maximum_up_m"],
                "--odometry-topic", aircraft["odometry_topic"],
                "--mission-topic", aircraft["mission_topic"],
                "--duration-ms", runtime["duration_ms"] + 6000) +
                ((["--enable-real-output", "--allow-nonzero-output"]
                  if mode == "flight" else ["--enable-real-output"])
                 if mode != "dry-run" else [])
        })
        common = _command(
            build / "real_uav_avoidance_node.exe",
            "--uav-id", uav_id,
            "--controller-id", aircraft["controller_id"],
            "--domain-id", domain,
            "--horizontal-warning-m", safety["horizontal_warning_m"],
            "--minimum-planning-distance-m", safety["minimum_planning_distance_m"],
            "--vertical-warning-m", safety["vertical_warning_m"],
            "--maximum-planning-distance-m", safety["maximum_planning_distance_m"],
            "--max-horizontal-speed-mps", safety["maximum_horizontal_speed_mps"],
            "--max-state-age-ms", safety["maximum_state_age_ms"],
            "--guidance-position-gain", task["position_gain_per_s"],
            "--guidance-max-speed-mps", task["guidance_speed_mps"],
            "--arrival-tolerance-m", task["arrival_tolerance_m"],
            "--loop-period-ms", runtime["loop_period_ms"],
            "--duration-ms", runtime["duration_ms"] + 4000,
            "--require-mission-start")
        if uav_id == leader:
            goal = task["leader_relative_goal_enu_m"]
            common += ["--guidance", "relative-goal", "--goal-east-m", str(goal[0]),
                       "--goal-north-m", str(goal[1]), "--goal-up-m", str(goal[2])]
        else:
            common += ["--guidance", "formation", "--leader-id", str(leader)]
        plan["windows"].append({"name": f"avoidance-uav{uav_id}", "argv": common})

        if mode != "dry-run":
            sink = _command(
                build / "real_uav_zrdds_udp_command_sender.exe",
                "--uav-id", uav_id, "--source-address", windows_ip,
                "--destination-address", aircraft["raspberry_pi_ip"],
                "--destination-port", aircraft["command_udp_port"],
                "--max-horizontal-speed-mps", safety["maximum_horizontal_speed_mps"],
                "--max-vertical-speed-mps", safety["maximum_vertical_speed_mps"],
                "--min-age-ms", freshness["minimum_ms"],
                "--initial-age-ms", freshness["initial_ms"],
                "--max-age-ms", freshness["maximum_ms"],
                "--domain-id", domain, "--duration-ms", runtime["duration_ms"] + 5000)
        else:
            sink = _command(
                build / "real_uav_zrdds_command_dry_run.exe",
                "--uav-id", uav_id,
                "--max-horizontal-speed-mps", safety["maximum_horizontal_speed_mps"],
                "--max-vertical-speed-mps", safety["maximum_vertical_speed_mps"],
                "--min-age-ms", freshness["minimum_ms"],
                "--initial-age-ms", freshness["initial_ms"],
                "--max-age-ms", freshness["maximum_ms"],
                "--domain-id", domain, "--duration-ms", runtime["duration_ms"] + 5000)
        plan["windows"].append({"name": f"egress-uav{uav_id}", "argv": sink})
        bridge = _command(
            build / "real_uav_udp_zrdds_bridge.exe",
            "--uav-id", uav_id, "--domain-id", domain,
            "--listen-address", windows_ip,
            "--listen-port", aircraft["state_udp_port"],
            "--source-address", aircraft["raspberry_pi_ip"],
            "--max-horizontal-position-m", safety["maximum_horizontal_position_m"],
            "--min-up-m", safety["minimum_up_m"],
            "--max-up-m", safety["maximum_up_m"],
            "--max-horizontal-speed-mps", safety["maximum_horizontal_speed_mps"] * 4,
            "--max-vertical-speed-mps", safety["maximum_vertical_speed_mps"] * 4)
        plan["windows"].append({"name": f"bridge-uav{uav_id}", "argv": bridge})

    supervisor = _command(
        build / "real_uav_task_supervisor.exe",
        "--leader-id", leader, "--mission-id", profile["mission_id"],
        "--domain-id", domain, "--discovery-ms", runtime["dds_discovery_ms"],
        "--lease-period-ms", runtime["formation_lease_period_ms"],
        "--lease-duration-ms", runtime["formation_lease_duration_ms"],
        "--formation-speed-mps", task["guidance_speed_mps"],
        "--duration-ms", runtime["duration_ms"])
    for follower_id in sorted(followers):
        offset = followers[follower_id]["offset_enu_m"]
        supervisor += ["--follower", f"{follower_id}:{offset[0]}:{offset[1]}:{offset[2]}"]
    plan["windows"].append({"name": "supervisor", "argv": supervisor})
    return plan


def _read_log(session_dir, name, failures):
    path = session_dir / name
    if not path.is_file():
        failures.append(f"missing {name}")
        return ""
    return path.read_text(encoding="utf-8", errors="replace")


def _read_optional_log(session_dir, name):
    path = session_dir / name
    if not path.is_file():
        return ""
    return path.read_text(encoding="utf-8", errors="replace")


def verify_evidence(profile, profile_path, session_dir, mode):
    failures = []
    session_file = session_dir / "session.json"
    session = {}
    if session_file.is_file():
        try:
            session = json.loads(session_file.read_text(encoding="utf-8-sig"))
        except (ValueError, OSError) as error:
            failures.append(f"invalid session.json: {error}")
    else:
        failures.append("missing session.json")
    if session.get("mode") != mode:
        failures.append("session mode does not match verifier mode")
    if session.get("profile_sha256") != hashlib.sha256(profile_path.read_bytes()).hexdigest():
        failures.append("session profile hash does not match current profile")
    if mode == "flight" and not (session.get("real_output_enabled") is True and
                                  session.get("nonzero_output_enabled") is True):
        failures.append("flight session did not record both real-output gates")

    supervisor = _read_log(session_dir, "supervisor.out.log", failures)
    for marker in ("[MISSION] command=START published=1",
                   "[MISSION] command=ABORT published=1",
                   "[FORMATION] stop_leases_published=1"):
        if marker not in supervisor:
            failures.append(f"supervisor missing marker: {marker}")

    per_aircraft = {}
    for aircraft in profile["aircraft"]:
        uav_id = aircraft["uav_id"]
        bridge = _read_log(session_dir, f"bridge-uav{uav_id}.out.log", failures)
        avoidance = _read_log(session_dir, f"avoidance-uav{uav_id}.out.log", failures)
        egress = _read_log(session_dir, f"egress-uav{uav_id}.out.log", failures)
        pi_log = _read_log(session_dir, f"pi-uav{uav_id}.log", failures)
        bridge += _read_optional_log(session_dir, f"bridge-uav{uav_id}.err.log")
        avoidance += _read_optional_log(session_dir, f"avoidance-uav{uav_id}.err.log")
        egress += _read_optional_log(session_dir, f"egress-uav{uav_id}.err.log")
        checks = {
            "state_bridge": "Published UAV_STATE samples:" in bridge,
            "mission_running": "[MISSION] state=RUNNING" in avoidance,
            "mission_aborted": "[MISSION] state=ABORTED" in avoidance,
            "task_tracking": (("[TASK] guidance_status=goal_tracking" in avoidance)
                              if aircraft["role"] == "leader" else
                              ("[TASK] guidance_status=formation_tracking" in avoidance)),
            "egress": (("[UDP] sent command timestamp=" in egress) if mode == "flight"
                       else ("[DRY-RUN]" in egress or "command" in egress.lower())),
            "adaptive_freshness": ("adaptive_validity=true" in egress and
                                   "validity_window_ms=" in egress),
            "pi_udp_receive": "[UDP] accepted source=" in pi_log,
            "pi_adapter_fresh": "[ADAPTER] status=published resolution=fresh" in pi_log,
            "pi_shutdown_stop": (("[SAFETY] shutdown_stop=published" in pi_log)
                                 if mode == "flight" else
                                 ("[DRY-RUN] would_publish" in pi_log))
        }
        states = [(float(match.group(2)), float(match.group(3)), float(match.group(4)))
                  for match in STATE_PATTERN.finditer(avoidance)
                  if int(match.group(1)) == uav_id]
        displacement = 0.0
        if states:
            first = states[0]
            displacement = max(math.sqrt(sum((value[index] - first[index]) ** 2
                                             for index in range(3)))
                               for value in states)
        checks["measured_motion"] = len(states) >= 2 and displacement >= 0.10
        commands = [(float(match.group(2)), float(match.group(3)), float(match.group(4)))
                    for match in COMMAND_PATTERN.finditer(avoidance)
                    if int(match.group(1)) == uav_id]
        checks["nonzero_command_output"] = any(
            math.sqrt(sum(component * component for component in command)) > 0.01
            for command in commands)
        checks["no_rejection_marker"] = not any(marker in bridge + egress + pi_log for marker in (
            "Rejected UDP state", "[UDP] rejected=", "[UDP] unexpected_source=",
            "send failed", "SocketError"))
        for check, passed in checks.items():
            if not passed:
                failures.append(f"UAV{uav_id} failed evidence check: {check}")
        per_aircraft[str(uav_id)] = {
            "checks": checks,
            "state_samples": len(states),
            "command_samples": len(commands),
            "maximum_measured_displacement_m": round(displacement, 6)
        }

    return {
        "schema_version": "real-uav-evidence/1",
        "deployment_name": profile["deployment_name"],
        "mode": mode,
        "profile_sha256": hashlib.sha256(profile_path.read_bytes()).hexdigest(),
        "passed": not failures,
        "flight_claim_eligible": mode == "flight" and not failures,
        "failures": failures,
        "aircraft": per_aircraft
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)
    validate = subparsers.add_parser("validate")
    validate.add_argument("--profile", required=True)
    plan = subparsers.add_parser("plan")
    plan.add_argument("--profile", required=True)
    plan.add_argument("--windows-ip", required=True)
    plan.add_argument("--repo-root", default=".")
    plan.add_argument("--build-dir", required=True)
    plan.add_argument("--mode", choices=("dry-run", "zero-output", "flight"),
                      default="dry-run")
    verify = subparsers.add_parser("verify-evidence")
    verify.add_argument("--profile", required=True)
    verify.add_argument("--session-dir", required=True)
    verify.add_argument("--mode", choices=("dry-run", "flight"), required=True)
    verify.add_argument("--report")
    arguments = parser.parse_args(argv)

    profile, profile_path = load_profile(arguments.profile)
    errors = validate_profile(profile)
    if errors:
        for error in errors:
            print(f"ERROR: {error}", file=sys.stderr)
        return 2
    if arguments.command == "validate":
        print(f"VALID profile={profile['deployment_name']} aircraft=3")
        return 0
    if arguments.command == "plan":
        try:
            rendered = render_plan(profile, profile_path, arguments.windows_ip,
                                   arguments.repo_root, arguments.build_dir,
                                   arguments.mode)
        except ValueError as error:
            print(f"ERROR: invalid Windows IPv4: {error}", file=sys.stderr)
            return 2
        print(json.dumps(rendered, ensure_ascii=False, indent=2))
        return 0

    result = verify_evidence(profile, profile_path, Path(arguments.session_dir),
                             arguments.mode)
    report_path = Path(arguments.report) if arguments.report else Path(
        arguments.session_dir) / "verification.json"
    report_path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                           encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
