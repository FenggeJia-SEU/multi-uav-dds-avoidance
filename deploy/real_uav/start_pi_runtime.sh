#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "Usage: $0 --uav-id 1|2|3 --windows-ip <IPv4> --repo-root <path> --build-dir <path> [--profile <json>] [--mode dry-run|zero-output|flight] [--log-dir <path>] [--acknowledge-vendor-mixed-control-risk]"
}

uav_id=""
windows_ip=""
repo_root=""
build_dir=""
profile=""
mode="dry-run"
log_dir=""
acknowledged=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --uav-id) uav_id="${2:-}"; shift 2 ;;
    --windows-ip) windows_ip="${2:-}"; shift 2 ;;
    --repo-root) repo_root="${2:-}"; shift 2 ;;
    --build-dir) build_dir="${2:-}"; shift 2 ;;
    --profile) profile="${2:-}"; shift 2 ;;
    --mode) mode="${2:-}"; shift 2 ;;
    --log-dir) log_dir="${2:-}"; shift 2 ;;
    --acknowledge-vendor-mixed-control-risk) acknowledged=1; shift ;;
    --help|-h) usage; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ ! "$uav_id" =~ ^[123]$ || -z "$windows_ip" || -z "$repo_root" || -z "$build_dir" ]]; then
  usage >&2
  exit 2
fi
if [[ "$mode" != "dry-run" && "$mode" != "zero-output" && "$mode" != "flight" ]]; then
  echo "Mode must be dry-run, zero-output or flight." >&2
  exit 2
fi
if [[ "$mode" == "flight" && "$acknowledged" -ne 1 ]]; then
  echo "Flight mode requires --acknowledge-vendor-mixed-control-risk after the propeller-off mixed-control test is approved." >&2
  exit 2
fi

repo_root="$(cd "$repo_root" && pwd)"
if [[ -z "$profile" ]]; then
  profile="$repo_root/deploy/real_uav/fanciswarm_lab.json"
fi
if [[ -z "$log_dir" ]]; then
  log_dir="$repo_root/out/real-uav/pi-uav${uav_id}"
fi
mkdir -p "$log_dir"
log_file="$log_dir/pi-uav${uav_id}.log"

python3 "$repo_root/tools/real_uav_deployment.py" validate --profile "$profile"

profile_value() {
  python3 - "$profile" "$uav_id" "$1" <<'PY'
import json
import sys
with open(sys.argv[1], encoding="utf-8") as stream:
    profile = json.load(stream)
uav_id = int(sys.argv[2])
key = sys.argv[3]
aircraft = next(item for item in profile["aircraft"] if item["uav_id"] == uav_id)
print(aircraft[key])
PY
}

pi_ip="$(profile_value raspberry_pi_ip)"
ros_domain_id="$(profile_value ros_domain_id)"
odom_topic="$(profile_value odometry_topic)"
mission_topic="$(profile_value mission_topic)"
expected_frame_id="$(profile_value expected_frame_id)"
state_port="$(profile_value state_udp_port)"
command_port="$(profile_value command_udp_port)"

readarray -t safety_values < <(python3 - "$profile" <<'PY'
import json
import sys
with open(sys.argv[1], encoding="utf-8") as stream:
    safety = json.load(stream)["safety"]
for key in ("maximum_horizontal_speed_mps", "maximum_vertical_speed_mps",
            "maximum_horizontal_position_m", "minimum_up_m", "maximum_up_m"):
    print(safety[key])
PY
)
max_horizontal_speed="${safety_values[0]}"
max_vertical_speed="${safety_values[1]}"
max_horizontal_position="${safety_values[2]}"
min_up="${safety_values[3]}"
max_up="${safety_values[4]}"

readarray -t contract_values < <(python3 - "$profile" <<'PY'
import json
import sys
with open(sys.argv[1], encoding="utf-8") as stream:
    profile = json.load(stream)
print(profile["coordinates"]["uplink_position_axes"])
print(profile["coordinates"]["uplink_velocity_axes"])
print(profile["runtime"]["command_freshness"]["maximum_ms"])
PY
)
position_axes="${contract_values[0]}"
velocity_axes="${contract_values[1]}"
max_validity_ms="${contract_values[2]}"

if [[ -r /opt/ros/humble/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
else
  echo "ROS 2 Humble setup not found." >&2
  exit 1
fi
export ROS_DOMAIN_ID="$ros_domain_id"

if ! ping -c 1 -W 2 "$windows_ip" >/dev/null; then
  echo "Windows host $windows_ip is unreachable." >&2
  exit 1
fi
if [[ "$pi_ip" != "$(hostname -I | tr ' ' '\n' | sed '/^$/d' | head -n 1)" ]] &&
   ! hostname -I | tr ' ' '\n' | grep -Fxq "$pi_ip"; then
  echo "Configured Pi IP $pi_ip is not assigned to this host." >&2
  exit 1
fi
if [[ "$(ros2 topic type "$odom_topic" 2>/dev/null || true)" != "nav_msgs/msg/Odometry" ]]; then
  echo "Required Odometry topic/type missing: $odom_topic nav_msgs/msg/Odometry" >&2
  exit 1
fi
if [[ "$(ros2 topic type "$mission_topic" 2>/dev/null || true)" != "std_msgs/msg/Float32MultiArray" ]]; then
  echo "Required mission topic/type missing: $mission_topic std_msgs/msg/Float32MultiArray" >&2
  exit 1
fi
if [[ ! -x "$build_dir/real_uav_ros2_command_adapter" ]]; then
  echo "Missing executable: $build_dir/real_uav_ros2_command_adapter" >&2
  exit 1
fi

{
  echo "[SESSION] uav_id=$uav_id mode=$mode pi_ip=$pi_ip windows_ip=$windows_ip"
  echo "[PREFLIGHT] ros_domain_id=$ROS_DOMAIN_ID odometry=$odom_topic mission=$mission_topic passed=1"
} | tee -a "$log_file"

adapter=(
  "$build_dir/real_uav_ros2_command_adapter"
  --uav-id "$uav_id"
  --listen-port "$command_port"
  --source-address "$windows_ip"
  --max-horizontal-speed-mps "$max_horizontal_speed"
  --max-vertical-speed-mps "$max_vertical_speed"
  --max-validity-ms "$max_validity_ms"
  --max-horizontal-position-m "$max_horizontal_position"
  --min-up-m "$min_up"
  --max-up-m "$max_up"
  --odometry-topic "$odom_topic"
  --mission-topic "$mission_topic"
  --duration-ms 30000
)
if [[ "$mode" == "zero-output" ]]; then
  adapter+=(--enable-real-output)
elif [[ "$mode" == "flight" ]]; then
  adapter+=(--enable-real-output --allow-nonzero-output)
fi

uplink=(
  python3 "$repo_root/tools/ros2_udp_state_bridge.py"
  --source-ip "$pi_ip"
  --windows-ip "$windows_ip"
  --udp-port "$state_port"
  --uav-id "$uav_id"
  --odom-topic "$odom_topic"
  --position-axes "$position_axes"
  --velocity-axes "$velocity_axes"
  --expected-frame-id "$expected_frame_id"
)

uplink_pid=""
adapter_pid=""
cleanup() {
  trap - INT TERM EXIT
  if [[ -n "$uplink_pid" ]] && kill -0 "$uplink_pid" 2>/dev/null; then
    kill -INT "$uplink_pid" 2>/dev/null || true
  fi
  if [[ -n "$adapter_pid" ]] && kill -0 "$adapter_pid" 2>/dev/null; then
    kill -INT "$adapter_pid" 2>/dev/null || true
  fi
  [[ -z "$uplink_pid" ]] || wait "$uplink_pid" 2>/dev/null || true
  [[ -z "$adapter_pid" ]] || wait "$adapter_pid" 2>/dev/null || true
  echo "[SESSION] stopped uav_id=$uav_id" | tee -a "$log_file"
}
trap cleanup INT TERM EXIT

stdbuf -oL -eL "${adapter[@]}" >>"$log_file" 2>&1 &
adapter_pid=$!
stdbuf -oL -eL "${uplink[@]}" >>"$log_file" 2>&1 &
uplink_pid=$!

wait "$adapter_pid"
adapter_status=$?
adapter_pid=""
exit "$adapter_status"
