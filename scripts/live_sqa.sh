#!/usr/bin/env bash
# Stationary check from the LEO camera over SSH to the full SQA ROS 2 node.
set -eo pipefail

if [[ $# -ne 3 && $# -ne 4 ]]; then
    echo 'Usage: bash scripts/live_sqa.sh WORKER_PORT SLAM_NODE CAMERA_YAML [RGBD_BRIDGE_PY]' >&2
    exit 2
fi
scripts=$(cd "$(dirname -- "$0")" && pwd)
port=$1
slam=$(realpath -e -- "$2")
camera=$(realpath -e -- "$3")
bridge=$(realpath -e -- "${4:-$scripts/leo_live_probe.py}")
core=${SQA_ROOT:-$HOME/SQA-SLAM-ROS2}
ws=${ROS_WS:-$HOME/ros2_ws}
car=${LEO_CAR:-b}
case "$car" in
    a|b) ;;
    *) echo 'Set LEO_CAR=a for car 1 or LEO_CAR=b for car 2.' >&2; exit 2 ;;
esac
ssh_alias="leo-lab-car-$car"
ssh_control=${LEO_SSH_CONTROL:-$HOME/.ssh/leo-car-$car-codex-control}
robot=${LEO_SSH_HOST:-eaibot@192.168.31.200}
assets=$(dirname -- "$bridge")
rgb_calibration="${LEO_RGB_CALIBRATION:-$assets/Astra_Pro_RGB_640x480.yaml}"
if [[ ! -r "$rgb_calibration" ]]; then
    echo 'Set LEO_RGB_CALIBRATION to the raw RGB calibration YAML for this camera.' >&2
    exit 2
fi
[[ $port =~ ^[0-9]+$ && -x "$slam" && -r "$camera" ]]
duration=${LEO_LIVE_SECONDS:-24}
if ! [[ $duration =~ ^[1-9][0-9]{0,2}$ ]] || (( duration < 10 || duration > 120 )); then
    echo 'LEO_LIVE_SECONDS must be an integer between 10 and 120.' >&2
    exit 2
fi
rate=${LEO_LIVE_RATE_HZ:-2}
if ! [[ $rate =~ ^([1-9]|10)$ ]]; then
    echo 'LEO_LIVE_RATE_HZ must be an integer between 1 and 10.' >&2
    exit 2
fi
export LEO_PROFILE_TIMING=${LEO_PROFILE_TIMING:-0}
if [[ $LEO_PROFILE_TIMING != 0 && $LEO_PROFILE_TIMING != 1 ]]; then
    echo 'LEO_PROFILE_TIMING must be 0 or 1.' >&2
    exit 2
fi
transport=${LEO_RGBD_COMPRESS:-0}
if [[ $LEO_PROFILE_TIMING == 1 && ( ${LEO_USE_ROBOT_CLOCK:-0} != 1 || ( $transport != 1 && $transport != jpeg ) ) ]]; then
    echo 'Timing profiling requires the robot clock and compressed transport.' >&2
    exit 2
fi
ssh_options=(-S "$ssh_control" -o BatchMode=yes -o "HostKeyAlias=$ssh_alias" -o ConnectTimeout=4)
ssh "${ssh_options[@]}" -O check "$robot"

source "$core/environment.bash"
source "$ws/install/setup.bash"
if [[ ${LEO_LIVE_RMW:-} == rmw_fastrtps_cpp ]]; then
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1
    export LEO_WAIT_FOR_RGBD_SUBSCRIBERS=1
elif [[ -n ${LEO_LIVE_RMW:-} ]]; then
    echo 'Use rmw_fastrtps_cpp for the alternate local transport, or omit LEO_LIVE_RMW.' >&2
    exit 2
fi
export ROS_DOMAIN_ID=${LEO_LIVE_DOMAIN:-86}
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/leo-replay-$UID-$ROS_DOMAIN_ID.lock"
flock -n 9 || { echo "ROS domain $ROS_DOMAIN_ID is already in use by a project runner" >&2; exit 1; }
mkdir -p "$HOME/slam_runs"
out=$(mktemp -d "$HOME/slam_runs/leo_sqa_live.XXXXXX")
echo "Output: $out"
mkdir "$out/masks"
cd "$out"
export ROS_LOG_DIR="$out/ros-log"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1

pids=()
cleanup() {
    for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
ready() {
    local pid=$1 log=$2 pattern=$3
    for ((i=0; i<200; ++i)); do
        if grep -q "$pattern" "$log"; then return 0; fi
        kill -0 "$pid" 2>/dev/null || break
        sleep .15
    done
    tail -n 12 "$log" >&2
    return 1
}

frame=leo_astra_rgb_optical_frame
clock_parameters=()
receiver="$bridge"
if [[ ${LEO_USE_ROBOT_CLOCK:-0} == 1 ]]; then
    receiver="$out/receiver_robot_stamps.py"
    python3 - "$bridge" "$receiver" <<'PY'
from pathlib import Path
import sys

source, target = map(Path, sys.argv[1:])
script = source.read_text()
anchor = "pair_stamp_ns = rgb_stamp + offset_ns"
if script.count(anchor) != 1:
    raise SystemExit("Cannot identify the timestamp conversion in the RGB-D bridge")
target.write_text(script.replace(anchor, "pair_stamp_ns = rgb_stamp"))
PY
    python3 "$scripts/leo_robot_clock.py" "$ssh_control" "$robot" --host-key-alias "$ssh_alias" > robot_clock.log 2>&1 &
    clock_pid=$!
    pids+=("$clock_pid")
    ready "$clock_pid" robot_clock.log READY
    clock_parameters=(-p use_sim_time:=true)
fi
diag="$(ros2 pkg prefix slam_pose_diagnostics)/lib/slam_pose_diagnostics/pose_diagnostics"
"$slam" --ros-args -p "camera_config:=$camera" \
    "${clock_parameters[@]}" \
    -p "slam_params:=$core/configs/slam_params_full.yaml" \
    -p "vocabulary:=$core/Vocabulary/ORBvoc.txt" -p "input_frame:=$frame" \
    -p "camera_frame:=$frame" -p "output_dir:=$out" -p "semantic_mask_directory:=$out/masks" \
    -r /tum/rgb/image:=/sqa_ready/leo/rgb/image_rect_color \
    -r /tum/depth/image:=/sqa_ready/leo/depth/image_rect \
    -r /tum/camera_info:=/sqa_ready/leo/rgb/camera_info > slam.log 2>&1 &
slam_pid=$!
pids+=("$slam_pid")
# Diagnose freshness independently of the configured input rate.
"$diag" --ros-args "${clock_parameters[@]}" -p max_pose_age_s:=1.0 -p pose_receive_timeout_s:=3.0 > diagnostics.log 2>&1 &
diag_pid=$!
pids+=("$diag_pid")
python3 "$scripts/observe.py" "$frame" "$((duration + 31))" > observer.log 2>&1 &
observer_pid=$!
pids+=("$observer_pid")
python3 "$scripts/relay_sqa_rgbd.py" "$port" "$out/masks" \
    --input-prefix '' --output-prefix /sqa_ready > segmentation.log 2>&1 &
relay_pid=$!
pids+=("$relay_pid")
ready "$slam_pid" slam.log 等待三路输入
ready "$observer_pid" observer.log READY
ready "$relay_pid" segmentation.log READY

remote='source "$HOME/dashgo_ws/devel/setup.bash" >/dev/null && LEO_LIVE_SECONDS='"$duration"' LEO_LIVE_RATE_HZ='"$rate"' python -c '\''import sys; exec(compile(sys.stdin.read(), "<leo_rgbd_bridge>", "exec"))'\'' send'
send_camera() {
    if [[ ${LEO_WAIT_FOR_RGBD_SUBSCRIBERS:-0} == 1 ]]; then
        for ((attempt=0; attempt<100; ++attempt)); do
            if grep -q '^RGBD_INPUT_READY$' bridge.log; then break; fi
            sleep .1
        done
        grep -q '^RGBD_INPUT_READY$' bridge.log || { echo 'The RGB-D receiver did not become ready.' >&2; return 1; }
    fi
    timeout --kill-after=4s "$((duration + 11))s" ssh -T "${ssh_options[@]}" "$robot" "$remote" < "$bridge"
}
gap=()
if [[ -n ${LEO_LIVE_GAP_AFTER_S:-} || -n ${LEO_LIVE_GAP_DURATION_S:-} ]]; then
    [[ $transport == 1 || $transport == jpeg ]] || { echo 'An input gap requires compressed transport.' >&2; exit 2; }
    gap=("${LEO_LIVE_GAP_AFTER_S:?Specify the gap start}" "${LEO_LIVE_GAP_DURATION_S:?Specify the gap duration}")
fi
if [[ $transport == 1 || $transport == jpeg ]]; then
    pack=pack
    unpack=unpack
    if [[ $transport == jpeg ]]; then
        pack=pack_jpeg
        unpack=unpack_jpeg
    fi
    packer=$(base64 -w0 "$scripts/pack_leo_rgbd.py")
    remote="set -o pipefail; $remote | LEO_PROFILE_TIMING=$LEO_PROFILE_TIMING python -c 'import base64; exec(compile(base64.b64decode(\"$packer\"), \"<leo_rgbd_pack>\", \"exec\"))' $pack"
    send_camera 2> robot.log |
        python3 "$scripts/pack_leo_rgbd.py" "$unpack" "${gap[@]}" 2> transport.log |
        python3 "$receiver" receive "$rgb_calibration" > bridge.log 2>&1
else
    send_camera 2> robot.log | python3 "$receiver" receive "$rgb_calibration" > bridge.log 2>&1
fi
touch playback.done
wait "$observer_pid"
kill -TERM "$relay_pid" "$slam_pid" "$diag_pid"
wait "$relay_pid"
wait "$slam_pid"
wait "$diag_pid"
if [[ -n ${clock_pid:-} ]]; then
    kill -TERM "$clock_pid"
    wait "$clock_pid"
fi
pids=()

python3 - "$rate" "${gap[@]}" <<'PY'
from collections import Counter
import json
import os
from pathlib import Path
import re
import statistics
import sys

def read(name):
    return Path(name).read_text()

observed = json.loads(read("observed.json"))
bridge_groups = len(re.findall(r"^Published RGB-D pair ", read("bridge.log"), re.M))
relay_groups = len(re.findall(r"^MASK \d+ ", read("segmentation.log"), re.M))
accepted, rejected = map(int, re.search(r"SQA_MASKS accepted=(\d+) rejected=(\d+)", read("slam.log")).groups())
poses, transforms = observed["poses"], observed["transforms"]
pose_walls = re.findall(r"\[INFO\] \[([\d.]+)\] \[rgbd_slam_node\]: 核心调用 #", read("slam.log"))
stale_walls = re.findall(r"\[INFO\] \[([\d.]+)\] \[pose_diagnostics\]: POSE_STALE", read("diagnostics.log"))
invalid_walls = re.findall(r"\[INFO\] \[([\d.]+)\] \[pose_diagnostics\]: POSE_TIME_INVALID", read("diagnostics.log"))
stale_during_input = bool(pose_walls) and any(float(t) < float(pose_walls[-1]) for t in stale_walls)
invalid_during_input = bool(pose_walls) and any(float(t) < float(pose_walls[-1]) for t in invalid_walls)
report = dict(
    bridge_groups=bridge_groups, relay_groups=relay_groups,
    masks_accepted=accepted, masks_rejected=rejected, poses=len(poses),
    tf_matches_pose=poses == transforms,
    tracking_states=dict(Counter(observed["states"])),
    diagnostics=observed["diagnostics"], input_timeout=observed["timeout_after_end"],
    stale_during_input=stale_during_input,
    invalid_time_during_input=invalid_during_input,
    robot_clock=Path("robot_clock.log").exists(),
    ros_middleware=os.environ.get("RMW_IMPLEMENTATION"),
    target_input_hz=int(sys.argv[1]),
)
report["stationary_interface_pass"] = (
    bridge_groups == relay_groups == accepted == len(poses) >= 10
    and rejected == 0 and set(observed["states"]) <= {2, 5}
    and len(observed["states"]) == accepted and poses == transforms
    and "POSE_OK" in observed["diagnostics"] and observed["timeout_after_end"]
)
if report["robot_clock"]:
    ages = [float(age) for age in re.findall(r"^POSE_AGE \d+ ([\d.-]+) ms$", read("robot_clock.log"), re.M)]
    report["pose_age_samples"] = len(ages)
    if ages:
        report["pose_age_median_ms"] = statistics.median(ages)
        report["pose_age_max_ms"] = max(ages)
if len(sys.argv) > 2:
    transport_events = re.findall(r"^GAP_(BEGIN|RESUME) (\d+)$", read("transport.log"), re.M)
    events = dict(transport_events)
    report["input_gap_robot_stamps_ns"] = {key.lower(): int(stamp) for key, stamp in events.items()}
    diagnostics = observed["diagnostics"]
    timeout_indices = [index for index, state in enumerate(diagnostics) if state == "POSE_INPUT_TIMEOUT"]
    report["input_gap_recovered"] = (events.keys() == {"BEGIN", "RESUME"} and any(
        "POSE_OK" in diagnostics[:index] and "POSE_OK" in diagnostics[index + 1:]
        for index in timeout_indices
    ))
result = json.dumps(report, indent=2)
Path("summary.json").write_text(result + "\n")
print(result)
raise SystemExit(0 if report["stationary_interface_pass"] and report.get("input_gap_recovered", True) else 1)
PY
