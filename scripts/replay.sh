#!/usr/bin/env bash
set -eo pipefail
core=${SQA_ROOT:-$HOME/SQA-SLAM-ROS2}
ws=${ROS_WS:-$HOME/ros2_ws}
mode=${1:-static}

usage() {
    cat >&2 <<'USAGE'
Usage: bash scripts/replay.sh static [BAG CAMERA_YAML]
       bash scripts/replay.sh motion | reference BAG
       bash scripts/replay.sh sqa BAG CAMERA_YAML MASK_DIR SLAM_NODE
       bash scripts/replay.sh sqa_stream BAG CAMERA_YAML PORT SLAM_NODE
USAGE
    exit 2
}

case $mode in
    static|sqa|sqa_stream)
        if [[ $mode == sqa || $mode == sqa_stream ]]; then
            (( $# == 5 )) || usage
            slam_override=$(realpath -e -- "$5")
            if [[ ! -x "$slam_override" ]]; then
                echo 'SQA replay requires a built SQA replay node.' >&2
                exit 2
            fi
            if [[ $mode == sqa ]]; then
                mask_dir=$(realpath -e -- "$4")
                [[ -d "$mask_dir" ]] || usage
            else
                worker_port=$4
                [[ $worker_port =~ ^[0-9]+$ ]] || usage
            fi
        else
            (( $# <= 1 || $# == 3 )) || usage
        fi
        fixture="$ws/bags/leo_rgbd_static_bgBZsE"
        bag=${2-"$fixture/rosbag2"}
        camera=${3-"$fixture/AstraPro_rectified_slam.yaml"}
        if [[ ! -d "$bag" || ! -f "$bag/metadata.yaml" || ! -r "$bag/metadata.yaml" ]]; then
            echo "Static bag must be a directory with a readable metadata.yaml: $bag" >&2
            exit 2
        fi
        databases=("$bag"/*.db3)
        if [[ ${#databases[@]} -ne 1 || ! -f "${databases[0]}" || ! -r "${databases[0]}" ]]; then
            echo "Static bag must contain exactly one readable SQLite .db3 file: $bag" >&2
            exit 2
        fi
        if [[ ! -f "$camera" || ! -r "$camera" ]]; then
            echo "Static camera YAML is missing or unreadable: $camera" >&2
            exit 2
        fi
        bag=$(realpath -e -- "$bag")
        camera=$(realpath -e -- "$camera")
        input=leo_astra_rgb_optical_frame
        child=$input
        topics=(/leo/rgb/image_rect_color /leo/depth/image_rect /leo/rgb/camera_info)
        ;;
    motion|reference)
        if [[ $mode == reference ]]; then
            bag=$(realpath "${2:?Specify the recorded reference bag directory}")
        else
            bag="$ws/bags/gazebo_rgbd_motion_20261125_022637"
        fi
        camera="$core/configs/cameras/Gazebo_rgbd.yaml"
        input=learning_robot/base_link/rgbd
        child=camera_optical_frame
        topics=(/sim/rgb/image /sim/depth/image /sim/camera_info)
        ;;
    *) usage ;;
esac
source "$core/environment.bash"
source "$ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID=${LEO_REPLAY_DOMAIN:-78}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1
# Reserve this domain between concurrent invocations of the runner.
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/leo-replay-$UID-$ROS_DOMAIN_ID.lock"
flock -n 9 || { echo "Replay domain $ROS_DOMAIN_ID is busy" >&2; exit 1; }
scripts=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$HOME/slam_runs"
out=$(mktemp -d "$HOME/slam_runs/leo_${mode}.XXXXXX")
echo "Output: $out"
export ROS_LOG_DIR="$out/ros-log"
slam="$(ros2 pkg prefix robot_input_tools)/lib/robot_input_tools/rgbd_slam_node"
diag="$(ros2 pkg prefix slam_pose_diagnostics)/lib/slam_pose_diagnostics/pose_diagnostics"
params="$core/configs/slam_params_baseline.yaml"
vocab="$core/Vocabulary/ORBvoc.txt"
slam_arguments=()
if [[ $mode == sqa_stream ]]; then
    mask_dir="$out/masks"
    mkdir "$mask_dir"
fi
if [[ $mode == sqa || $mode == sqa_stream ]]; then
    slam="$slam_override"
    params="$core/configs/slam_params_full.yaml"
    slam_arguments=(-p "semantic_mask_directory:=$mask_dir")
fi
if [[ $mode == sqa ]]; then
    find "$mask_dir" -maxdepth 1 -type f -name '*.png' -print0 |
        sort -z | xargs -0 -r sha256sum > "$out/masks.sha256"
fi
slam_env=()
core_library="$core/lib/libORB_SLAM3.so"
if [[ -n ${LEO_TRACE_DIR:-} ]]; then
    core_library="$(realpath -e "$LEO_TRACE_DIR/libORB_SLAM3.so")"
    slam_env=("LD_LIBRARY_PATH=$(dirname "$core_library"):$LD_LIBRARY_PATH")
    loaded=$(env "${slam_env[@]}" ldd "$slam" | awk '$1 == "libORB_SLAM3.so" {print $3}')
    [[ "$loaded" == "$core_library" ]] || { echo "Unexpected SLAM library: $loaded" >&2; exit 1; }
fi
sha256sum "$bag"/*.db3 "$bag/metadata.yaml" "$camera" "$params" "$vocab" \
    "$core_library" "$slam" "$diag" > "$out/setup.sha256"
cd "$out"
pids=()
cleanup() {
    for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
ready() {
    local pid=$1 log=$2 pattern=$3
    for ((i=0; i<600; i++)); do
        grep -q "$pattern" "$log" && return 0
        kill -0 "$pid" 2>/dev/null || break
        sleep 0.1
    done
    echo "Expected '$pattern' in $out/$log" >&2
    tail "$log" >&2
    return 1
}
env "${slam_env[@]}" "$slam" --ros-args -p use_sim_time:=true -p "camera_config:=$camera" \
    -p "slam_params:=$params" -p "vocabulary:=$vocab" -p "input_frame:=$input" \
    -p "camera_frame:=$child" -p "output_dir:=$out" \
    "${slam_arguments[@]}" \
    -r "/tum/rgb/image:=${topics[0]}" -r "/tum/depth/image:=${topics[1]}" \
    -r "/tum/camera_info:=${topics[2]}" > slam.log 2>&1 &
slam_pid=$!
pids+=("$slam_pid")
"$diag" --ros-args -p use_sim_time:=true -p pose_receive_timeout_s:=3.0 \
    -p max_pose_age_s:=5.0 > diagnostics.log 2>&1 &
diag_pid=$!
pids+=("$diag_pid")
ready "$slam_pid" slam.log 等待三路输入
ready "$diag_pid" diagnostics.log WAITING_FOR_STATE
python3 "$scripts/observe.py" "$child" > observer.log 2>&1 &
observer_pid=$!
pids+=("$observer_pid")
ready "$observer_pid" observer.log READY
player_remaps=()
if [[ $mode == sqa_stream ]]; then
    python3 "$scripts/relay_sqa_rgbd.py" "$worker_port" "$mask_dir" > segmentation.log 2>&1 &
    relay_pid=$!
    pids+=("$relay_pid")
    ready "$relay_pid" segmentation.log READY
    player_remaps=(--remap)
    for topic in "${topics[@]}"; do player_remaps+=("$topic:=/sqa_input$topic"); done
fi
# Keep the timed player from touching the caller's terminal input.
if timeout --kill-after=5s 45s ros2 bag play "$bag" --disable-keyboard-controls \
    --clock --delay 1 --topics "${topics[@]}" "${player_remaps[@]}" < /dev/null > playback.log 2>&1; then
    touch playback.done
else
    playback_status=$?
    echo "Playback failed (exit $playback_status). See $out/playback.log" >&2
    tail -n 12 playback.log >&2
    exit "$playback_status"
fi
# Require a timeout observed after playback, then flush the core trajectories.
wait "$observer_pid"
relay_failed=0
if [[ $mode == sqa_stream ]]; then
    kill -TERM "$relay_pid" 2>/dev/null || true
    if ! wait "$relay_pid"; then
        echo "Segmentation relay stopped early. See $out/segmentation.log" >&2
        tail -n 8 segmentation.log >&2
        relay_failed=1
    fi
fi
kill -TERM "$slam_pid" "$diag_pid"
wait "$slam_pid"
wait "$diag_pid"
pids=()
python3 "$scripts/check_replay.py" "$mode" "$bag" "${topics[0]}"
if (( relay_failed )); then exit 1; fi
if [[ $mode == motion || $mode == reference ]]; then
    python3 "$scripts/check_jump.py" "$out" "$bag"
fi
