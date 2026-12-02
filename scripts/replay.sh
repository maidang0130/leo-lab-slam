#!/usr/bin/env bash
set -eo pipefail
core=${SQA_ROOT:-$HOME/SQA-SLAM-ROS2}
ws=${ROS_WS:-$HOME/ros2_ws}
source "$core/environment.bash"
source "$ws/install/setup.bash"
set -u
case ${1:-static} in
    static)
        bag="$ws/bags/leo_rgbd_static_bgBZsE/rosbag2"
        camera="$(dirname "$bag")/AstraPro_rectified_slam.yaml"
        input=leo_astra_rgb_optical_frame
        child=$input
        topics=(/leo/rgb/image_rect_color /leo/depth/image_rect /leo/rgb/camera_info)
        ;;
    motion|reference)
        if [[ $1 == reference ]]; then
            bag=$(realpath "${2:?Specify the recorded reference bag directory}")
        else
            bag="$ws/bags/gazebo_rgbd_motion_20261125_022637"
        fi
        camera="$core/configs/cameras/Gazebo_rgbd.yaml"
        input=learning_robot/base_link/rgbd
        child=camera_optical_frame
        topics=(/sim/rgb/image /sim/depth/image /sim/camera_info)
        ;;
    *) echo 'Usage: bash scripts/replay.sh [static|motion|reference BAG]' >&2; exit 2 ;;
esac
export ROS_DOMAIN_ID=${LEO_REPLAY_DOMAIN:-78}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1
# Reserve this domain between concurrent invocations of the runner.
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/leo-replay-$UID-$ROS_DOMAIN_ID.lock"
flock -n 9 || { echo "Replay domain $ROS_DOMAIN_ID is busy" >&2; exit 1; }
scripts=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$HOME/slam_runs"
out=$(mktemp -d "$HOME/slam_runs/leo_${1:-static}.XXXXXX")
echo "Output: $out"
export ROS_LOG_DIR="$out/ros-log"
slam="$(ros2 pkg prefix robot_input_tools)/lib/robot_input_tools/rgbd_slam_node"
diag="$(ros2 pkg prefix slam_pose_diagnostics)/lib/slam_pose_diagnostics/pose_diagnostics"
params="$core/configs/slam_params_baseline.yaml"
vocab="$core/Vocabulary/ORBvoc.txt"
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
timeout 45s ros2 bag play "$bag" --clock --delay 1 --topics "${topics[@]}" > playback.log 2>&1
# Require a timeout observed after playback, then flush the core trajectories.
touch playback.done
wait "$observer_pid"
kill -TERM "$slam_pid" "$diag_pid"
wait "$slam_pid"
wait "$diag_pid"
pids=()
python3 "$scripts/check_replay.py" "${1:-static}" "$bag" "${topics[0]}"
if [[ ${1:-static} != static ]]; then
    python3 "$scripts/check_jump.py" "$out" "$bag"
fi
