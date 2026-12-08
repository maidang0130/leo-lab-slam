#!/usr/bin/env bash
# Capture one short, simulation-only motion with independent model and wheel poses.
set -eo pipefail
ws=${ROS_WS:-$HOME/ros2_ws}
core=${SQA_ROOT:-$HOME/SQA-SLAM-ROS2}
source "$core/environment.bash"
source "$ws/install/setup.bash"
set -u
case ${1:-short} in
    short|extra-turn) motion=${1:-short} ;;
    *) echo 'Usage: bash record_sim_reference.sh [short|extra-turn]' >&2; exit 2 ;;
esac
export ROS_DOMAIN_ID=${LEO_SIM_DOMAIN:-84}
export IGN_PARTITION="leo_reference_$$_$ROS_DOMAIN_ID"
export GZ_PARTITION="$IGN_PARTITION" LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/leo-reference-$UID-$ROS_DOMAIN_ID.lock"
flock -n 9 || { echo 'Simulation domain busy' >&2; exit 1; }
run=$(mktemp -d "$HOME/slam_runs/gazebo_reference.XXXXXX")
echo "Output: $run"
cd "$run"
export ROS_LOG_DIR="$run/ros-log"
python3 - "$ws/simulation/rgbd_learning.sdf" <<'PY'
import sys
import xml.etree.ElementTree as ET
scene = ET.parse(sys.argv[1])
robot = scene.find(".//model[@name='learning_robot']")
if robot is None:
    raise ValueError("learning_robot model missing")
plugin = ET.SubElement(robot, "plugin", filename="ignition-gazebo-odometry-publisher-system",
                       name="ignition::gazebo::systems::OdometryPublisher")
for tag, value in {"dimensions": "3", "odom_topic": "/sim/model_truth",
                   "odom_frame": "world", "robot_base_frame": "learning_robot",
                   "odom_publish_frequency": "50", "gaussian_noise": "0"}.items():
    ET.SubElement(plugin, tag).text = value
scene.write("scene.sdf", encoding="utf-8", xml_declaration=True)
PY
cp "$ws/simulation/bridge_inputs.yaml" bridge.yaml
cat >> bridge.yaml <<'YAML'

- ros_topic_name: /sim/model_truth
  gz_topic_name: /sim/model_truth
  ros_type_name: nav_msgs/msg/Odometry
  gz_type_name: ignition.msgs.Odometry
  direction: GZ_TO_ROS
YAML
pids=()
start() {
    local log=$1
    shift
    setsid "$@" >"$log" 2>&1 &
    last_pid=$!
    pids+=("$last_pid")
}
cleanup() {
    for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
ready() {
    local log=$1 pattern=$2
    for ((i=0; i<300; i++)); do
        grep -qF "$pattern" "$log" && return
        sleep 0.1
    done
    tail "$log" >&2
    echo "Missing $pattern" >&2
    return 1
}
start gazebo.log ign gazebo -s -r -v 2 "$run/scene.sdf"
start bridge.log "$(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge" --ros-args -p "config_file:=$run/bridge.yaml"
start slam.log "$(ros2 pkg prefix robot_input_tools)/lib/robot_input_tools/rgbd_slam_node" --ros-args \
    -p use_sim_time:=true -p "camera_config:=$core/configs/cameras/Gazebo_rgbd.yaml" \
    -p "slam_params:=$core/configs/slam_params_baseline.yaml" -p input_frame:=learning_robot/base_link/rgbd \
    -p "output_dir:=$run" -r /tum/rgb/image:=/sim/rgb/image -r /tum/depth/image:=/sim/depth/image \
    -r /tum/camera_info:=/sim/camera_info
ready slam.log 'state=2'
timeout 8s ros2 topic echo --no-daemon --once /sim/model_truth nav_msgs/msg/Odometry --field header > truth-header.txt
start record.log ros2 bag record --use-sim-time -o "$run/bag" /clock /sim/rgb/image /sim/depth/image \
    /sim/camera_info /sim/odom /sim/model_truth /sim/cmd_vel /slam/camera_pose /slam/tracking_state /tf
record_pid=$last_pid
ready record.log "Subscribed to topic '/sim/model_truth'"
ready record.log "Subscribed to topic '/sim/rgb/image'"
sleep 1
python3 "$ws/learning/drive_for.py" --linear 0.1 --angular 0 --seconds 2 --ramp-seconds 0.8
sleep 0.6
python3 "$ws/learning/drive_for.py" --linear 0 --angular 0.10 --seconds 2 --ramp-seconds 0.8
if [[ $motion == extra-turn ]]; then
    sleep 0.6
    python3 "$ws/learning/drive_for.py" --linear 0 --angular 0.10 --seconds 2.5 --ramp-seconds 0.8
fi
sleep 2
kill -INT -- "-$record_pid"
wait "$record_pid" || [[ $? == 130 ]]
ros2 bag info "$run/bag" > bag-info.txt
cat bag-info.txt
