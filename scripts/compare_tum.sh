#!/usr/bin/env bash
# Compare the two configurations of the installed SQA core on fr3_walking_xyz.
set -eo pipefail
core=${SQA_ROOT:-$HOME/SQA-SLAM-ROS2}
source "$core/environment.bash"
set -u
dataset=$(realpath "${1:-$HOME/.cache/leo-lab/rgbd_dataset_freiburg3_walking_xyz}")
inputs="$core/inputs/fr3_walking_xyz"
frames="$inputs/association.txt"
camera="$core/configs/cameras/TUM3_file_bgr.yaml"
binary="$core/Examples/RGB-D/rgbd_tum"
vocab="$core/Vocabulary/ORBvoc.txt"
reference="$dataset/groundtruth.txt"
scripts=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$HOME/slam_runs"
out=$(mktemp -d "$HOME/slam_runs/leo_tum_pair.XXXXXX")
echo "Output: $out"
for var in ${!SQA_@} ${!SLAM_@}; do unset "$var"; done
export SLAM_MASK_SUBDIR="$inputs/masks"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1
# Snapshot the exact input list and the contents of every selected RGB, depth and mask.
while read -r stamp rgb depth_stamp depth; do
    sha256sum "$dataset/$rgb" "$dataset/$depth" "$SLAM_MASK_SUBDIR/${rgb##*/}"
done < "$frames" > "$out/frames.sha256"
sha256sum "$binary" "$vocab" "$core/lib/libORB_SLAM3.so" "$camera" "$frames" "$reference" \
    "$core/configs/slam_params_"{baseline,full}.yaml > "$out/setup.sha256"
for mode in baseline full; do
    dir="$out/$mode"
    mkdir "$dir"
    (cd "$dir" && "$binary" "$vocab" "$camera" "$dataset" "$frames" \
        "$core/configs/slam_params_$mode.yaml" > slam.log 2>&1)
    echo "$mode trajectory saved"
done
python3 "$scripts/score_pair.py" "$core" "$reference" "$out" "$frames"
