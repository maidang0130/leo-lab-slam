#!/usr/bin/env bash
set -eo pipefail

underlay=${LEO_ROS1_WS:-"$HOME/dashgo_ws"}
if [[ ! -r "$underlay/devel/setup.bash" ]]; then
    printf 'Missing ROS 1 workspace setup: %s/devel/setup.bash\n' "$underlay" >&2
    exit 2
fi
source "$underlay/devel/setup.bash"
set -u

if [[ $(rosversion -d) != kinetic ]]; then
    printf '%s\n' 'Build this overlay in the LEO ROS 1 Kinetic environment.' >&2
    exit 2
fi

original=$(rospack find teb_local_planner)
member=src/teb_local_planner_ros.cpp
old_condition='if (!feasible&&false)'
if [[ ! -r "$original/$member" ]] ||
    [[ $(grep -F -c "$old_condition" "$original/$member" || true) != 1 ]]; then
    printf 'Expected one known feasibility condition in %s/%s\n' "$original" "$member" >&2
    exit 2
fi

overlay=$(mktemp -d "$HOME/leo_teb_verify.XXXXXX")
printf 'Verification workspace: %s\n' "$overlay"
copy="$overlay/src/teb_local_planner"
mkdir -p "$copy"
cp -a -- "$original/." "$copy/"
if [[ -L "$copy/src" ]]; then
    printf 'Copied source directory is a symlink: %s/src\n' "$copy" >&2
    exit 1
fi
patched_source=$(mktemp "$overlay/teb_source.XXXXXX")
sed 's/if (!feasible&&false)/if (!feasible)/' "$original/$member" > "$patched_source"
mv -- "$patched_source" "$copy/$member"
if ! grep -Fq 'if (!feasible)' "$copy/$member" || grep -Fq "$old_condition" "$copy/$member"; then
    printf 'Failed to patch the copied feasibility condition: %s/%s\n' "$copy" "$member" >&2
    exit 1
fi

cat > "$overlay/navigation_verify.launch" <<'XML'
<launch>
  <arg name="map_file" />
  <remap from="/cmd_vel" to="/leo_teb_verify/cmd_vel" />
  <include file="$(find dashgo_nav)/launch/navigation_imu_new.launch">
    <arg name="map_file" value="$(arg map_file)" />
  </include>
  <param name="/move_base/TebLocalPlannerROS/footprint_model/type" value="polygon" />
  <param name="/move_base/recovery_behavior_enabled" value="false" />
</launch>
XML

catkin_make --directory "$overlay" -j2 -l2
library="$overlay/devel/lib/libteb_local_planner.so"
if [[ ! -s "$library" || ! -r "$overlay/devel/setup.bash" ]]; then
    printf 'Build did not produce the expected overlay in %s\n' "$overlay" >&2
    exit 1
fi

printf 'Overlay setup: %s/devel/setup.bash\n' "$overlay"
printf 'Verification launch: %s/navigation_verify.launch\n' "$overlay"
printf 'Built TEB library: %s\n' "$library"
printf '%s\n' 'No ROS nodes were started. The verification launch remaps /cmd_vel.'
