"""Capture the outputs a ROS consumer actually receives in an isolated replay."""
import json
import os
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Int32, String
from tf2_msgs.msg import TFMessage


def sample(header, translation, rotation):
    return [header.stamp.sec * 10**9 + header.stamp.nanosec, header.frame_id,
            translation.x, translation.y, translation.z,
            rotation.x, rotation.y, rotation.z, rotation.w]


def main():
    child = sys.argv[1]
    watch_seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 55.0
    rclpy.init(args=[])
    node = rclpy.create_node("leo_replay_observer")
    poses, transforms, states, diagnostics = [], [], [], []
    timeout_after_end = False
    profile = os.environ.get("LEO_PROFILE_TIMING") == "1"

    def pose(msg):
        poses.append(sample(msg.header, msg.pose.position, msg.pose.orientation))
        if profile:
            print(f"PROFILE_POSE {poses[-1][0]} {time.monotonic_ns()}", flush=True)

    def tf(msg):
        for item in msg.transforms:
            if item.child_frame_id == child:
                transforms.append(sample(item.header, item.transform.translation, item.transform.rotation))

    def diagnostic(msg):
        nonlocal timeout_after_end
        if diagnostics[-1:] != [msg.data]:
            diagnostics.append(msg.data)
        if msg.data == "POSE_INPUT_TIMEOUT" and Path("playback.done").exists():
            timeout_after_end = True

    node.create_subscription(PoseStamped, "/slam/camera_pose", pose, 100)
    node.create_subscription(TFMessage, "/tf", tf, 100)
    node.create_subscription(Int32, "/slam/tracking_state", lambda m: states.append(m.data), 100)
    node.create_subscription(String, "/slam/pose_diagnostic", diagnostic, 100)
    deadline = time.monotonic() + watch_seconds
    announced = False
    try:
        while time.monotonic() < deadline and not timeout_after_end:
            rclpy.spin_once(node, timeout_sec=0.1)
            if not announced and diagnostics == ["WAITING_FOR_STATE"] and all(
                node.count_publishers(t) == 1 for t in ("/tf", "/slam/camera_pose", "/slam/tracking_state")
            ):
                print("READY", flush=True)
                announced = True
        data = dict(poses=poses, transforms=transforms, states=states, diagnostics=diagnostics,
                    timeout_after_end=timeout_after_end)
        Path("observed.json").write_text(json.dumps(data, allow_nan=False))
        if not timeout_after_end:
            raise RuntimeError("Missing post-playback POSE_INPUT_TIMEOUT")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
