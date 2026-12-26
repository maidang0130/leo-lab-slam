"""Run the installed C++ guard on the same poses as check_poses.py."""
import os
from pathlib import Path
import signal
import subprocess
import time

os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ.setdefault("ROS_DOMAIN_ID", "78")

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

from check_poses import SAMPLE, load, steps


def replay(node, process):
    replies = []
    pub = node.create_publisher(PoseStamped, "pose", 10)
    node.create_subscription(String, "status", lambda m: replies.append(m.data), 10)

    def wait_for(condition, stage, timeout=4):
        deadline = time.monotonic() + timeout
        while not condition():
            if process.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError(f"No response during {stage}. Check the ROS environment and DDS.")
            rclpy.spin_once(node, timeout_sec=0.05)

    wait_for(lambda: pub.get_subscription_count() and node.count_publishers("status"), "discovery", 15)
    poses = load(SAMPLE)
    expected = ["OK"] + ["JUMP" if d > 0.10 else "OK" for d, _, _ in steps(poses)]
    for i, (stamp, xyz, q) in enumerate(poses):
        msg = PoseStamped()
        msg.header.frame_id = "slam_world"
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        p, r = msg.pose.position, msg.pose.orientation
        p.x, p.y, p.z = xyz
        r.x, r.y, r.z, r.w = q
        pub.publish(msg)
        wait_for(lambda: len(replies) > i, f"pose {i}")
        if replies[i] != expected[i]:
            raise RuntimeError(f"{stamp}: expected {expected[i]}, got {replies[i]}")
        if replies[i] == "JUMP":
            print(f"JUMP at {stamp / 1e9:g} s")
    wait_for(lambda: len(replies) > len(poses), "timeout")
    if replies != expected + ["TIMEOUT"]:
        raise RuntimeError(f"Unexpected status sequence: {replies}")
    print(f"{replies.count('OK')} OK | {replies.count('JUMP')} JUMP | 1 TIMEOUT")


def main():
    binary = Path(get_package_prefix("leo_pose_guard")) / "lib/leo_pose_guard/pose_guard"
    namespace = f"/leo_demo_{os.getpid()}"
    rclpy.init()
    node = rclpy.create_node("replay", namespace=namespace)
    with subprocess.Popen([str(binary), "--ros-args", "-r", f"__ns:={namespace}"]) as process:
        try:
            replay(node, process)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
