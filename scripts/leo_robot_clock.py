#!/usr/bin/env python3
"""Publish robot time into an isolated ROS 2 domain over the existing SSH link."""

import argparse
import os
import select
import shlex
import statistics
import subprocess
import time
from collections import deque
from pathlib import Path

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from rosgraph_msgs.msg import Clock


ROBOT_REPLY = r"""import os, time
while os.read(0, 1):
    os.write(1, ("%d\n" % int(time.time() * 1e9)).encode("ascii"))
"""


def read_sample(remote, timeout_s=0.3):
    start = time.monotonic_ns()
    remote.stdin.write(b"t")
    remote.stdin.flush()
    line = b""
    while not line.endswith(b"\n"):
        timeout = timeout_s - (time.monotonic_ns() - start) / 1e9
        if timeout <= 0 or not select.select([remote.stdout], [], [], timeout)[0]:
            raise TimeoutError("Timed out reading robot time")
        part = remote.stdout.read(32)
        if not part:
            raise EOFError("Robot clock connection ended")
        line += part
        if len(line) > 32:
            raise ValueError("Invalid robot clock reply")
    end = time.monotonic_ns()
    return (start + end) // 2, int(line), end - start


def publish_clock(node, remote):
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    publisher = node.create_publisher(Clock, "/clock", qos)
    rates = deque(maxlen=5)
    previous = None
    last_published = 0
    profile = os.environ.get("LEO_PROFILE_TIMING") == "1"

    def report_pose_age(message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        if last_published > 0:
            print(f"POSE_AGE {stamp} {(last_published - stamp) / 1e6:.1f} ms", flush=True)

    node.create_subscription(PoseStamped, "/slam/camera_pose", report_pose_age, 10)
    while rclpy.ok():
        midpoint, robot_ns, rtt_ns = read_sample(remote)
        if previous is not None:
            previous_midpoint, previous_robot = previous
            elapsed = midpoint - previous_midpoint
            delta = robot_ns - previous_robot
            if delta <= 0 or abs(delta - elapsed) > 250_000_000:
                raise RuntimeError("Robot reference clock changed abruptly")
            rates.append(delta / elapsed)
        rate = statistics.median(rates) if rates else 1.0
        if profile:
            print(f"PROFILE_CLOCK {midpoint} {robot_ns} {rtt_ns}", flush=True)
        print(f"SYNC rtt_ms={rtt_ns / 1e6:.1f} rate={rate:.4f}", flush=True)
        previous = midpoint, robot_ns
        sample_again = time.monotonic() + 0.2
        while rclpy.ok() and time.monotonic() < sample_again:
            elapsed = time.monotonic_ns() - midpoint
            current = max(last_published, robot_ns + round(rate * elapsed))
            message = Clock()
            message.clock.sec, message.clock.nanosec = divmod(current, 10**9)
            publisher.publish(message)
            if not last_published:
                print("READY", flush=True)
            last_published = current
            rclpy.spin_once(node, timeout_sec=0)
            time.sleep(0.025)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("socket", type=Path)
    parser.add_argument("robot")
    parser.add_argument("--host-key-alias", default="leo-lab-car-b")
    args = parser.parse_args()
    command = ["ssh", "-T", "-S", str(args.socket), "-o", "BatchMode=yes", "-o",
               "HostKeyAlias=" + args.host_key_alias, args.robot, "python -c " + shlex.quote(ROBOT_REPLY)]
    remote = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
    rclpy.init(args=[])
    node = rclpy.create_node("leo_robot_clock")
    try:
        # Discard the startup reply to keep SSH channel setup out of the time estimate.
        read_sample(remote, timeout_s=3.0)
        publish_clock(node, remote)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        remote.stdin.close()
        remote.terminate()
        remote.wait(timeout=2)


if __name__ == "__main__":
    main()
