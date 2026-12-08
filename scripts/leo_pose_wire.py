#!/usr/bin/env python
"""Forward SQA pose and health as newline-delimited JSON over an SSH pipe."""

from __future__ import print_function

import json
import math
import re
import sys
import time
import uuid


TOPIC = "/leo/sqa_navigation/input"
MAX_PACKET = 4096
try:
    integer_types = (int, long)
    string_types = (basestring,)
except NameError:
    integer_types = (int,)
    string_types = (str,)


def decode(line):
    if len(line) > MAX_PACKET:
        raise ValueError("Oversized pose packet")
    packet = json.loads(line)
    if (not isinstance(packet, dict) or packet.get("kind") not in ("pose", "health")
            or not isinstance(packet.get("stream"), string_types)
            or not re.match(r"^[a-f0-9]{32}$", packet["stream"])
            or not isinstance(packet.get("healthy"), bool)
            or not isinstance(packet.get("diagnostic"), string_types)
            or not re.match(r"^[A-Z_]{1,48}$", packet["diagnostic"])):
        raise ValueError("Invalid pose packet header")
    if packet["kind"] == "pose":
        stamp = packet.get("stamp_ns")
        if isinstance(stamp, bool) or not isinstance(stamp, integer_types) or not 0 < stamp < 2**63:
            raise ValueError("Invalid acquisition timestamp")
        for field, size in (("xyz", 3), ("xyzw", 4)):
            values = packet.get(field)
            if not isinstance(values, list) or len(values) != size:
                raise ValueError("Invalid pose vector")
            for v in values:
                if (isinstance(v, bool) or not isinstance(v, integer_types + (float,))
                        or math.isnan(v) or math.isinf(v) or abs(v) > 1e5):
                    raise ValueError("Invalid pose component")
        if not .9 <= sum(v*v for v in packet["xyzw"]) <= 1.1:
            raise ValueError("Invalid pose quaternion")
    return packet


def ros2_send():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import Int32, String

    rclpy.init(args=[])
    node = rclpy.create_node("leo_sqa_pose_export")
    stream = uuid.uuid4().hex
    status = {"tracking": False, "diagnostic": "WAITING_FOR_STATE", "diagnostic_seen": None}

    def send(kind, **fields):
        seen = status["diagnostic_seen"]
        diagnostic = status["diagnostic"] if status["tracking"] else "TRACKING_NOT_OK"
        if status["tracking"] and (seen is None or time.monotonic() - seen > 1.0):
            diagnostic = "DIAGNOSTIC_TIMEOUT"
        fields.update(kind=kind, stream=stream,
                      healthy=diagnostic == "POSE_OK", diagnostic=diagnostic)
        print(json.dumps(fields, separators=(",", ":"), allow_nan=False))
        sys.stdout.flush()

    def tracking(msg):
        status["tracking"] = msg.data in (2, 5)
        send("health")

    def diagnostic(msg):
        status["diagnostic_seen"] = time.monotonic()
        status["diagnostic"] = msg.data if re.match(r"^[A-Z_]{1,48}$", msg.data) else "UNKNOWN_DIAGNOSTIC"
        send("health")

    def camera_pose(msg):
        if msg.header.frame_id.lstrip("/") != "slam_world":
            return
        p, q, stamp = msg.pose.position, msg.pose.orientation, msg.header.stamp
        send("pose", stamp_ns=stamp.sec*1000000000 + stamp.nanosec,
             xyz=[p.x, p.y, p.z], xyzw=[q.x, q.y, q.z, q.w])

    node.create_subscription(Int32, "/slam/tracking_state", tracking, 3)
    node.create_subscription(String, "/slam/pose_diagnostic", diagnostic, 3)
    node.create_subscription(PoseStamped, "/slam/camera_pose", camera_pose, 3)
    try:
        send("health")
        rclpy.spin(node)
    except (KeyboardInterrupt, BrokenPipeError, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def ros1_receive():
    import rospy
    from std_msgs.msg import String

    rospy.init_node("leo_sqa_pose_import", anonymous=True)
    output = rospy.Publisher(TOPIC, String, queue_size=5)
    while not rospy.is_shutdown():
        line = sys.stdin.readline(MAX_PACKET + 1)
        if not line:
            break
        try:
            packet = decode(line)
        except (ValueError, OverflowError):
            rospy.logwarn_throttle(5, "Invalid SQA packet")
            continue
        output.publish(String(data=json.dumps(packet, separators=(",", ":"))))


if __name__ == "__main__":
    if sys.argv[1:] == ["ros2-send"]:
        ros2_send()
    elif sys.argv[1:] == ["ros1-receive"]:
        ros1_receive()
    else:
        sys.exit("Usage: leo_pose_wire.py ros2-send | ros1-receive")
