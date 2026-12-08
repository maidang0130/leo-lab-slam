#!/usr/bin/env python3
"""Compare camera and odometry at shared robot acquisition times."""

import argparse
import json
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader

if __package__:
    from .leo_pose_math import base_from_camera, pose, rotation, rotation_yaw
else:
    from leo_pose_math import base_from_camera, pose, rotation, rotation_yaw


def read_odometry(bag):
    rows = []
    with AnyReader([bag]) as reader:
        counts = {topic: sum(c.msgcount for c in reader.connections if c.topic == topic)
                  for topic in ("/scan", "/odom", "/amcl_pose", "/cmd_vel", "/smoother_cmd_vel", "/tf")}
        odom_connections = [c for c in reader.connections if c.topic == "/odom"]
        if odom_connections:
            for connection, _, raw in reader.messages(connections=odom_connections):
                msg = reader.deserialize(raw, connection.msgtype)
                t = msg.header.stamp
                p, q, twist = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
                yaw = rotation_yaw(rotation([q.x, q.y, q.z, q.w]))
                rows.append((t.sec * 10**9 + t.nanosec, p.x, p.y, yaw, twist.linear.x, twist.angular.z))
    return sorted(rows), counts


def window(times, values, threshold, stamps):
    hits = np.flatnonzero(np.abs(values) >= threshold)
    if not len(hits):
        return None
    start, end = times[hits[0]], times[hits[-1]]
    return {"starts_s_after_odom_first": (start-times[0])/1e9,
            "ends_s_after_odom_first": (end-times[0])/1e9,
            "visual_samples_during_motion": int(np.count_nonzero((stamps >= start) & (stamps <= end))),
            "first_stamp_ns": int(start), "last_stamp_ns": int(end)}


def compare(bag, observed):
    rows, counts = read_odometry(bag)
    if len(rows) < 2:
        raise ValueError("The telemetry bag contains too little wheel odometry")
    times = np.array([row[0] for row in rows], dtype=np.int64)
    values = np.asarray([row[1:] for row in rows])
    values[:, 2] = np.unwrap(values[:, 2])
    all_poses = observed["poses"]
    matched = [p for p in all_poses if times[0] <= p[0] <= times[-1]]
    stamps = np.asarray([p[0] for p in matched], dtype=np.int64)
    report = dict(topic_counts=counts, visual_total=len(all_poses), visual_matched_to_odom=len(matched),
                  straight=window(times, values[:, 3], .01, stamps),
                  turn=window(times, values[:, 4], .03, stamps),
                  odom_net_displacement_m=float(np.linalg.norm(values[-1, :2] - values[0, :2])),
                  odom_net_yaw_deg=float(np.degrees(values[-1, 2] - values[0, 2])),
                  odom_final_twist=values[-1, 3:].tolist())
    if len(matched) < 2:
        return report
    track = np.column_stack([np.interp(stamps-times[0], times-times[0], v) for v in values[:, :3].T])
    cameras = np.stack([pose(rotation(p[5:]), p[2:5]) for p in matched])
    first_yaw = track[0, 2]
    odom_anchor = pose(rotation([0, 0, np.sin(first_yaw/2), np.cos(first_yaw/2)]), [*track[0, :2], 0])
    report["candidates"] = {}
    for name, x in (("front_axle", -.010), ("rear_axle", .230)):
        camera_from_base = np.linalg.inv(base_from_camera(x, .0125, .195, [-1.1, -7.7, 2.7]))
        visual_base = cameras @ camera_from_base
        aligned = (odom_anchor @ np.linalg.inv(visual_base[0])) @ visual_base
        errors = np.linalg.norm(aligned[:, :2, 3] - track[:, :2], axis=1)
        yaw = np.unwrap([rotation_yaw(matrix) for matrix in aligned])
        yaw_errors = np.degrees(yaw-track[:, 2])
        report["candidates"][name] = dict(planar_error_median_m=float(np.median(errors)),
                                          planar_error_max_m=float(np.max(errors)),
                                          planar_error_last_m=float(errors[-1]),
                                          matched_final_yaw_error_deg=float(yaw_errors[-1]))
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry", type=Path)
    parser.add_argument("observed", type=Path)
    args = parser.parse_args()
    observed = json.loads(args.observed.read_text(encoding="utf-8"))
    print(json.dumps(compare(args.telemetry, observed), indent=2, allow_nan=False))
