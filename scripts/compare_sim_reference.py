"""Compare live and replayed camera motion against time-aligned Gazebo model poses."""
import argparse
import csv
import json
import sqlite3
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message


def load_stream(db, topic, cls):
    sql = """SELECT data FROM messages JOIN topics ON topic_id=topics.id
             WHERE topics.name=? ORDER BY timestamp, messages.id"""
    rows = []
    for (blob,) in db.execute(sql, (topic,)):
        msg = deserialize_message(blob, cls)
        stamp = msg.header.stamp
        pose = msg.pose.pose if cls is Odometry else msg.pose
        p, q = pose.position, pose.orientation
        rows.append([stamp.sec * 10**9 + stamp.nanosec, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    rows = np.array(rows)
    if len(rows) < 2 or np.any(np.diff(rows[:, 0]) <= 0):
        raise ValueError(f"Missing or unordered source stamps on {topic}")
    return rows


def interpolate(stream, stamp, max_gap_ns):
    index = np.searchsorted(stream[:, 0], stamp)
    if index < len(stream) and stream[index, 0] == stamp:
        return stream[index, 1:].copy()
    if index == 0 or index == len(stream):
        return None
    a, b = stream[index-1], stream[index]
    span = b[0] - a[0]
    if span > max_gap_ns:
        raise ValueError(f"Reference gap of {span/1e6:.1f} ms at {stamp/1e9:g} s")
    t = (stamp - a[0]) / span
    xyz = a[1:4] + t * (b[1:4] - a[1:4])
    q1, q2 = a[4:], b[4:]
    if q1 @ q2 < 0:
        q2 = -q2
    q = (1-t)*q1 + t*q2
    return np.r_[xyz, q / np.linalg.norm(q)]


def rotation(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def angle(r):
    return np.degrees(np.arccos(np.clip((np.trace(r)-1)/2, -1, 1)))


def compare(label, visual, truth, odom, offset, folder):
    rows = []
    optical = rotation(np.array([-.5, .5, -.5, .5]))
    for stamp, *values in visual:
        gt = interpolate(truth, stamp, 50e6)
        wheel = interpolate(odom, stamp, 210e6)
        if gt is None or wheel is None:
            continue
        rt, rw, rv = rotation(gt[3:]), rotation(wheel[3:]), rotation(values[3:])
        pc = gt[:3] + rt @ offset
        pw = wheel[:3] + rw @ offset
        pv = np.array(values[:3])
        if not rows:
            p0, w0, v0 = pc, pw, pv
            base0, wheel0 = gt[:3], wheel[:3]
            rt0, rw0 = rt, rw
            world_from_visual = rt @ optical @ rv.T
        v = world_from_visual @ (pv-v0)
        g = pc-p0
        o = rt0 @ rw0.T @ (pw-w0)
        body_travel = [np.linalg.norm(gt[:3]-base0), np.linalg.norm(wheel[:3]-wheel0)]
        rows.append([stamp/1e9, *g, *o, *v, np.linalg.norm(g), np.linalg.norm(o),
                     np.linalg.norm(v), np.linalg.norm(v-g), angle(rt0.T@rt),
                     angle(rw0.T@rw), angle((rt0@optical).T@world_from_visual@rv)])
    if len(rows) < 2:
        raise ValueError("Too few samples within both reference clocks")
    with (folder/f"{label}.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["stamp_s", *[f"{source}_{axis}_m" for source in ("truth","wheel","visual")
                                      for axis in "xyz"], "truth_distance_m","wheel_distance_m",
                         "visual_distance_m","visual_error_m","truth_angle_deg","wheel_angle_deg",
                         "visual_angle_deg"])
        writer.writerows(rows)
    a = np.array(rows)
    groups = [np.linalg.norm(np.diff(a[:, i:i+3], axis=0), axis=1) for i in (1,4,7)]
    k = int(np.argmax(groups[2]))
    return dict(aligned=len(a), source=len(visual), stamp_range_s=a[[0,-1],0].tolist(),
                max_visual_step_interval_s=a[k:k+2,0].tolist(),
                truth_wheel_visual_step_m=[s[k] for s in groups],
                terminal_camera_motion_m=a[-1,10:13].tolist(),
                terminal_angle_deg=a[-1,14:17].tolist(),
                end_body_truth_wheel_m=body_travel,
                max_position_error_m=float(a[:,13].max()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("replay", type=Path)
    args = parser.parse_args()
    sensor = ET.parse(args.capture/"scene.sdf").find(
        ".//model[@name='learning_robot']/link[@name='base_link']/sensor[@name='rgbd']/pose")
    mount = np.fromstring(sensor.text, sep=" ")
    if mount.shape != (6,) or np.any(mount[3:] != 0):
        raise ValueError("Expected an unrotated Gazebo camera sensor on base_link")
    db_path, = (args.capture/"bag").glob("*.db3")
    with sqlite3.connect(db_path.resolve().as_uri()+"?mode=ro", uri=True) as db:
        truth = load_stream(db, "/sim/model_truth", Odometry)
        wheel = load_stream(db, "/sim/odom", Odometry)
        live = load_stream(db, "/slam/camera_pose", PoseStamped)
    observed = json.loads((args.replay/"observed.json").read_text())
    replay = np.array([[row[0], *row[2:]] for row in observed["poses"]])
    report = {name: compare(name, series, truth, wheel, mount[:3], args.replay)
              for name, series in [("live", live), ("replay", replay)]}
    result = json.dumps(report, indent=2, allow_nan=False)
    (args.replay/"reference.json").write_text(result+"\n")
    print(result)


if __name__ == "__main__":
    main()
