#!/usr/bin/env python3
"""Compare SQA and independently replayed AMCL in the saved navigation map."""

import argparse
import json
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader

from compare_leo_shadow_motion import base_from_camera, pose, rotation, rotation_yaw


NS = 1_000_000_000


def stamp_ns(header):
    return header.stamp.sec * NS + header.stamp.nanosec


def planar_row(stamp, position, orientation):
    yaw = rotation_yaw(rotation([orientation.x, orientation.y, orientation.z, orientation.w]))
    return stamp, position.x, position.y, yaw


def navigation_odometry(path):
    rows = []
    with AnyReader([path]) as reader:
        connections = [c for c in reader.connections if c.topic == "/tf"]
        for conn, _, raw in reader.messages(connections=connections):
            for tf in reader.deserialize(raw, conn.msgtype).transforms:
                parent = tf.header.frame_id.lstrip("/")
                child = tf.child_frame_id.lstrip("/")
                if (parent, child) == ("odom_combined", "base_footprint"):
                    rows.append(planar_row(stamp_ns(tf.header), tf.transform.translation, tf.transform.rotation))
    return rows


def amcl_poses(path, topic):
    rows = []
    with AnyReader([path]) as reader:
        connections = [c for c in reader.connections if c.topic == topic]
        for conn, _, raw in reader.messages(connections=connections):
            msg = reader.deserialize(raw, conn.msgtype)
            if msg.header.frame_id.lstrip("/") != "map":
                raise ValueError(f"Expected AMCL map frame, got {msg.header.frame_id!r}")
            rows.append(planar_row(stamp_ns(msg.header), msg.pose.pose.position, msg.pose.pose.orientation))
    return rows


def array_series(rows):
    values = {row[0]: row[1:] for row in rows}
    times = np.array(sorted(values), dtype=np.int64)
    if len(times) < 2:
        raise ValueError("Expected at least two distinct pose timestamps")
    poses = np.array([values[t] for t in times])
    poses[:, 2] = np.unwrap(poses[:, 2])
    return times, poses


def interpolate(times, poses, queries):
    if queries.min() < times[0] or queries.max() > times[-1]:
        raise ValueError("Requested a pose outside the recorded time range")
    return np.column_stack([np.interp(queries-times[0], times-times[0], col) for col in poses.T])


def matrix_planar(row):
    x, y, yaw = row
    r = rotation([0, 0, np.sin(yaw/2), np.cos(yaw/2)])
    return pose(r, [x, y, 0])


def planar(matrix):
    return np.array([matrix[0, 3], matrix[1, 3], rotation_yaw(matrix)])


def difference(a, b):
    error = np.linalg.norm(a[:, :2] - b[:, :2], axis=1)
    delta = a[:, 2] - b[:, 2]
    yaw = np.degrees(np.arctan2(np.sin(delta), np.cos(delta)))
    return dict(samples=len(error), planar_median_m=float(np.median(error)),
                planar_max_m=float(np.max(error)), planar_last_m=float(error[-1]),
                yaw_abs_median_deg=float(np.median(np.abs(yaw))),
                yaw_abs_max_deg=float(np.max(np.abs(yaw))), yaw_last_deg=float(yaw[-1]))


def compare(telemetry, localization, observed, amcl_topic="/amcl_pose", max_visual_gap_s=1.0):
    odom_time, odom = array_series(navigation_odometry(telemetry))
    updates_time, updates = array_series(amcl_poses(localization, amcl_topic))
    update_count = len(updates_time)
    inside_odometry = (updates_time >= odom_time[0]) & (updates_time <= odom_time[-1])
    updates_time, updates = updates_time[inside_odometry], updates[inside_odometry]
    if not len(updates_time):
        raise ValueError("No AMCL updates are within the recorded odometry time range")
    samples = observed["poses"]
    overlap = [row for row in samples if max(updates_time[0], odom_time[0]) <= row[0] <= odom_time[-1]]
    if len(overlap) < 2:
        raise ValueError("AMCL and SQA have too little overlapping data")
    stamps = np.array([row[0] for row in overlap], dtype=np.int64)
    odom_at_frame = interpolate(odom_time, odom, stamps)
    odom_at_update = interpolate(odom_time, odom, updates_time)

    # Between AMCL corrections, advance its last map pose with the recorded navigation odometry.
    map_from_odom = [matrix_planar(fix) @ np.linalg.inv(matrix_planar(od))
                     for fix, od in zip(updates, odom_at_update)]
    latest_fix = np.searchsorted(updates_time, stamps, side="right") - 1
    map_base = np.stack([map_from_odom[i] @ matrix_planar(od) for i, od in zip(latest_fix, odom_at_frame)])

    calibrated_camera = np.linalg.inv(base_from_camera(-.010, .0125, .195, [-1.1, -7.7, 2.7]))
    visual_base = np.stack([pose(rotation(row[5:]), row[2:5]) @ calibrated_camera for row in overlap])
    map_from_visual = map_base[0] @ np.linalg.inv(visual_base[0])
    aligned = np.stack([planar(map_from_visual @ tf) for tf in visual_base])
    reference = np.stack([planar(tf) for tf in map_base])

    in_window = (updates_time > stamps[0]) & (updates_time <= stamps[-1])
    candidates = updates_time[in_window]
    right = np.searchsorted(stamps, candidates)
    supports_sample = ((stamps[right] == candidates)
                       | (stamps[right] - stamps[right-1] <= max_visual_gap_s * NS))
    direct_indices = np.flatnonzero(in_window)[supports_sample]
    direct = None
    if len(direct_indices):
        direct_visual = aligned.copy()
        direct_visual[:, 2] = np.unwrap(direct_visual[:, 2])
        direct = difference(interpolate(stamps, direct_visual, updates_time[direct_indices]), updates[direct_indices])
    return dict(visual_frames=len(samples), aligned_frames=len(stamps),
                alignment_stamp_ns=int(stamps[0]), amcl_update_count=update_count,
                amcl_updates_outside_odometry=update_count - len(updates),
                first_amcl_fix=dict(stamp_ns=int(updates_time[0]), pose_xy_yaw_rad=updates[0].tolist()),
                last_amcl_fix=dict(stamp_ns=int(updates_time[-1]), pose_xy_yaw_rad=updates[-1].tolist()),
                amcl_updates_in_visual_window=int(in_window.sum()),
                amcl_updates_excluded_across_visual_gaps=int(in_window.sum()) - len(direct_indices),
                direct_amcl_update_comparison=direct,
                odom_propagated_amcl_comparison=difference(aligned, reference),
                amcl_updates=[[int(t), *row] for t, row in zip(updates_time, updates)],
                synchronized_trajectory=[[int(t), *vis, *ref] for t, vis, ref in zip(stamps, aligned, reference)])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("telemetry", type=Path)
    parser.add_argument("localization", type=Path)
    parser.add_argument("observed", type=Path)
    parser.add_argument("--amcl-topic", default="/amcl_pose")
    parser.add_argument("--max-visual-gap-s", type=float, default=1.0)
    args = parser.parse_args()
    if not np.isfinite(args.max_visual_gap_s) or args.max_visual_gap_s <= 0:
        parser.error("--max-visual-gap-s must be finite and positive")
    observed = json.loads(args.observed.read_text(encoding="utf-8"))
    print(json.dumps(compare(args.telemetry, args.localization, observed,
                             args.amcl_topic, args.max_visual_gap_s),
                     indent=2, allow_nan=False))
