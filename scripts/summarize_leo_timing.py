#!/usr/bin/env python3
"""Summarize per-frame LEO timing markers across robot and laptop clocks."""

import argparse
from bisect import bisect_right
from collections import defaultdict
import json
from pathlib import Path
import statistics


def markers(folder, file, kind, fields):
    rows = []
    for line in (folder / file).read_text(encoding="utf-8", errors="replace").splitlines():
        parts = line.split()
        if len(parts) == fields + 1 and parts[0] == kind:
            rows.append(tuple(map(int, parts[1:])))
    if not rows:
        raise ValueError(f"No {kind} markers in {file}")
    return rows


def by_frame(rows):
    result = {stamp: values for stamp, *values in rows}
    if len(result) != len(rows):
        raise ValueError("Timing markers contain repeated frame stamps")
    return result


def stats(values):
    ordered = sorted(values)
    a = (len(ordered) - 1) * 0.95
    i = int(a)
    p95 = ordered[i] + (a - i) * (ordered[min(i + 1, len(ordered) - 1)] - ordered[i])
    return {"median_ms": round(statistics.median(ordered), 3),
            "p95_ms": round(p95, 3), "max_ms": round(ordered[-1], 3)}


def summarize(folder):
    clocks = markers(folder, "robot_clock.log", "PROFILE_CLOCK", 3)
    receive, robot, rtt = zip(*clocks)
    if len(robot) < 2 or any(a >= b for a, b in zip(robot, robot[1:])):
        raise ValueError("Expected increasing robot clock samples")

    def to_laptop(stamp):
        right = bisect_right(robot, stamp)
        left = right - 1
        return receive[left] + (stamp - robot[left]) * (
            receive[right] - receive[left]) / (robot[right] - robot[left])

    packs = by_frame(markers(folder, "robot.log", "PROFILE_PACK", 4))
    unpack = by_frame(markers(folder, "transport.log", "PROFILE_UNPACK", 3))
    bridges = by_frame(markers(folder, "bridge.log", "PROFILE_BRIDGE", 3))
    masks = by_frame(markers(folder, "segmentation.log", "PROFILE_MASK", 3))
    poses = by_frame(markers(folder, "observer.log", "PROFILE_POSE", 2))
    common = set(packs) & set(unpack) & set(bridges) & set(masks) & set(poses)
    rows = []
    for stamp in sorted(common):
        send, raw_car, encoded = packs[stamp]
        if stamp < robot[0] or encoded >= robot[-1]:
            continue
        received, decoded = unpack[stamp]
        raw_laptop, rectified = bridges[stamp]
        mask_started, mask_ready = masks[stamp]
        pose_seen, = poses[stamp]
        capture = to_laptop(stamp)
        segments = dict(
            capture_to_sender=send-stamp,
            robot_pipe=raw_car-send,
            compression=encoded-raw_car,
            ssh_and_socket_buffer=received-to_laptop(encoded),
            unpack=decoded-received,
            laptop_pipe=raw_laptop-decoded,
            rectify=rectified-raw_laptop,
            ros_input_and_sync=mask_started-rectified,
            mask_and_file=mask_ready-mask_started,
            slam_and_pose_delivery=pose_seen-mask_ready,
            total=pose_seen-capture,
        )
        rows.append({"stamp_ns": stamp, **{key: round(delta / 1e6, 3) for key, delta in segments.items()}})
    if len(rows) < 2:
        raise ValueError("Need at least two complete timing rows bracketed by clock samples")
    steady = defaultdict(list)
    for row in rows[1:]:
        for key, value in row.items():
            if key != "stamp_ns":
                steady[key].append(value)
    return dict(poses=len(poses), matched_frames=len(rows), steady_frames=len(rows)-1,
                clock_probe_rtt=stats([ns / 1e6 for ns in rtt]),
                first_frame=rows[0],
                excluding_first_frame={key: stats(values) for key, values in steady.items()},
                frames=rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    print(json.dumps(summarize(args.run), indent=2, allow_nan=False))
