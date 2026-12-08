#!/usr/bin/env python3
"""Export the calibrated LEO ROS 2 RGB-D bag for the SQA file runner."""

import argparse
import json
from pathlib import Path

import cv2
from cv_bridge import CvBridge
import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from sensor_msgs.msg import CameraInfo, Image


RGB = "/leo/rgb/image_rect_color"
DEPTH = "/leo/depth/image_rect"
INFO = "/leo/rgb/camera_info"
MESSAGE_TYPES = {RGB: Image, DEPTH: Image, INFO: CameraInfo}


def file_stamp(stamp):
    return f"{stamp // 10**9}.{stamp % 10**9:09d}"


def save_frame(output, stamp, group, bridge):
    rgb, depth, info = (group[topic] for topic in MESSAGE_TYPES)
    if len({msg.header.frame_id for msg in (rgb, depth, info)}) != 1:
        raise ValueError(f"RGB-D frame IDs differ at {file_stamp(stamp)}")
    if (rgb.width, rgb.height) != (depth.width, depth.height) or (
        rgb.width, rgb.height
    ) != (info.width, info.height):
        raise ValueError(f"Image sizes differ at {file_stamp(stamp)}")
    if rgb.encoding not in ("rgb8", "bgr8") or depth.encoding != "32FC1" or (
        not np.isfinite(info.k).all() or info.k[0] <= 0 or info.k[4] <= 0
    ):
        raise ValueError(f"Expected calibrated RGB and metric float depth at {file_stamp(stamp)}")
    color = bridge.imgmsg_to_cv2(rgb, desired_encoding="bgr8")
    metres = bridge.imgmsg_to_cv2(depth)
    if not (np.isfinite(metres) & (metres > 0)).any():
        raise ValueError(f"No valid depth at {file_stamp(stamp)}")
    name = file_stamp(stamp)
    rgb_path = f"rgb/{name}.png"
    depth_path = f"depth/{name}.tiff"
    if not cv2.imwrite(str(output / rgb_path), color, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
        raise OSError(f"Could not write {rgb_path}")
    if not cv2.imwrite(str(output / depth_path), metres):
        raise OSError(f"Could not write {depth_path}")
    return f"{name} {rgb_path} {name} {depth_path}\n"


def export(bag, output):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="sqlite3"), ConverterOptions("", ""))
    topics = {entry.name for entry in reader.get_all_topics_and_types()}
    if not topics.issuperset(MESSAGE_TYPES):
        raise ValueError(f"Missing topics: {', '.join(sorted(MESSAGE_TYPES.keys() - topics))}")
    reader.set_filter(StorageFilter(topics=list(MESSAGE_TYPES)))
    output.mkdir(parents=True)
    (output / "rgb").mkdir()
    (output / "depth").mkdir()
    bridge = CvBridge()
    groups = {}
    counts = dict.fromkeys(MESSAGE_TYPES, 0)
    rows = {}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        msg = deserialize_message(raw, MESSAGE_TYPES[topic])
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        group = groups.setdefault(stamp, {})
        if stamp <= 0 or topic in group or stamp in rows:
            raise ValueError(f"Invalid or duplicate frame timestamp for {topic}: {stamp}")
        counts[topic] += 1
        group[topic] = msg
        if len(group) == len(MESSAGE_TYPES):
            rows[stamp] = save_frame(output, stamp, group, bridge)
            del groups[stamp]
        if len(groups) > 32:
            raise ValueError("Expected RGB, depth, and CameraInfo with identical header timestamps")
    if not rows or groups:
        raise ValueError(f"Expected complete RGB-D groups, got {len(rows)} complete and {len(groups)} incomplete")
    (output / "association.txt").write_text("".join(rows[t] for t in sorted(rows)), encoding="ascii")
    report = {"bag": str(bag), "input_counts": counts, "pairs": len(rows),
              "first_stamp": file_stamp(min(rows)), "last_stamp": file_stamp(max(rows)),
              "depth": "float32 TIFF, metres"}
    summary = json.dumps(report, indent=2)
    (output / "export.json").write_text(summary + "\n", encoding="utf-8")
    print(summary)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="calibrated LEO rosbag2 directory")
    parser.add_argument("output", type=Path, help="new dataset directory")
    args = parser.parse_args()
    export(args.bag.resolve(strict=True), args.output.resolve())


if __name__ == "__main__":
    main()
